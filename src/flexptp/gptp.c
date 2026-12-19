/* (C) Kebag-Logic, 2026 */

// The IEEE 802.1AS layer: whether the profile runs it, the link, the tick,
// the routing of received messages, and the port state.

#include "gptp.h"

#include <inttypes.h>
#include <math.h>

#include <string.h>

#include "common.h"
#include "event.h"
#include "minmax.h"
#include "ptp_core.h"
#include "ptp_defs.h"
#include "task_ptp.h"

///\cond 0
#define S (gPtpCoreState)
///\endcond

#define LOG_INTERVAL_MIN (-7) ///< shortest interval handled: 7.8 ms
#define LOG_INTERVAL_MAX (8)  ///< longest interval handled: 256 s

static const char *PORT_STATE_NAMES[] = {
    "INITIALIZING",
    "LISTENING",
    "PRE_MASTER",
    "MASTER",
    "SLAVE",
    "PASSIVE",
    "UNCALIBRATED",
    "FAULTY",
    "DISABLED"};

/**
 * An 802.1AS profile: majorSdoId 1, the peer-to-peer delay mechanism, 802.3.
 */
bool ptp_gptp_profile_is_gptp(void) {
    return (S.profile.transportSpecific == PTP_TSPEC_GPTP_8021AS) &&
           (S.profile.delayMechanism == PTP_DM_P2P) &&
           (S.profile.transportType == PTP_TP_802_3);
}

// ---- helpers ----

uint32_t ptp_gptp_log_to_us(int8_t logInterval) {
    int8_t l = MIN(MAX(logInterval, LOG_INTERVAL_MIN), LOG_INTERVAL_MAX);

    if (l >= 0) {
        return 1000000u << l;
    }

    return 1000000u >> (-l);
}

uint32_t ptp_gptp_log_to_ticks(int8_t logInterval) {
    uint32_t us = ptp_gptp_log_to_us(logInterval);
    uint32_t tick_us = PTP_HEARTBEAT_TICK_US;

    uint32_t ticks = (us + tick_us / 2) / tick_us;

    return MAX(ticks, 1);
}

void ptp_gptp_set_port_state(PtpBmcaFsmState state) {
    if (S.bmca.state == state) {
        return;
    }

    CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
    CLILOG(S.logging.bmca, "%s -> %s\n", PORT_STATE_NAMES[S.bmca.state], PORT_STATE_NAMES[state]);

    // a SlavePort that turns MasterPort has new information to announce: its Announce goes at once, before any
    // message received after it can make it a SlavePort again (IEEE 802.1AS-2011 10.3.12 Figure 10-15: TRANSMIT_ANNOUNCE
    // on newInfo of a MasterPort, not only at announceSendTime). The core's handling of the MASTER event takes it, also
    // when the port has already turned SlavePort again by then.
    if ((S.bmca.state == PTP_BMCA_SLAVE) && (state == PTP_BMCA_MASTER)) {
        S.gptp.announceAtOnce = true;
    }

    // a slave's Syncs tell the rate of the grandmaster it follows now, not of one before
    if ((state == PTP_BMCA_SLAVE) && (S.bmca.state != PTP_BMCA_SLAVE)) {
        ptp_gptp_sync_history_clear();
    }

    S.bmca.stateDuration = 0;
    S.bmca.state = state;

    // the core enables the slave or the master module
    PtpCoreEvent event = {.code = PTP_CEV_BMCA_STATE_CHANGED, .w = {.w = state}, .dw = {.dw = 0}};
    ptp_event_enqueue(&event);

    // a reverse sync paced on the incoming Syncs follows the role
    ptp_gptp_rsync_update();

    ptp_gptp_publish_status();
}

// ---- life cycle ----

void ptp_gptp_init(void) {
    S.gptp.linkUp = true;

    S.gptp.neighborPropDelayThresh_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_THRESH_NS;
    S.gptp.allowedLostResponses = PTP_GPTP_ALLOWED_LOST_RESPONSES;
    S.gptp.gmCapable = true;
    S.gptp.minorVersion = PTP_GPTP_MINOR_VERSION;
    S.gptp.pathRetain = false;
    S.gptp.ceaseS = 0;
    S.gptp.pdelay2011 = false;

    memset(&S.gptp.rsync, 0, sizeof(S.gptp.rsync));
    S.gptp.rsync.domain = PTP_GPTP_RSYNC_DOMAIN;
    S.gptp.rsync.ratePct = PTP_GPTP_RSYNC_RATE_PCT;
}

// ---- our time base as grandmaster ----

void ptp_gptp_sync_sample(int64_t localNs, int64_t errorNs, double tuningPpb,
                          int64_t appliedNs, double previousTuningPpb) {
    PtpGptpSyncHistory *h = &S.gptp.syncHist;

    if (appliedNs < localNs) {
        ptp_gptp_sync_history_clear();
        return;
    }
    if (h->n) {
        const PtpGptpSyncSample *prev = &h->s[(h->next + PTP_GPTP_SYNC_HISTORY - 1) % PTP_GPTP_SYNC_HISTORY];
        // A step or a queued Sync from before the preceding adjustment cannot
        // be integrated with this one-transition-per-interval history.
        if (localNs <= prev->localNs || localNs < prev->appliedNs) {
            ptp_gptp_sync_history_clear();
        }
    }
    h->s[h->next] = (PtpGptpSyncSample){.localNs = localNs, .errorNs = errorNs, .tuningPpb = tuningPpb,
                                       .appliedNs = appliedNs, .previousTuningPpb = previousTuningPpb};
    h->next = (h->next + 1) % PTP_GPTP_SYNC_HISTORY;

    if (h->n < PTP_GPTP_SYNC_HISTORY) {
        h->n++;
    }
}

void ptp_gptp_sync_history_clear(void) {
    S.gptp.syncHist.n = 0;
    S.gptp.syncHist.next = 0;
}

#define PTP_GPTP_HISTORY_MIN_NS (1000000000LL) ///< the shortest span of Syncs that tells a rate: 1 s
#define PTP_GPTP_GM_RATE_SPAN_NS (6000000000LL) ///< the span of the last Syncs the rate is fitted over: 6 s
#define TWO_POW_41 (2199023255552.0)           ///< scaledLastGmFreqChange's scale (IEEE 802.1AS-2011 11.4.4.3.9)

/**
 * The grandmaster's frequency against our oscillator at the last Sync followed, in ppb. At each Sync k the
 * grandmaster's time less our oscillator's, up to a constant, is y_k = (what the tuning added to our time since the
 * first Sync fitted) - (our time error at k), as the time error is our time less the grandmaster's; the slope of y
 * over our time is the grandmaster's frequency against our oscillator.
 *
 * The slope is a least-squares line through the Syncs of the last 6 s. Two free-running oscillators do not drift
 * smoothly: on a PocketBeagle 2 bench their relative rate moved by 5 to 15 ppb within 3 s, so no curve through a long
 * history follows it to its end. A parabola through 32 s reported 6.5 ppb where the wire showed 12 to 18 ppb at a
 * takeover; replayed on two held phases recorded there (tests/linux/test_gmchange.c), the 6 s line comes closer
 * to the wire (rms 4.4 and 8.2 ppb against 4.7 and 10.8). The line gives the slope 3 s before the last Sync,
 * which costs less than the wander it avoids. A longer span averages the timestamps' jitter better but follows the
 * wander worse; 6 s keeps a 12 ns offset on 16 consecutive receive timestamps (2 s) under 3 ppb. This is only the
 * rate reported in scaledLastGmFreqChange: our clock keeps its tuning when it takes over, whatever this returns.
 */
static bool gm_rate_ppb(double *pPpb, int64_t *pLastErrorNs) {
    const PtpGptpSyncHistory *h = &S.gptp.syncHist;

    if (h->n < 3) {
        return false;
    }

    uint16_t last = (h->next + PTP_GPTP_SYNC_HISTORY - 1) % PTP_GPTP_SYNC_HISTORY;
    int64_t tLast = h->s[last].localNs;

    // the Syncs of the last PTP_GPTP_GM_RATE_SPAN_NS, the last one included
    uint16_t n = 1;
    while ((n < h->n) &&
           (tLast - h->s[(last + PTP_GPTP_SYNC_HISTORY - n) % PTP_GPTP_SYNC_HISTORY].localNs <= PTP_GPTP_GM_RATE_SPAN_NS)) {
        n++;
    }
    uint16_t first = (last + PTP_GPTP_SYNC_HISTORY + 1 - n) % PTP_GPTP_SYNC_HISTORY;

    if ((n < 3) || (tLast - h->s[first].localNs < PTP_GPTP_HISTORY_MIN_NS)) {
        return false;
    }

    double added = 0.0;      // ns the tuning added to our time since the first Sync fitted
    double sumT[3] = {0.0};  // sumT[i]: the sum of tSec^i over the Syncs
    double sumTY[2] = {0.0}; // sumTY[i]: the sum of tSec^i x yNs over the Syncs

    for (uint16_t k = 0; k < n; k++) {
        const PtpGptpSyncSample *sample = &h->s[(first + k) % PTP_GPTP_SYNC_HISTORY];

        if (k > 0) {
            const PtpGptpSyncSample *prev = &h->s[(first + k - 1) % PTP_GPTP_SYNC_HISTORY];
            added += prev->tuningPpb * 1e-9 * (double)(sample->localNs - prev->localNs);
            // The Sync timestamp predates Follow_Up processing and the servo.
            // Until the adjustment, the clock still ran at its previous tuning.
            added -= (prev->tuningPpb - prev->previousTuningPpb) * 1e-9 *
                     (double)(prev->appliedNs - prev->localNs);
        }

        double tSec = (double)(sample->localNs - tLast) * 1e-9; // our time from the last Sync, s (<= 0)
        double yNs = added - (double)sample->errorNs;           // the grandmaster's time less our oscillator's, ns

        sumT[0] += 1.0;
        sumT[1] += tSec;
        sumT[2] += tSec * tSec;
        sumTY[0] += yNs;
        sumTY[1] += tSec * yNs;
    }

    // yNs = c0 + c1 tSec by the normal equations: c1 is the slope, in ns/s, that is ppb
    double det = sumT[0] * sumT[2] - sumT[1] * sumT[1];

    if (det <= 0.0) {
        return false;
    }

    *pPpb = (sumT[0] * sumTY[1] - sumT[1] * sumTY[0]) / det;
    *pLastErrorNs = h->s[last].errorNs;

    return true;
}

void ptp_gptp_new_time_base(void) {
    PtpGptpFollowUpInfo *own = &S.gptp.ownInfo;

    own->gmTimeBaseIndicator++;
    own->scaledLastGmFreqChange = 0;
    memset(own->lastGmPhaseChange, 0, sizeof(own->lastGmPhaseChange));

    double gmPpb = 0.0;
    int64_t phaseNs = 0;

#ifdef PTP_HLT_INTERFACE
    if (gm_rate_ppb(&gmPpb, &phaseNs)) {
        // our clock keeps the tuning it has; against the grandmaster we followed that is this fractional offset
        double change = (S.hwclock.tuning_ppb - gmPpb) * 1e-9;
        double scaled = change * TWO_POW_41;

        own->scaledLastGmFreqChange = (int32_t)((scaled > 2147483647.0)    ? 2147483647.0
                                                : (scaled < -2147483648.0) ? -2147483648.0
                                                                           : floor(scaled));

        // lastGmPhaseChange, ScaledNs (96 bits, ns x 2^16, two's complement), big-endian: our time minus the
        // grandmaster's at its last Sync
        memset(own->lastGmPhaseChange, (phaseNs < 0) ? 0xFF : 0, 2);
        for (int i = 0; i < 8; i++) {
            own->lastGmPhaseChange[2 + i] = (uint8_t)((uint64_t)phaseNs >> (56 - 8 * i));
        }
        memset(own->lastGmPhaseChange + 10, 0, 2);
    }
#endif

    CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
    CLILOG(S.logging.info, "time base %u as grandmaster: scaledLastGmFreqChange %" PRId32 ", phase %" PRId64 " ns\n",
           (unsigned)own->gmTimeBaseIndicator, own->scaledLastGmFreqChange, phaseNs);

    ptp_gptp_sync_history_clear();
}

void ptp_gptp_reset(void) {
    S.gptp.enabled = ptp_gptp_profile_is_gptp();

    // an 802.1AS clock whose variance is not known announces 17258, not the IEEE 1588 "not computed"
    if (S.gptp.enabled) {
        S.capabilities.grandmasterClockVariance = PTP_GPTP_OFFSET_SCALED_LOG_VARIANCE;
    }

    // the initial intervals: the profile's
    S.gptp.logPdelay = (S.profile.logDelayReqPeriod == PTP_LOGPER_SYNCMATCHED) ? 0 : S.profile.logDelayReqPeriod;
    S.gptp.logSync = S.profile.logSyncPeriod;
    S.gptp.logAnnounce = S.profile.logAnnouncePeriod;

    S.gptp.pdelayStopped = false;
    S.gptp.syncStopped = false;
    S.gptp.announceStopped = false;
    S.gptp.computeNrr = true;
    S.gptp.computeDelay = true;

    memset(&S.gptp.fuInfo, 0, sizeof(S.gptp.fuInfo));
    S.gptp.rateRatio = 1.0;

    ptp_gptp_pdelay_reset();
    ptp_gptp_bmca_reset();

    if (S.gptp.enabled) {
        // the port comes up once the peer delay mechanism finds it asCapable
        ptp_gptp_bmca_reselect();
    }

    ptp_gptp_rsync_update();
    ptp_gptp_publish_status();
}

void ptp_gptp_tick(void) {
    if (S.gptp.enabled) {
        ptp_gptp_pdelay_tick();
        ptp_gptp_bmca_tick();
    }

    ptp_gptp_publish_status();
}

void ptp_gptp_link_state(bool up) {
    if (S.gptp.linkUp == up) {
        return;
    }

    S.gptp.linkUp = up;

    CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
    CLILOG(S.logging.bmca, "link %s\n", up ? "up" : "down");

    if (S.gptp.enabled) {
        // a new link may lead to a new neighbour: measure from scratch
        ptp_gptp_pdelay_reset();
        ptp_gptp_bmca_reselect();
    }

    ptp_gptp_rsync_update();
    ptp_gptp_publish_status();
}

void ptp_gptp_aux_timer(void) {
    if (S.gptp.enabled) {
        ptp_gptp_rsync_send();
    }
}

void ptp_gptp_apply(void) {
    if (S.gptp.enabled) {
        // the asCapable thresholds, and the grandmaster capability
        ptp_gptp_pdelay_judge();
        ptp_gptp_bmca_reselect();
    }

    ptp_gptp_rsync_update();
    ptp_gptp_publish_status();
}

// ---- reception ----

void ptp_gptp_process_packet(RawPtpMessage *pRawMsg, PtpHeader *pHeader) {
    // gPTP messages of the measured domain only: the reverse sync domain is for sending
    if ((pHeader->transportSpecific != PTP_TSPEC_GPTP_8021AS) ||
        (pHeader->domainNumber != S.profile.domainNumber)) {
        return;
    }

    if (!S.gptp.linkUp) {
        return;
    }

    switch (pHeader->messageType) {
    case PTP_MT_PDelay_Req:
        // answered in every port state
        PTP_IUEV(PTP_UEV_PDELAY_REQ_RECVED);
        ptp_send_pdelay_resp(pRawMsg);
        PTP_IUEV(PTP_UEV_PDELAY_RESP_SENT);
        break;

    case PTP_MT_PDelay_Resp:
    case PTP_MT_PDelay_Resp_Follow_Up:
        ptp_gptp_pdelay_rx(pRawMsg, pHeader);
        break;

    case PTP_MT_Announce:
        ptp_gptp_bmca_announce_rx(pRawMsg, pHeader);
        break;

    case PTP_MT_Sync:
    case PTP_MT_Follow_Up:
        ptp_gptp_bmca_sync_rx(pRawMsg, pHeader);
        break;

    case PTP_MT_Signaling:
        ptp_gptp_signaling_rx(pRawMsg, pHeader);
        break;

    default:
        // Delay_Req and Delay_Resp have no place in 802.1AS
        break;
    }
}
