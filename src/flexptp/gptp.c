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
    // A grandmaster we followed went away and we provide the time now: our time base changed.
    if ((S.bmca.state == PTP_BMCA_SLAVE) && (state == PTP_BMCA_MASTER)) {
        S.gptp.announceAtOnce = true;
        ptp_gptp_new_time_base();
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

    memset(&S.gptp.rsync, 0, sizeof(S.gptp.rsync));
    S.gptp.rsync.domain = PTP_GPTP_RSYNC_DOMAIN;
    S.gptp.rsync.ratePct = PTP_GPTP_RSYNC_RATE_PCT;
}

// ---- our time base as grandmaster ----

void ptp_gptp_sync_sample(int64_t localNs, int64_t errorNs, double tuningPpb) {
    PtpGptpSyncHistory *h = &S.gptp.syncHist;

    h->s[h->next] = (PtpGptpSyncSample){.localNs = localNs, .errorNs = errorNs, .tuningPpb = tuningPpb};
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
#define TWO_POW_41 (2199023255552.0)           ///< scaledLastGmFreqChange's scale (IEEE 802.1AS-2011 11.4.4.3.9)

/**
 * The grandmaster's frequency against our oscillator, in ppb, from the Syncs followed. At each Sync k the
 * grandmaster's time less our oscillator's, up to a constant, is y_k = (what the tuning added to our time since the
 * first Sync) - (our time error at k), as the time error is our time less the grandmaster's; the slope of y over our
 * time is the grandmaster's frequency against our oscillator. A least-squares line through all the Syncs, so the
 * timestamps' jitter enters little.
 */
static bool gm_rate_ppb(double *pPpb, int64_t *pLastErrorNs) {
    const PtpGptpSyncHistory *h = &S.gptp.syncHist;

    if (h->n < 3) {
        return false;
    }

    uint16_t first = (h->next + PTP_GPTP_SYNC_HISTORY - h->n) % PTP_GPTP_SYNC_HISTORY;
    uint16_t last = (h->next + PTP_GPTP_SYNC_HISTORY - 1) % PTP_GPTP_SYNC_HISTORY;
    int64_t t0 = h->s[first].localNs;

    if (h->s[last].localNs - t0 < PTP_GPTP_HISTORY_MIN_NS) {
        return false;
    }

    double added = 0.0; // ns the tuning added to our time since the first Sync
    double sum_time_ns = 0.0, sum_phase_ns = 0.0, sum_time_squared = 0.0, sum_time_phase = 0.0;

    for (uint16_t k = 0; k < h->n; k++) {
        const PtpGptpSyncSample *a = &h->s[(first + k) % PTP_GPTP_SYNC_HISTORY];

        if (k > 0) {
            const PtpGptpSyncSample *p = &h->s[(first + k - 1) % PTP_GPTP_SYNC_HISTORY];
            added += p->tuningPpb * 1e-9 * (double)(a->localNs - p->localNs);
        }

        double sample_time_ns = (double)(a->localNs - t0);
        double sample_phase_ns = added - (double)a->errorNs;

        sum_time_ns += sample_time_ns;
        sum_phase_ns += sample_phase_ns;
        sum_time_squared += sample_time_ns * sample_time_ns;
        sum_time_phase += sample_time_ns * sample_phase_ns;
    }

    double n = (double)h->n;
    double den = n * sum_time_squared - sum_time_ns * sum_time_ns;

    if (den <= 0.0) {
        return false;
    }

    *pPpb = (n * sum_time_phase - sum_time_ns * sum_phase_ns) / den * 1e9;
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
                                                                           : llround(scaled));

        // lastGmPhaseChange, ScaledNs (96 bits, ns x 2^16, two's complement), big-endian: our time minus the
        // grandmaster's at its last Sync
        __int128 ps = (__int128)phaseNs * 65536;
        for (int i = 11; i >= 0; i--) {
            own->lastGmPhaseChange[i] = (uint8_t)(ps & 0xFF);
            ps >>= 8;
        }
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
