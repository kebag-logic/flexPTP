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
#include "timeutils.h"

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

int64_t ptp_gptp_log_to_ns(int8_t logInterval) {
    int8_t l = MIN(MAX(logInterval, LOG_INTERVAL_MIN), LOG_INTERVAL_MAX);

    // 10^9 = 2^9 * 1953125: exact down to 2^-9 s
    if (l >= 0) {
        return 1000000000ll << l;
    }

    return 1000000000ll >> (-l);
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
    S.gptp.neighborPropDelayFloor_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS;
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

static void tuning_record_start(int64_t atNs, double tuningPpb) {
    PtpGptpTuningRecord *r = &S.gptp.tuningRec;

    r->valid = true;
    r->epoch++;
    r->sinceNs = atNs;
    r->tuningPpb = tuningPpb;
    r->tunedNs = 0.0;
    r->havePrevious = false;
}

/**
 * What the tuning had added to our time at atNs, since the record started: from the present tuning, or for a time
 * before it took effect from the one before. False for a time before both: the tuning then is not known.
 */
static bool tuning_record_at(const PtpGptpTuningRecord *r, int64_t atNs, double *pTunedNs) {
    if (!r->valid) {
        return false;
    }

    if (atNs >= r->sinceNs) {
        double f = r->tuningPpb * 1e-9;
        *pTunedNs = r->tunedNs + (double)(atNs - r->sinceNs) * f / (1.0 + f);
        return true;
    }

    if (r->havePrevious && (atNs >= r->previousSinceNs)) {
        double f = r->previousTuningPpb * 1e-9;
        *pTunedNs = r->previousTunedNs + (double)(atNs - r->previousSinceNs) * f / (1.0 + f);
        return true;
    }

    return false;
}

/// The tuning went from fromPpb to toPpb at our time atNs. One the record did not see before starts it anew.
static void tuning_record_change(int64_t atNs, double fromPpb, double toPpb) {
    PtpGptpTuningRecord *r = &S.gptp.tuningRec;
    double tunedNs = 0.0;

    if (!r->valid || (fromPpb != r->tuningPpb) || (atNs < r->sinceNs) || !tuning_record_at(r, atNs, &tunedNs)) {
        tuning_record_start(atNs, toPpb);
        return;
    }

    r->havePrevious = true;
    r->previousSinceNs = r->sinceNs;
    r->previousTuningPpb = r->tuningPpb;
    r->previousTunedNs = r->tunedNs;

    r->tunedNs = tunedNs;
    r->sinceNs = atNs;
    r->tuningPpb = toPpb;
}

static void takeover_rate_restart(void);

/// Forget the Syncs followed (the Pdelay exchanges kept stay).
static void sync_history_reset(void) {
    S.gptp.syncHist.n = 0;
    S.gptp.syncHist.next = 0;
    S.gptp.syncRateN = 0;
}

void ptp_gptp_sync_sample(int64_t localNs, int64_t errorNs, double tuningPpb,
                          int64_t appliedNs, double previousTuningPpb) {
    PtpGptpSyncHistory *h = &S.gptp.syncHist;

    tuning_record_change(appliedNs, previousTuningPpb, tuningPpb);

    if (appliedNs < localNs) {
        sync_history_reset();
        return;
    }
    if (h->n) {
        const PtpGptpSyncSample *prev = &h->s[(h->next + PTP_GPTP_SYNC_HISTORY - 1) % PTP_GPTP_SYNC_HISTORY];
        // A step or a queued Sync from before the preceding adjustment cannot
        // be integrated with this one-transition-per-interval history.
        if (localNs <= prev->localNs || localNs < prev->appliedNs) {
            sync_history_reset();
        }
    }
    h->s[h->next] = (PtpGptpSyncSample){.localNs = localNs, .errorNs = errorNs, .tuningPpb = tuningPpb,
                                       .appliedNs = appliedNs, .previousTuningPpb = previousTuningPpb};
    h->next = (h->next + 1) % PTP_GPTP_SYNC_HISTORY;

    if (h->n < PTP_GPTP_SYNC_HISTORY) {
        h->n++;
    }
    if (S.gptp.syncRateN < PTP_GPTP_SYNC_HISTORY) {
        S.gptp.syncRateN++;
    }
}

void ptp_gptp_sync_history_clear(void) {
    sync_history_reset();

    // our time jumped, or the role changed: the exchanges kept span no steady rate across it, nor does an exchange
    // whose Pdelay_Resp came before
    takeover_rate_restart();
    S.gptp.pdelay.ingressValid = false;
}

void ptp_gptp_rate_history_cut(void) {
    // the Syncs stay for lastGmPhaseChange; the rate reported on taking over counts from the next one
    takeover_rate_restart();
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
 * That rate comes from the Pdelay exchanges (takeover_fit) when there are enough of them; this is the fallback.
 * Only the latest `depth` Syncs of the history are taken: all of them for lastGmPhaseChange, those since the last cut
 * of the rate history (S.gptp.syncRateN) for the rate.
 */
static bool gm_rate_ppb(uint16_t depth, double *pPpb, int64_t *pLastErrorNs) {
    const PtpGptpSyncHistory *h = &S.gptp.syncHist;
    uint16_t avail = MIN(depth, h->n);

    if (avail < 3) {
        return false;
    }

    uint16_t last = (h->next + PTP_GPTP_SYNC_HISTORY - 1) % PTP_GPTP_SYNC_HISTORY;
    int64_t tLast = h->s[last].localNs;

    // the Syncs of the last PTP_GPTP_GM_RATE_SPAN_NS, the last one included
    uint16_t n = 1;
    while ((n < avail) &&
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

#define TAKEOVER_RING_LEN (PTP_GPTP_TAKEOVER_WINDOW + 1)
#define TAKEOVER_MIN_POINTS (PTP_GPTP_NRR_WINDOW + 1) ///< exchanges the rate now is fitted through, at least
#define TAKEOVER_MIN_GM_POINTS (3) ///< exchanges the rate kept as grandmaster is fitted through, at least
#define TAKEOVER_MAX_DEVIATION (1e-3) ///< as the port's neighborRateRatio: further from 1 is a step, not a rate
#define TAKEOVER_MAX_JUMP (1e-5) ///< two oscillators do not move 10 ppm against each other from one exchange to the next

/// The Pdelay exchanges kept start over, and so do the Syncs that may tell the rate on taking over.
static void takeover_rate_restart(void) {
    PtpGptpPdelayState *pd = &S.gptp.pdelay;

    pd->takeoverPtsN = 0;
    pd->takeoverPtsHead = 0;
    pd->takeoverGmPts = 0;
    pd->takeoverHaveRatio = false;
    S.gptp.syncRateN = 0;
}

void ptp_gptp_takeover_response_ingress(const TimestampI *pT4) {
#ifdef PTP_HLT_INTERFACE
    PtpGptpPdelayState *pd = &S.gptp.pdelay;
    PtpGptpTuningRecord *r = &S.gptp.tuningRec;
    int64_t t4 = nsI(pT4);

    // a tuning the record did not see (fast compensation, a reset): it starts anew
    if (!r->valid || (r->tuningPpb != (double)S.hwclock.tuning_ppb)) {
        tuning_record_start(t4, S.hwclock.tuning_ppb);
    }

    pd->ingressValid = tuning_record_at(r, t4, &pd->ingressTunedNs);
    pd->ingressEpoch = r->epoch;
#else
    (void)pT4;
#endif
}

#ifdef PTP_HLT_INTERFACE
/// The neighbour's time from a to b: their t3 apart, each corrected by its correctionField (11.2.19.3.3), ns.
static double takeover_d3(const PtpGptpTakeoverPoint *a, const PtpGptpTakeoverPoint *b) {
    TimestampI d3;
    subTime(&d3, &b->t3, &a->t3);
    return (double)nsI(&d3) + (b->cf3Ns - a->cf3Ns);
}

/// Our oscillator's time from a to b: their t4 apart, less what the tuning added to our time between them, ns.
static double takeover_osc(const PtpGptpTakeoverPoint *a, const PtpGptpTakeoverPoint *b) {
    TimestampI d4;
    subTime(&d4, &b->t4, &a->t4);
    return (double)nsI(&d4) - (b->tunedNs - a->tunedNs);
}

/**
 * The neighbour's rate over ours, less 1, in ppb, through the last n exchanges kept, at least min of them: the
 * least-squares slope of t3, corrected as 11.2.19.3.3 does, over our time, the neighborRateRatio (IEEE 802.1AS-2020
 * 10.2.5.7) over more exchanges than 11.2.19 takes. Our t4 is stamped on the clock the servo tunes (the PHC as it
 * runs, or in software-timestamp mode the virtual clock, both with the tuning applied). With tuned, our time is t4
 * as stamped: the rate against our time base as it ran, its tuning included (equal whole-ns intervals give exactly
 * 0). Otherwise what the tuning had added to each t4 is taken out of it: the rate against our untuned oscillator.
 */
static bool takeover_fit(uint8_t n, uint8_t min, bool tuned, double *pNrrPpb) {
    const PtpGptpPdelayState *pd = &S.gptp.pdelay;

    if ((n < min) || (n > pd->takeoverPtsN)) {
        return false;
    }

    uint8_t first = (pd->takeoverPtsHead + TAKEOVER_RING_LEN - n) % TAKEOVER_RING_LEN;
    const PtpGptpTakeoverPoint *p0 = &pd->takeoverPts[first];
    double sumX[3] = {0.0};  // sumX[i]: the sum of xSec^i over the exchanges
    double sumXY[2] = {0.0}; // sumXY[i]: the sum of xSec^i x yNs over the exchanges

    for (uint8_t k = 0; k < n; k++) {
        const PtpGptpTakeoverPoint *p = &pd->takeoverPts[(first + k) % TAKEOVER_RING_LEN];
        TimestampI d4;
        subTime(&d4, &p->t4, &p0->t4);
        double oscNs = tuned ? (double)nsI(&d4) : takeover_osc(p0, p); // our time since the first, ns
        double xSec = oscNs * 1e-9;
        double yNs = takeover_d3(p0, p) - oscNs; // the neighbour's time less ours, ns

        sumX[0] += 1.0;
        sumX[1] += xSec;
        sumX[2] += xSec * xSec;
        sumXY[0] += yNs;
        sumXY[1] += xSec * yNs;
    }

    double det = sumX[0] * sumX[2] - sumX[1] * sumX[1];

    if (det <= 0.0) {
        return false;
    }

    *pNrrPpb = (sumX[0] * sumXY[1] - sumX[1] * sumXY[0]) / det; // yNs over xSec: ns/s, that is ppb

    return true;
}
#endif

void ptp_gptp_takeover_rate_point(const TimestampI *pT3, double cf3Ns, const TimestampI *pT4) {
#ifdef PTP_HLT_INTERFACE
    PtpGptpPdelayState *pd = &S.gptp.pdelay;
    bool asGm = (S.gptp.bmca.gmIdentity == S.hwoptions.clockIdentity);

    // what the tuning had added to our time at t4 is not known, or counts from a record started over since
    if (!pd->ingressValid || (pd->ingressEpoch != S.gptp.tuningRec.epoch)) {
        return;
    }

    pd->ingressValid = false;

    PtpGptpTakeoverPoint point = {.t3 = *pT3, .cf3Ns = cf3Ns, .t4 = *pT4, .tunedNs = pd->ingressTunedNs};

    // another neighbour: neither the exchanges kept nor the Syncs, corrected by the link delay to the one before,
    // tell the rate on taking over across it
    if ((pd->takeoverPtsN > 0) && ((pd->takeoverPeer != pd->responder) || (pd->takeoverPeerPort != pd->responderPort))) {
        ptp_gptp_rate_history_cut();
    }

    if (pd->takeoverPtsN > 0) {
        const PtpGptpTakeoverPoint *prev = &pd->takeoverPts[(pd->takeoverPtsHead + TAKEOVER_RING_LEN - 1) %
                                                             TAKEOVER_RING_LEN];
        double oscNs = takeover_osc(prev, &point);
        double ratio = (oscNs > 0.0) ? takeover_d3(prev, &point) / oscNs : 0.0;

        // another tuning record, or a clock stepped on either side: the ring starts over from this exchange. A step
        // shows as a rate over 1000 ppm, or as a jump of over 10 ppm from the rate between the two exchanges before
        // (a 10 us step at the usual 1 s interval).
        if ((pd->takeoverEpoch != pd->ingressEpoch) || (oscNs <= 0.0) ||
            (fabs(ratio - 1.0) > TAKEOVER_MAX_DEVIATION) ||
            (pd->takeoverHaveRatio && (fabs(ratio - pd->takeoverRatio) > TAKEOVER_MAX_JUMP))) {
            takeover_rate_restart();
        } else {
            pd->takeoverRatio = ratio;
            pd->takeoverHaveRatio = true;
        }
    }

    pd->takeoverEpoch = pd->ingressEpoch;
    pd->takeoverPeer = pd->responder;
    pd->takeoverPeerPort = pd->responderPort;
    pd->takeoverPts[pd->takeoverPtsHead] = point;
    pd->takeoverPtsHead = (pd->takeoverPtsHead + 1) % TAKEOVER_RING_LEN;

    if (pd->takeoverPtsN < TAKEOVER_RING_LEN) {
        pd->takeoverPtsN++;
    }

    pd->takeoverGmPts = asGm ? (uint8_t)MIN(pd->takeoverGmPts + 1, TAKEOVER_RING_LEN) : 0;

    // while we are grandmaster: our time base's rate against this neighbour, through the exchanges taken in this
    // period as grandmaster only (as few as a peer takes it from), kept as it is when the period ends
    double nrrPpb = 0.0;

    if (asGm && takeover_fit(MIN(pd->takeoverGmPts, pd->takeoverPtsN), TAKEOVER_MIN_GM_POINTS, true, &nrrPpb)) {
        PtpGptpGmRate *kept = &S.gptp.gmRate;

        kept->valid = true;
        kept->peer = pd->responder;
        kept->peerPort = pd->responderPort;
        kept->timeBaseEpoch = S.gptp.timeBaseEpoch;
        kept->gmPeriod = S.gptp.gmPeriod;
        kept->nrrPpb = nrrPpb;
        kept->tuningPpb = S.hwclock.tuning_ppb;
        kept->exchanges = MIN(pd->takeoverGmPts, pd->takeoverPtsN);
    }
#else
    (void)pT3;
    (void)cf3Ns;
    (void)pT4;
#endif
}

void ptp_gptp_source_rate(const PtpGptpFollowUpInfo *pInfo, uint64_t sender, uint16_t senderPort,
                          uint32_t syncGmChanges) {
    PtpGptpSourceRate *r = &S.gptp.sourceRate;

    r->valid = true;
    r->cumulativeScaledRateOffset = pInfo->cumulativeScaledRateOffset;
    r->gmIdentity = S.gptp.bmca.gmIdentity;
    r->gmChanges = syncGmChanges;
    r->sender = sender;
    r->senderPort = senderPort;
}

#ifdef PTP_HLT_INTERFACE
/**
 * The grandmaster's rate over the clock of the neighbour peer (port peerPort), less 1: cumulativeScaledRateOffset /
 * 2^41 from a Follow_Up of the grandmaster we follow, sent by that neighbour and matched to a Sync that came after
 * that grandmaster became ours (IEEE 802.1AS-2020 11.4.4.3.6), or 0 when the neighbour is the grandmaster. False when
 * neither holds: no rate from the Pdelay exchanges then.
 */
static bool gm_over_neighbour(uint64_t peer, uint16_t peerPort, double *pOffset) {
    const PtpGptpSourceRate *r = &S.gptp.sourceRate;

    if (r->valid && (r->gmIdentity == S.gptp.bmca.gmIdentity) && (r->gmChanges == S.gptp.bmca.gmChanges) &&
        (r->sender == peer) && (r->senderPort == peerPort)) {
        *pOffset = (double)r->cumulativeScaledRateOffset / TWO_POW_41;
        return true;
    }

    if ((peer != 0) && (peer == S.gptp.bmca.gmIdentity)) {
        *pOffset = 0.0;
        return true;
    }

    return false;
}
#endif

void ptp_gptp_new_time_base(void) {
    PtpGptpFollowUpInfo *own = &S.gptp.ownInfo;

    own->gmTimeBaseIndicator++;
    own->scaledLastGmFreqChange = 0;
    memset(own->lastGmPhaseChange, 0, sizeof(own->lastGmPhaseChange));

    double nowPpb = 0.0;
    int64_t phaseNs = 0;
    const char *from = "nothing";
    const char *nowFrom = NULL;

#ifdef PTP_HLT_INTERFACE
    const PtpGptpPdelayState *pd = &S.gptp.pdelay;
    const PtpGptpGmRate *kept = &S.gptp.gmRate;
    double gmPpb = 0.0;
    double phasePpb = 0.0;
    int64_t lastErrorNs = 0;
    double nrrPpb = 0.0;
    double via = 0.0;                    // the grandmaster's rate over the neighbour's, less 1
    double ourPpb = S.gptp.ownTuningPpb; // our time base's rate over the clock gm is against, less 1, ppb
    double gm = 0.0;                     // the grandmaster's rate over that clock, less 1
    bool synced = gm_rate_ppb(S.gptp.syncHist.n, &phasePpb, &phaseNs); // all the Syncs followed: the phase
    bool syncRate = gm_rate_ppb(S.gptp.syncRateN, &gmPpb, &lastErrorNs); // those since the last cut: a rate
    bool pdelayRate = S.gptp.computeNrr && !S.gptp.pdelayStopped && !pd->ceased; // the exchanges may tell rates
    bool currentFit = pdelayRate && takeover_fit(pd->takeoverPtsN, TAKEOVER_MIN_POINTS, false, &nrrPpb) &&
                      (pd->takeoverPeer == pd->responder) && (pd->takeoverPeerPort == pd->responderPort) &&
                      gm_over_neighbour(pd->takeoverPeer, pd->takeoverPeerPort, &via);
    double gmNow = via + nrrPpb * 1e-9 + via * nrrPpb * 1e-9; // over our untuned oscillator, now
    bool measured = false;

    if (pdelayRate && kept->valid && (kept->timeBaseEpoch == S.gptp.timeBaseEpoch) &&
        (kept->gmPeriod == S.gptp.gmPeriod) && (kept->peer == pd->responder) && (kept->peerPort == pd->responderPort) &&
        gm_over_neighbour(kept->peer, kept->peerPort, &via)) {
        // as a peer measured it from our Pdelay responses while we were grandmaster, against the same neighbour:
        // the grandmaster's rate over our time as it ran then, its tuning included
        gm = via + kept->nrrPpb * 1e-9 + via * kept->nrrPpb * 1e-9;
        ourPpb = 0.0;
        measured = true;
        from = "Pdelay as grandmaster";
    } else if (currentFit) {
        // not measured in our latest period as grandmaster: our oscillator's rate now, at the tuning we last had as
        // grandmaster
        gm = gmNow;
        measured = true;
        from = "Pdelay";
    } else if (syncRate) {
        gm = gmPpb * 1e-9; // without the Pdelay exchanges for it: the rate of the Syncs followed
        measured = true;
        from = "Sync";
    }

    if (measured) {
        // lastGmFreqChange: the fractional frequency offset of the new grandmaster's clock, ours, against the previous
        // grandmaster's, at the time we became grandmaster, positive when ours runs faster; scaledLastGmFreqChange
        // is it x 2^41, truncated to the next smaller integer (IEEE 802.1AS-2020 10.2.2.1.11, 11.4.4.3.9). As
        // grandmaster it is clockSourceFreqOffset (10.2.9.2.1 l), 10.2.4.6), which computeClockSourceFreqOffset
        // estimates from successive masterTime and syncReceiptTime values, any scheme being acceptable that meets
        // the performance requirements of B.2.4 (10.2.10.2.1). Which time base of ours that compares is not mandated;
        // ours is a product choice: the ClockMaster's time, which the ClockSource and the LocalClock give and
        // following does not tune (10.2.11.2.2, 10.2.4.21), is taken to run at the rate our time ran at in our
        // latest period as grandmaster, as a peer measured it then from our Pdelay_Resp and Pdelay_Resp_Follow_Up.
        // This is not the step our clock makes at the takeover: it keeps the tuning it followed with, so that its
        // time runs on as smoothly as it did.
        double change = (ourPpb * 1e-9 - gm) / (1.0 + gm); // (1 + ourPpb) / (1 + gm) - 1, exactly 0 at equal rates
        double scaled = change * TWO_POW_41;

        own->scaledLastGmFreqChange = (int32_t)((scaled > 2147483647.0)    ? 2147483647.0
                                                : (scaled < -2147483648.0) ? -2147483648.0
                                                                           : floor(scaled));
    }

    // our clock as it runs on, against the grandmaster's now (logged only): from the rates measured now
    if (currentFit || syncRate) {
        double g = currentFit ? gmNow : gmPpb * 1e-9;
        nowPpb = ((double)S.hwclock.tuning_ppb * 1e-9 - g) / (1.0 + g) * 1e9;
        nowFrom = currentFit ? "Pdelay" : "Sync";
    }

    if (synced) {
        // lastGmPhaseChange, ScaledNs (96 bits, ns x 2^16, two's complement), big-endian: our time minus the
        // grandmaster's at its last Sync
        __int128 ps = (__int128)phaseNs * 65536;
        for (int i = 11; i >= 0; i--) {
            own->lastGmPhaseChange[i] = (uint8_t)(ps & 0xFF);
            ps >>= 8;
        }
    }

#endif

    // a new period as grandmaster starts: the rate kept was the one before, used once
    ptp_gptp_gm_period_start();

    CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
    if (nowFrom != NULL) {
        CLILOG(S.logging.info, "time base %u as grandmaster: scaledLastGmFreqChange %" PRId32 " (rate from %s), "
               "our clock now %+.1f ppb from the grandmaster's (from %s), phase %" PRId64 " ns\n",
               (unsigned)own->gmTimeBaseIndicator, own->scaledLastGmFreqChange, from, nowPpb, nowFrom, phaseNs);
    } else {
        CLILOG(S.logging.info, "time base %u as grandmaster: scaledLastGmFreqChange %" PRId32 " (rate from %s), "
               "our clock now not measured, phase %" PRId64 " ns\n",
               (unsigned)own->gmTimeBaseIndicator, own->scaledLastGmFreqChange, from, phaseNs);
    }

    ptp_gptp_sync_history_clear();
}

void ptp_gptp_gm_period_start(void) {
    S.gptp.gmRate.valid = false;
    S.gptp.gmPeriod++;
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

    // the clock's tuning was reset with the slave: our time base starts over on our oscillator, and no rate
    // measured or received before holds for it
    S.gptp.ownTuningPpb = 0.0;
    S.gptp.tuningRec.valid = false;
    S.gptp.timeBaseEpoch++;
    S.gptp.sourceRate.valid = false;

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

#ifdef PTP_HLT_INTERFACE
        // while we are grandmaster our clock's tuning stays as it is: it is our time base's rate
        if (S.gptp.bmca.gmIdentity == S.hwoptions.clockIdentity) {
            S.gptp.ownTuningPpb = S.hwclock.tuning_ppb;
        }
#endif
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
