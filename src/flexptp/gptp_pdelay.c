/* (C) Kebag-Logic, 2026 */

// The peer delay mechanism of IEEE 802.1AS-2020 clause 11 for full-duplex
// 802.3 links: the initiator (MDPdelayReq), the neighborRateRatio, the
// neighborPropDelay, and asCapable. The responder is the core's (common.c),
// which answers in every port state.
//
// A request completes whatever the order in which its four timestamps
// arrive: the egress timestamp of the Pdelay_Req (t1) comes from the network
// stack driver, possibly after the Pdelay_Resp (t2, t4) and its Follow_Up
// (t3).

#include "gptp.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>

#include "clock_steps.h"
#include "event.h"
#include "msg_utils.h"
#include "ptp_core.h"
#include "ptp_defs.h"
#include "task_ptp.h"
#include "timeutils.h"

///\cond 0
#define S (gPtpCoreState)
#define PD (gPtpCoreState.gptp.pdelay)
///\endcond

#define NRR_MAX_DEVIATION (1e-3) ///< a ratio further than 1000 ppm from 1 is a step or an outlier, not a rate
#define RATE_RING_LEN (PTP_GPTP_NRR_WINDOW + 1)
#define PDELAY_RESPONSE_LIMIT_MIN_NS (15006181) ///< the Milan response policy never asks for less: the responder's 15 ms, round trip and clock tolerance
#define PDELAY_RESPONSE_LIMIT_LOG_MAX (32) ///< the longest interval the limit follows: half of it in ns still fits int64
#define PDELAY_CEASE_RUN (3)          ///< successive requests answered by two clocks that cease the requests

// The 2011 profile uses RESET from Figure 11-8, including both corrigenda.
static bool pdelay_2011(void) {
    return S.gptp.pdelay2011;
}

/**
 * The Milan response policy: how long after its Pdelay_Req (t4 - t1) a
 * Pdelay_Resp still completes the exchange, half the current request
 * interval and never less than PDELAY_RESPONSE_LIMIT_MIN_NS. IEEE
 * 802.1AS-2020 11.2.19 takes a response until the next request; one in the
 * second half of the interval is left to count as lost. Taken when the
 * request is sent, from the interval it is sent at.
 *
 * Half the interval is no clause's figure: it is where conformance testing
 * separates a late response that still counts from one that does not. It
 * departs from Milan v1.2 4.2.6.2.6, by which responses later than 10 ms
 * but before the next request should not clear asCapable: here those of the
 * second half of the interval do, once more than the allowed number are
 * lost in a row.
 */
static int64_t pdelay_response_limit_ns(void) {
    // an interval beyond any a port is given is capped, so that the conversion below is defined for every value
    int log = (S.gptp.logPdelay > PDELAY_RESPONSE_LIMIT_LOG_MAX) ? PDELAY_RESPONSE_LIMIT_LOG_MAX : S.gptp.logPdelay;
    int64_t half = (int64_t)ldexp(500e6, log);

    return (half > PDELAY_RESPONSE_LIMIT_MIN_NS) ? half : PDELAY_RESPONSE_LIMIT_MIN_NS;
}

// ---- asCapable ----

static void pdelay_set_as_capable(bool asCapable) {
    if (PD.asCapable == asCapable) {
        return;
    }

    PD.asCapable = asCapable;

    CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
    CLILOG(S.logging.bmca, "asCapable %s\n", asCapable ? "TRUE" : "FALSE");

    ptp_gptp_bmca_reselect();
    ptp_gptp_publish_status();
}

/**
 * Whether the filtered link delay is below the floor (gptp_settings.h), with
 * one log line each time that changes. Without a measurement it stays as it
 * was: the next exchanges are judged from scratch.
 */
static bool pdelay_below_floor(void) {
    if (!PD.delayValid) {
        return PD.belowFloor;
    }

    bool below = (PD.meanLinkDelay < S.gptp.neighborPropDelayFloor_ns);

    if (below != PD.belowFloor) {
        PD.belowFloor = below;

        CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
        CLILOG(S.logging.info, "link delay %" PRId64 " ns %s the floor of %" PRId64 " ns\n",
               PD.meanLinkDelay,
               below ? "below" : "back at or above",
               S.gptp.neighborPropDelayFloor_ns);
    }

    return below;
}

/**
 * asCapable (IEEE 802.1AS-2020 11.2.2): a measured link delay within the
 * threshold and, this port's own addition (gptp_settings.h), not below the
 * floor, the neighbour answering, one responder, not ourselves, and a
 * measured neighborRateRatio. The last one means a neighbour that was lost
 * takes two exchanges to be trusted again, not one.
 *
 * The floor judges the median of the latest exchanges, as the threshold does,
 * and nothing else: an exchange below it is still answered and measured, so
 * a link back above it restores asCapable through the same median.
 */
void ptp_gptp_pdelay_judge(void) {
    bool belowFloor = pdelay_below_floor();

    bool ok = PD.delayValid &&
              PD.isMeasuringDelay &&
              (PD.nrrValid || !S.gptp.computeNrr) &&
              (pdelay_2011() || !PD.multipleResponders) &&
              !PD.ceased &&
              !PD.selfResponder &&
              (PD.meanLinkDelay <= S.gptp.neighborPropDelayThresh_ns) &&
              !belowFloor &&
              ((uint32_t)PD.lostResponses <= (uint32_t)S.gptp.allowedLostResponses + pdelay_2011());

    pdelay_set_as_capable(ok);
}

// ---- measurements ----

/**
 * neighborRateRatio: the neighbour's clock over ours, across the window of
 * the latest (t3, t4) pairs.
 */
static void pdelay_update_nrr(void) {
    PtpGptpRatePoint *newest = &PD.ratePts[PD.ratePtsHead];
    newest->t3 = PD.t3;
    newest->t4 = PD.t4;

    PD.ratePtsHead = (PD.ratePtsHead + 1) % RATE_RING_LEN;

    if (PD.ratePtsN < RATE_RING_LEN) {
        PD.ratePtsN++;
    }

    if (PD.ratePtsN < 2) {
        return;
    }

    // the oldest pair in the ring against the newest
    uint8_t oldest = (PD.ratePtsHead + RATE_RING_LEN - PD.ratePtsN) % RATE_RING_LEN;

    TimestampI d3;
    TimestampI d4;
    subTime(&d3, &newest->t3, &PD.ratePts[oldest].t3);
    subTime(&d4, &newest->t4, &PD.ratePts[oldest].t4);

    int64_t n3 = nsI(&d3);
    int64_t n4 = nsI(&d4);

    if (n4 <= 0) {
        return;
    }

    double nrr = (double)n3 / (double)n4;

    // a clock stepped on either side: start the window over from this pair
    if (fabs(nrr - 1.0) > NRR_MAX_DEVIATION) {
        PD.ratePts[0] = *newest;
        PD.ratePtsN = 1;
        PD.ratePtsHead = 1;
        return;
    }

    PD.nrr = nrr;
    PD.nrrValid = true;
}

static int64_t median(const int64_t *samples, uint8_t n) {
    int64_t sorted[PTP_GPTP_DELAY_FILTER_LEN];
    memcpy(sorted, samples, n * sizeof(int64_t));

    // insertion sort: a handful of samples
    for (uint8_t i = 1; i < n; i++) {
        int64_t v = sorted[i];
        int j = i - 1;

        while ((j >= 0) && (sorted[j] > v)) {
            sorted[j + 1] = sorted[j];
            j--;
        }

        sorted[j + 1] = v;
    }

    return sorted[n / 2];
}

/**
 * neighborPropDelay = (r (t4 - t1) - (t3 - t2)) / 2, filtered by the median
 * of the latest samples. The correctionFields of the Pdelay_Resp and its
 * Follow_Up carry the fractional nanoseconds of t2 and t3.
 */
static void pdelay_update_delay(void) {
    TimestampI rtt;
    TimestampI turn;
    subTime(&rtt, &PD.t4, &PD.t1);
    subTime(&turn, &PD.t3, &PD.t2);

    int64_t turn_ns = nsI(&turn) + PD.cf3 - PD.cf2;
    double r = PD.nrrValid ? PD.nrr : 1.0;

    int64_t d = (int64_t)llround((r * (double)nsI(&rtt) - (double)turn_ns) / 2.0);

    PD.delaySamples[PD.delayHead] = d;
    PD.delayHead = (PD.delayHead + 1) % PTP_GPTP_DELAY_FILTER_LEN;

    if (PD.delayN < PTP_GPTP_DELAY_FILTER_LEN) {
        PD.delayN++;
    }

    PD.meanLinkDelay = median(PD.delaySamples, PD.delayN);
    PD.delayValid = true;

    if (PD.meanLinkDelay < S.gptp.neighborPropDelayFloor_ns) {
        PD.belowFloorTotal++;
    }

    // what the slave subtracts from every Sync
    nsToTsI(&S.network.meanPathDelay, PD.meanLinkDelay);
}

static void pdelay_try_complete(void) {
    if (!PD.inFlight || !PD.haveT1 || !PD.haveResp || !PD.haveRespFollowUp || PD.responses > 1) {
        return;
    }

    // A late response remains an incomplete exchange until its request interval closes. Across a step of our clock
    // t4 - t1 does not tell how late it was: the response then counts as in time.
    if (pdelay_2011() && !PD.clockStepped && nsI(&PD.t4) - nsI(&PD.t1) > PD.responseLimit) {
        return;
    }

    PD.inFlight = false;

    // our own clock answered: a loop, or a peer impersonating us
    if (PD.responder == S.hwoptions.clockIdentity) {
        PD.selfResponder = true;
        ptp_gptp_pdelay_judge();
        return;
    }

    PD.selfResponder = false;

    // t4 - t1 is off by a step of our clock. The neighbour did answer, so its row of lost responses ends, but nothing
    // is measured by it
    if (PD.clockStepped) {
        PD.lostResponses = 0;
        CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
        CLILOG(S.logging.info, "Pdelay_Req #%u: answered, not measured: the clock was stepped since\n", (unsigned)PD.seq);
        ptp_gptp_pdelay_judge();
        return;
    }

    // a one-step responder gives no t3 in its own clock: no rate from it
    bool rate = S.gptp.computeNrr && !PD.oneStep;

    // a switch to or from exchanges without a rate: the history kept for the rate reported on taking over does not
    // run on across it, as the link delay the Syncs are corrected by changes its source too (the Syncs stay for
    // lastGmPhaseChange)
    if (PD.completed && (rate != PD.lastGaveRate)) {
        ptp_gptp_rate_history_cut();
    }

    PD.completed = true;
    PD.lastGaveRate = rate;

    if (rate) {
        pdelay_update_nrr();
        ptp_gptp_takeover_rate_point(&PD.t3, PD.cf3Ns, &PD.t4);
    }

    if (S.gptp.computeDelay) {
        pdelay_update_delay();
    }

    PD.lostResponses = 0;
    PD.isMeasuringDelay = true;

    CLILOG(S.logging.logid && S.logging.timestamps, "[LOG-TS:P] ");
    CLILOG(S.logging.timestamps, "Pdelay #%u: t1 %d.%09d t2 %d.%09d t3 %d.%09d t4 %d.%09d -> %d ns, nrr %.9f, sample %d ns\n",
           (unsigned)PD.seq,
           (int32_t)PD.t1.sec, PD.t1.nanosec,
           (int32_t)PD.t2.sec, PD.t2.nanosec,
           (int32_t)PD.t3.sec, PD.t3.nanosec,
           (int32_t)PD.t4.sec, PD.t4.nanosec,
           (int32_t)PD.meanLinkDelay,
           PD.nrr,
           (int32_t)PD.delaySamples[(PD.delayHead + PTP_GPTP_DELAY_FILTER_LEN - 1) % PTP_GPTP_DELAY_FILTER_LEN]);

    ptp_gptp_pdelay_judge();
}

// ---- the request ----

/**
 * Transmit callback of a Pdelay_Req: its egress timestamp, t1.
 */
static void pdelay_req_sent(const RawPtpMessage *pMsg) {
    PtpHeader h;
    ptp_extract_header(&h, pMsg->data);

    // the timestamp of an older request
    if (h.sequenceID != PD.seq) {
        return;
    }

    // it is on the wire: the interval to the next request runs from here, whatever delayed it in the queue
    PD.sentNs = ptp_monotonic_ns();
    PD.left = true;
    PD.queuedTicks = UINT8_MAX;

    if (!PD.inFlight) {
        return;
    }

    // t1 may have been converted to the clock's time only now, after a step, and t4 before it
    PD.t1 = pMsg->ts;
    PD.haveT1 = true;
    PD.clockStepped |= !ptp_clock_not_stepped(PD.reqClockSteps, ptp_clock_steps());

    pdelay_try_complete();
}

/**
 * Hand the next request to the transmit queue.
 *
 * @return false if the queue refused it: nothing was sent
 */
static bool pdelay_send_req(void) {
    PD.seq++;

    PtpHeader h;
    ptp_gptp_fill_header(&h,
                         PTP_MT_PDelay_Req,
                         PTP_PCKT_SIZE_PDELAY_REQ,
                         S.profile.domainNumber,
                         PD.seq,
                         S.gptp.logPdelay);

    // the body is 20 reserved octets
    RawPtpMessage msg;
    memset(&msg, 0, sizeof(msg));
    ptp_construct_binary_header(msg.data, &h);

    msg.size = PTP_PCKT_SIZE_PDELAY_REQ;
    msg.tag = RPMT_RANDOM;
    msg.pTxCb = pdelay_req_sent;
    msg.tx_dm = PTP_DM_P2P;
    msg.tx_mc = PTP_MC_EVENT;
    msg.tx_mt = PTP_MT_PDelay_Req;
    msg.ttl = FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS;

    PD.reqClockSteps = ptp_clock_steps();
    PD.clockStepped = false;

    // nothing of the new request has arrived yet
    PD.inFlight = true;
    PD.haveT1 = false;
    PD.haveResp = false;
    PD.haveRespFollowUp = false;
    PD.responses = 0;
    PD.lostBeforeExchange = PD.lostResponses;
    PD.responseLimit = pdelay_response_limit_ns(); // of this request: its interval may be changed before the answer
    PD.firstClock = 0;
    PD.otherClock = false;

    // of the request before
    int64_t sentNs = PD.sentNs;
    bool left = PD.left;
    bool sentAny = PD.sentAny;
    uint8_t queuedTicks = PD.queuedTicks;
    PD.left = false;
    PD.queuedTicks = 0;

    // a full queue: not sent, and tried again on the next tick
    if (!ptp_transmit_enqueue(&msg)) {
        PD.inFlight = false;
        PD.seq--;
        PD.left = left;
        PD.queuedTicks = queuedTicks;
        PD.tmr = UINT16_MAX;
        return false;
    }

    PD.requested = true;

    // should the network stack refuse it after all, the interval runs on from the request before
    PD.sentBeforeNs = sentNs;
    PD.leftBefore = left;
    PD.sentAnyBefore = sentAny;

    // the interval to the next request runs from here until its egress timestamp tells when it left
    if (!PD.left) {
        PD.sentNs = ptp_monotonic_ns();
    }
    PD.sentAny = true;

    PTP_IUEV(PTP_UEV_PDELAY_REQ_SENT);

    return true;
}

void ptp_gptp_pdelay_req_lost(const RawPtpMessage *pMsg, bool sent) {
    PtpHeader h;
    ptp_extract_header(&h, pMsg->data);

    if (!S.gptp.enabled || (h.sequenceID != PD.seq)) {
        return;
    }

    PD.queuedTicks = UINT8_MAX;

    // it went to the network stack. The next request allows for it to leave within the margin of pdelay_due(). One the
    // stack holds longer is not seen: the platform must not hold a gPTP frame that long
    if (sent) {
        PD.sentNs = ptp_monotonic_ns();
        return;
    }

    // it never left: it goes again on the next tick, as when the queue refuses it, held as the request before holds it
    PD.sentNs = PD.sentBeforeNs;
    PD.left = PD.leftBefore;
    PD.sentAny = PD.sentAnyBefore;
    PD.inFlight = false;
    PD.seq--;
    PD.unsent = true;
    PD.tmr = UINT16_MAX;
}

// ---- interface ----

void ptp_gptp_pdelay_seed(uint32_t entropy) {
    PD.seq = (uint16_t)(entropy ^ (entropy >> 16));
}

void ptp_gptp_pdelay_reset(void) {
    // The sequenceId runs on across the reset (the MDPdelayReq state machine of IEEE 802.1AS-2020 11.2.19 does not
    // put it back to a fixed value when it starts over; the clause number of that state is not verified here): an
    // answer to a request from before the reset, or that request's egress timestamp, then names an older request
    // and completes nothing.
    uint16_t seq = PD.seq;

    // the last request sent: the first one after the reset keeps a whole interval from it too
    int64_t sentNs = PD.sentNs;
    bool sentAny = PD.sentAny;
    bool left = PD.left;
    uint8_t queuedTicks = PD.queuedTicks;
    int64_t sentBeforeNs = PD.sentBeforeNs;
    bool leftBefore = PD.leftBefore;
    bool sentAnyBefore = PD.sentAnyBefore;

    memset(&PD, 0, sizeof(PD));

    PD.seq = seq;
    PD.sentNs = sentNs;
    PD.sentAny = sentAny;
    PD.left = left;
    PD.queuedTicks = queuedTicks;
    PD.sentBeforeNs = sentBeforeNs;
    PD.leftBefore = leftBefore;
    PD.sentAnyBefore = sentAnyBefore;

    PD.nrr = 1.0;

    // the first request is due on the next tick
    PD.tmr = UINT16_MAX;

    nsToTsI(&S.network.meanPathDelay, 0);
}

/**
 * The multiple-responder cease (Milan v1.2 4.2.6.2.5), judged as a request's
 * window closes: answers from more than one clockIdentity to each of three
 * successive Pdelay_Req stop the requests for S.gptp.ceaseS. A link toggle
 * ends it too, as ptp_gptp_link_state() resets this state.
 *
 * @return true while no request is to be sent
 */
static bool pdelay_cease_close(void) {
    if (S.gptp.ceaseS == 0) {
        PD.otherRun = 0;
        return false;
    }

    PD.otherRun = PD.otherClock ? (uint8_t)(PD.otherRun + 1) : 0;

    if (PD.otherRun < PDELAY_CEASE_RUN) {
        return false;
    }

    PD.otherRun = 0;
    PD.ceased = true;
    PD.ceaseTmr = 0;
    PD.ceaseTotal++;
    PD.nrrValid = false;
    PD.ratePtsN = 0;
    PD.ratePtsHead = 0;
    ptp_gptp_rate_history_cut();
    ptp_gptp_pdelay_judge();

    CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
    CLILOG(S.logging.info, "Pdelay_Req ceased for %u s: %u in a row answered by more than one clock\n",
           (unsigned)S.gptp.ceaseS, (unsigned)PDELAY_CEASE_RUN);

    return true;
}

/**
 * A request interval has passed with no complete answer: one more lost
 * response, and past the allowed number the neighbour counts as gone.
 *
 * @param seq the sequenceId of the request that got no answer
 */
static void pdelay_lost(uint16_t seq) {
    if (PD.lostResponses < UINT16_MAX) {
        PD.lostResponses++;
    }
    PD.lostTotal++;

    CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
    CLILOG(S.logging.info, "Pdelay_Req #%u: no complete response (%u in a row)\n",
           (unsigned)seq,
           (unsigned)PD.lostResponses);

    PTP_IUEV(PTP_UEV_NETWORK_ERROR);

    // the neighbour is gone: measure from scratch when it is back
    if ((uint32_t)PD.lostResponses > (uint32_t)S.gptp.allowedLostResponses + pdelay_2011()) {
        PD.isMeasuringDelay = false;

        PD.ratePtsN = 0;
        PD.ratePtsHead = 0;
        PD.nrrValid = false;
        PD.nrr = 1.0;
        ptp_gptp_rate_history_cut();

        PD.delayN = 0;
        PD.delayHead = 0;
        PD.delayValid = false;
    }

    ptp_gptp_pdelay_judge();
}

/**
 * A request is about to be tried. If the try before did not go, no request has gone since the first one: each whole
 * interval of that time is one more request that got no answer. Counted here only, where the outcome of every try
 * before is known.
 */
static void pdelay_count_unsent(void) {
    int64_t now = ptp_monotonic_ns();

    if (!PD.unsent || (PD.unsentNs == 0)) {
        PD.unsentNs = now;
        return;
    }

    // in whole heartbeats, as the requests go: 2^-7 s is less than one
    int64_t interval = (int64_t)ptp_gptp_log_to_ticks(S.gptp.logPdelay) * PTP_HEARTBEAT_TICK_US * 1000;
    for (; now - PD.unsentNs >= interval; PD.unsentNs += interval) {
        pdelay_lost((uint16_t)(PD.seq + 1));
    }
}

void ptp_gptp_pdelay_interval_changed(void) {
    PD.unsentNs = 0;
}

static void pdelay_due(void);

// queuedTicks counts up to the expiry of a message, and past it
_Static_assert(FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2 < UINT8_MAX - 1, "the time to live does not fit queuedTicks");

void ptp_gptp_pdelay_tick(void) {
    // the last request's message ages in the transmit buffer (msgb_tick(), after this). Expired with no report, it
    // will not be sent any more: whatever of it went, went before now, and the interval runs from here
    if (PD.queuedTicks < UINT8_MAX - 1) {
        PD.queuedTicks++;
        if (PD.queuedTicks == FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2) {
            PD.sentNs = ptp_monotonic_ns();
        }
    }

    if (!S.gptp.linkUp || S.gptp.pdelayStopped) {
        PD.unsentNs = 0; // no request is due: none is lost
        return;
    }

    if (PD.ceased) {
        PD.ceaseTmr++;

        if ((S.gptp.ceaseS > 0) && (PD.ceaseTmr < S.gptp.ceaseS * ptp_gptp_log_to_ticks(0))) {
            return;
        }

        // over: a request at once
        PD.ceased = false;
        PD.otherClock = false;
        PD.tmr = UINT16_MAX;

        CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
        CLILOG(S.logging.info, "Pdelay_Req cease over\n");
    }

    PD.tmr++;

    if (PD.tmr < ptp_gptp_log_to_ticks(S.gptp.logPdelay)) {
        return;
    }

    pdelay_due();
}

void ptp_gptp_pdelay_timer(void) {
    // the expiry of a hold that a reset, or a tick that sent the request, has ended since
    if (!PD.held || !S.gptp.enabled || !S.gptp.linkUp || S.gptp.pdelayStopped) {
        return;
    }

    pdelay_due();
}

/**
 * A request is due by the ticks. The interval runs from the last request
 * sent: IEEE 802.1AS-2020 11.2.19.2.1 and Figure 11-9 restart
 * pdelayIntervalTimer as each request is sent, and send the next when
 * currentTime - pdelayIntervalTimer >= pdelayReqInterval (its value from
 * 11.5.2.2). Here the last request was sent when its egress timestamp came
 * back, on the monotonic clock, and a reset does not forget it; no request
 * goes while the one before may still be sent. The interval may not have
 * passed when its tick comes: the request is then held until it has, and
 * sent by the Pdelay timer (or by a later tick, should no timer fire). As a
 * request sent by the timer is off the tick grid, that is the usual way. No
 * interval is shorter than its value; a held one is longer by the latency of
 * the queue and of one wake.
 *
 * Until the next request is sent, the one before still takes its answer.
 */
static void pdelay_due(void) {
    int64_t next = PD.sentNs + ptp_gptp_log_to_ns(S.gptp.logPdelay);

    // its egress not reported: it may still leave, from the queue until its message's time to live runs out, from
    // the network stack within that time after the stack took it
    if (!PD.left) {
        next += (int64_t)(FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2) * PTP_HEARTBEAT_TICK_US * 1000;
    }

    // its message unreported in the transmit buffer: it may still be sent, until it is reported or has expired
    bool queued = (PD.queuedTicks <= FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 1);

    // a request that did not go goes again on the next tick, unless the interval has grown since
    if (PD.sentAny && (queued || (ptp_monotonic_ns() < next))) {
        PD.held = true;
        if (!queued) {
            ptp_pdelay_timer_set(next);
        }
        return;
    }

    PD.held = false;
    PD.tmr = 0;
    pdelay_count_unsent();

    // the request did not go: it goes again on the next tick, its window before closed already
    if (PD.unsent) {
        PD.unsent = !pdelay_send_req();
        return;
    }

    // the request before had its window: one responder clears an earlier
    // multiple-responder fault; more than one was flagged as they came
    if (PD.responses == 1) {
        PD.multipleResponders = false;
        ptp_gptp_pdelay_judge();
    }

    // the request before was not answered in time
    if (PD.inFlight) {
        PD.inFlight = false;
        pdelay_lost(PD.seq);
    }

    if (pdelay_cease_close()) {
        return;
    }

    PD.unsent = !pdelay_send_req();
}

void ptp_gptp_pdelay_rx(const RawPtpMessage *pRawMsg, const PtpHeader *pHeader) {
    // only the answers to our own requests
    PtpDelay_RespIdentification reqId;
    ptp_read_delay_resp_id_data(&reqId, (void *)pRawMsg->data);

    if ((reqId.requestingSourceClockIdentity != S.hwoptions.clockIdentity) ||
        (reqId.requestingSourcePortIdentity != PTP_PORT_ID)) {
        return;
    }

    // nothing asked since the reset: an answer to the last request before it, whose sequenceId the port still holds;
    // or the request did not go, and the port holds the sequenceId of the one before, whose window is closed
    if (!PD.requested || PD.unsent) {
        return;
    }

    // an answer to an older request
    if (pHeader->sequenceID != PD.seq) {
        return;
    }

    if (pHeader->messageType == PTP_MT_PDelay_Resp) {
        // the cease counts clocks, not ports
        if (PD.responses == 0) {
            PD.firstClock = pHeader->clockIdentity;
        } else if (pHeader->clockIdentity != PD.firstClock) {
            PD.otherClock = true;
        }

        // counted until the next request, also after this one completed: a
        // second responder may answer after the first exchange is done
        PD.responses++;

        // more than one port answered: no measurement from this request
        if (PD.responses > 1) {
            if (PD.responses == 2) {
                PD.multipleTotal++;

                CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
                CLILOG(S.logging.info, "Pdelay_Req #%u: answered by more than one port\n", (unsigned)PD.seq);
            }

            PD.inFlight = pdelay_2011();
            if (pdelay_2011()) {
                PD.lostResponses = PD.lostBeforeExchange;
            }
            PD.multipleResponders = true;

            ptp_gptp_pdelay_judge();
            return;
        }

        // the exchange is done already (one-step), or was abandoned
        if (!PD.inFlight) {
            return;
        }

        PD.responder = pHeader->clockIdentity;
        PD.responderPort = pHeader->sourcePortID;

        ptp_extract_timestamps(&PD.t2, (void *)pRawMsg->data, 1);
        PD.t4 = pRawMsg->ts;
        PD.clockStepped |= !ptp_clock_not_stepped(PD.reqClockSteps, pRawMsg->clockSteps);
        PD.cf2 = (int64_t)pHeader->correction_ns;
        PD.haveResp = true;
        PD.oneStep = !pHeader->flags.PTP_TWO_STEP;
        if (!PD.clockStepped) {
            ptp_gptp_takeover_response_ingress(&PD.t4);
        }

        // a one-step responder: the turnaround is in the correctionField, no Follow_Up comes
        if (PD.oneStep) {
            PD.t2 = zeroTs;
            nsToTsI(&PD.t3, PD.cf2);
            PD.cf2 = 0;
            PD.cf3 = 0;
            PD.cf3Ns = 0.0;
            PD.haveRespFollowUp = true;
        }

        PTP_IUEV(PTP_UEV_PDELAY_RESP_RECVED);

    } else if (pHeader->messageType == PTP_MT_PDelay_Resp_Follow_Up) {
        // it must come from the port that sent the Pdelay_Resp, for an exchange still open
        if (!PD.inFlight ||
            !PD.haveResp ||
            (pHeader->clockIdentity != PD.responder) ||
            (pHeader->sourcePortID != PD.responderPort)) {
            return;
        }

        ptp_extract_timestamps(&PD.t3, (void *)pRawMsg->data, 1);
        PD.cf3 = (int64_t)pHeader->correction_ns;
        PD.cf3Ns = (double)PD.cf3 + (double)pHeader->correction_subns / 65536.0;
        PD.haveRespFollowUp = true;

        PTP_IUEV(PTP_UEV_PDELAY_RESP_FOLLOW_UP_RECVED);
    }

    pdelay_try_complete();
}

uint32_t ptp_gptp_pdelay_below_floor_total(void) {
    return PD.belowFloorTotal;
}
