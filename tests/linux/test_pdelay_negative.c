// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_pdelay_negative.c - a negative measured link delay through the peer
// delay initiator's whole path: the Pdelay_Resp and its Follow_Up as wire
// bytes, decoded by the core (msg_utils.c), the delay of each exchange, its
// median filter and the asCapable judgement (gptp_pdelay.c), the meanPathDelay
// the slave subtracts from every Sync (timeutils.c), and the status block's
// meanLinkDelay_ns (gptp_status.c), which the AVDECC entity reads.
//
// Milan v1.2 4.2.6.2.7: a measured delay from -80 ns to 0 does not clear
// asCapable; down to the floor (-150 ns, test_pdelay_floor.c) none does. It is
// used and published signed, also below the floor; only the reader's public
// word, GET_AVB_INFO's propagation_delay (IEEE 1722.1-2021 7.4.40.2), clamps it
// to 0. An unsigned step anywhere on
// the way would turn -80 into a delay of 2^64 - 80 ns and clear asCapable.

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "flexptp/event.h"
#include "flexptp/gptp.h"
#include "flexptp/gptp_status.h"
#include "flexptp/minmax.h"
#include "flexptp/msg_utils.h"
#include "flexptp/ptp_core.h"
#include "flexptp/task_ptp.h"
#include "flexptp/timeutils.h"

#define S (gPtpCoreState)
#define PD (gPtpCoreState.gptp.pdelay)

static int failures = 0;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        char what_[200];                                     \
        snprintf(what_, sizeof(what_), __VA_ARGS__);         \
        if (cond) {                                          \
            printf("[PASS] %s\n", what_);                    \
        } else {                                             \
            printf("[FAIL] %s (%s:%d)\n", what_, __FILE__, __LINE__); \
            failures++;                                      \
        }                                                    \
    } while (0)

// a reader of status layout 3 takes the link delay as a signed 64-bit value at offset 48
_Static_assert(offsetof(PtpGptpStatus, meanLinkDelay_ns) == 48, "meanLinkDelay_ns at 48 of layout 3");
_Static_assert((__typeof__(((PtpGptpStatus *)0)->meanLinkDelay_ns))-1 < 0, "meanLinkDelay_ns is signed");
_Static_assert((__typeof__(PD.meanLinkDelay))-1 < 0, "meanLinkDelay is signed");
_Static_assert((__typeof__(S.gptp.neighborPropDelayThresh_ns))-1 < 0, "the threshold is signed: no unsigned compare");

// ---- what the peer delay initiator calls outside the units under test ----

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};

static RawPtpMessage sSent; // the last message handed to the transmit queue
static unsigned sSentN;

// the monotonic clock: set by a test that drives it, otherwise every reading is an hour after the one before, longer
// than any request interval, so that no request is held
static bool sMonoDriven;
static int64_t sMonoNs;
static int64_t sSentAtNs; // the clock when the last message was handed to the transmit queue

int64_t ptp_monotonic_ns(void) {
    if (!sMonoDriven) {
        sMonoNs += 3600 * 1000000000ll;
    }
    return sMonoNs;
}

// the Pdelay timer: when it is set for, -1 when it is not
static int64_t sTimerAtNs = -1;

bool ptp_pdelay_timer_set(int64_t at_ns) {
    sTimerAtNs = at_ns;
    return true;
}

// the transmit queue: it refuses the next sRefuse messages, and takes sQueueNs of the clock to accept one
static unsigned sRefuse;
static int64_t sQueueNs;

bool ptp_transmit_enqueue(const RawPtpMessage *pMsg) {
    if (sRefuse > 0) {
        sRefuse--;
        return false;
    }

    sMonoNs += sQueueNs;
    sSent = *pMsg;
    sSentN++;
    sSentAtNs = sMonoNs;
    return true;
}

// a request on every tick, unless a test sets the daemon's 32 ticks of 31.25 ms to the second
static uint32_t sTicksPerInterval = 1;

uint32_t ptp_gptp_log_to_ticks(int8_t logInterval) {
    (void)logInterval;
    return sTicksPerInterval;
}

// as gptp.c: 2^logInterval s, from 7.8 ms to 256 s
uint32_t ptp_gptp_log_to_us(int8_t logInterval) {
    int l = (logInterval < -7) ? -7 : ((logInterval > 8) ? 8 : logInterval);
    return (l >= 0) ? (1000000u << l) : (1000000u >> -l);
}

int64_t ptp_gptp_log_to_ns(int8_t logInterval) {
    int l = (logInterval < -7) ? -7 : ((logInterval > 8) ? 8 : logInterval);
    return (l >= 0) ? (1000000000ll << l) : (1000000000ll >> -l);
}

void ptp_gptp_bmca_reselect(void) {
}

// what the message helpers (gptp_msg.c) and a message interval request (gptp_signaling.c) call besides
bool ptp_gptp_profile_is_gptp(void) {
    return true;
}

void ptp_master_update_intervals(void) {
}

void ptp_gptp_rsync_update(void) {
}

// what the exchanges hand to the rate reported on taking over as grandmaster
static unsigned sIngress, sPoints, sRestarts, sFullClears;
static double sCf3Ns;

void ptp_gptp_takeover_response_ingress(const TimestampI *pT4) {
    (void)pT4;
    sIngress++;
}

void ptp_gptp_takeover_rate_point(const TimestampI *pT3, double cf3Ns, const TimestampI *pT4) {
    (void)pT3;
    (void)pT4;
    sPoints++;
    sCf3Ns = cf3Ns;
}

// the rate history only: the Syncs followed stay for lastGmPhaseChange
void ptp_gptp_rate_history_cut(void) {
    sRestarts++;
}

// the Syncs followed too: never from the peer delay path, which leaves the phase alone
void ptp_gptp_sync_history_clear(void) {
    sFullClears++;
}

static unsigned sReqSentEvents; // PTP_UEV_PDELAY_REQ_SENT

void ptp_invoke_user_event_cb(PtpUserEventCode uev) {
    sReqSentEvents += (uev == PTP_UEV_PDELAY_REQ_SENT);
}

int flexptpd_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}

// ---- the neighbour: its answers as wire bytes ----

static const uint64_t OWN_ID = 0x0200000000000001ull;  // as the core keeps it: the wire's 8 bytes
static const uint64_t PEER_ID = 0x02000000000000feull;

static void put_be(uint8_t *p, uint64_t v, int n) {
    for (int i = n - 1; i >= 0; i--) {
        p[i] = (uint8_t)v;
        v >>= 8;
    }
}

/**
 * A Pdelay_Resp (t2, two-step) or a Pdelay_Resp_Follow_Up (t3) of the
 * neighbour to request `seq`, its correctionField `cf_ns` (signed), received
 * at `rx`.
 */
static void peer_msg(RawPtpMessage *m, uint8_t type, uint16_t seq, TimestampI t, int64_t cf_ns, TimestampI rx) {
    memset(m, 0, sizeof(*m));
    uint8_t *p = m->data;

    p[0] = 0x10 | type; // majorSdoId 1 (gPTP)
    p[1] = 0x02;        // versionPTP 2
    put_be(p + 2, PTP_PCKT_SIZE_PDELAY_RESP, 2);
    p[6] = (type == PTP_MT_PDelay_Resp) ? 0x02 : 0x00; // twoStepFlag
    put_be(p + 8, (uint64_t)(cf_ns * 65536), 8);        // scaled nanoseconds, two's complement
    memcpy(p + 20, &PEER_ID, 8);
    put_be(p + 28, 1, 2);
    put_be(p + 30, seq, 2);
    p[32] = 5;
    p[33] = 0x7f;

    // requestReceiptTimestamp or responseOriginTimestamp
    put_be(p + 34, (uint64_t)t.sec, 6);
    put_be(p + 40, (uint32_t)t.nanosec, 4);

    // requestingPortIdentity: ours
    memcpy(p + 44, &OWN_ID, 8);
    put_be(p + 52, PTP_PORT_ID, 2);

    m->size = PTP_PCKT_SIZE_PDELAY_RESP;
    m->ts = rx;
}

static void rx(const RawPtpMessage *m) {
    PtpHeader h;
    ptp_extract_header(&h, m->data);
    ptp_gptp_pdelay_rx(m, &h);
}

static TimestampI ts(int64_t sec, int32_t ns) {
    TimestampI t = {sec, ns};
    return t;
}

// t + ns, for a later instant (nanoseconds 0 to 10^9 - 1, as on the wire)
static TimestampI plus(TimestampI t, int64_t ns) {
    TimestampI r;
    nsToTsI(&r, nsI(&t) + ns);
    return r;
}

static int64_t sExchange; // exchanges so far: each a second after the one before

/**
 * One complete exchange: the request, its egress timestamp t1, the response
 * (t2, received at t4 = t1 + rtt) and its Follow_Up (t3 = t2 + turnaround),
 * with the correctionFields cf2 and cf3. Both clocks run at the same rate, so
 * the neighborRateRatio is 1 and the exchange measures
 * (rtt - (turnaround + cf3 - cf2)) / 2.
 */
static bool exchange(int64_t rtt, int64_t turnaround, int64_t cf2, int64_t cf3) {
    unsigned before = sSentN;
    ptp_gptp_pdelay_tick();
    if (sSentN != before + 1 || sSent.pTxCb == NULL) {
        return false;
    }

    PtpHeader req;
    ptp_extract_header(&req, sSent.data);

    // t1 just before a second boundary of ours, t2 just before one of the neighbour's: rtt and the turnaround
    // borrow across it
    int64_t n = sExchange++;
    TimestampI t1 = ts(1000 + n, 999999950);
    TimestampI t2 = ts(5000 + n, 999999990);
    TimestampI t3 = plus(t2, turnaround);
    TimestampI t4 = plus(t1, rtt);

    RawPtpMessage tx = sSent;
    tx.ts = t1;
    tx.pTxCb(&tx);

    RawPtpMessage m;
    peer_msg(&m, PTP_MT_PDelay_Resp, req.sequenceID, t2, cf2, t4);
    rx(&m);
    peer_msg(&m, PTP_MT_PDelay_Resp_Follow_Up, req.sequenceID, t3, cf3, zeroTs);
    rx(&m);

    return !PD.inFlight;
}

static void start(void) {
    memset(&S, 0, sizeof(S));
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.enabled = true;
    S.gptp.linkUp = true;
    S.gptp.computeNrr = true;
    S.gptp.computeDelay = true;
    S.gptp.neighborPropDelayThresh_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_THRESH_NS;
    S.gptp.neighborPropDelayFloor_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS;
    S.gptp.allowedLostResponses = PTP_GPTP_ALLOWED_LOST_RESPONSES;
    ptp_gptp_pdelay_reset();
}

/**
 * The delay where each stage leaves it: the filter, asCapable, the slave's
 * meanPathDelay and a Sync's time error from it, the status block.
 */
static void check_path(const char *what, int64_t want) {
    CHECK(PD.delayValid && PD.meanLinkDelay == want, "%s: meanLinkDelay %" PRId64 " ns (want %" PRId64 ")", what,
          PD.meanLinkDelay, want);
    CHECK(PD.asCapable, "%s: asCapable kept", what);
    CHECK(nsI(&S.network.meanPathDelay) == want, "%s: the slave's meanPathDelay %" PRId64 " ns", what,
          nsI(&S.network.meanPathDelay));

    // the slave's steps on a Sync whose (t2 - t1) is 500 ns (slave.c: - meanPathDelay, then normTime)
    TimestampI d;
    TimestampI sync;
    nsToTsI(&sync, 500);
    subTime(&d, &sync, &S.network.meanPathDelay);
    normTime(&d);
    CHECK(nsI(&d) == 500 - want, "%s: a Sync 500 ns late gives a time error of %" PRId64 " ns (want %" PRId64 ")",
          what, nsI(&d), 500 - want);

    PtpGptpStatus st;
    ptp_gptp_publish_status();
    ptp_gptp_get_status(&st);
    CHECK(st.meanLinkDelay_ns == want && st.asCapable && st.isMeasuringDelay,
          "%s: status block meanLinkDelay_ns %" PRId64 ", asCapable %u", what, st.meanLinkDelay_ns,
          (unsigned)st.asCapable);
}

// ---- the cases ----

// -80, -1, 0 and -150 ns, each from raw exchanges: the turnaround longer than the round trip by twice the delay
static void test_raw_exchanges(void) {
    static const struct {
        const char *what;
        int64_t rtt, turnaround, cf2, cf3, want;
    } cases[] = {
        {"-80 ns", 1000, 1160, 0, 0, -80},
        {"-80 ns, part of it in negative correctionFields", 1000, 1200, 25, -15, -80},
        {"-1 ns", 1000, 1002, 0, 0, -1},
        {"0 ns", 1000, 1000, 0, 0, 0},
        {"-150 ns (the floor)", 1000, 1300, 0, 0, -150},
        {"-150 ns, part of it in negative correctionFields", 1000, 1350, 25, -25, -150},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        start();
        bool done = true;
        // the first exchange gives no neighborRateRatio yet; a full filter after seven
        for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
            done = exchange(cases[i].rtt, cases[i].turnaround, cases[i].cf2, cases[i].cf3) && done;
        }
        CHECK(done, "%s: %d exchanges completed", cases[i].what, PTP_GPTP_DELAY_FILTER_LEN);
        CHECK(PD.nrrValid && PD.nrr == 1.0, "%s: neighborRateRatio 1", cases[i].what);
        check_path(cases[i].what, cases[i].want);
    }
}

// a ring of negative, zero and positive samples: the median of the signed values
static void test_median_of_signed_samples(void) {
    static const int64_t delays[PTP_GPTP_DELAY_FILTER_LEN] = {3, -80, -1, 0, -263, 2, -5};
    start();
    for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
        exchange(1000, 1000 - 2 * delays[k], 0, 0);
    }
    // sorted -263 -80 -5 -1 0 2 3; unsigned, the negatives would sort last and give -263
    check_path("median of {3, -80, -1, 0, -263, 2, -5}", -1);
}

// the judgement alone (Milan v1.2 4.2.6.1.1, 4.2.6.2.7; IEEE 802.1AS-2020 11.2.2): only above the threshold (below
// the floor: test_pdelay_floor.c)
static void test_judge(void) {
    static const int64_t keep[] = {-150, -80, -1, 0, 799, 800};
    for (size_t i = 0; i < sizeof(keep) / sizeof(keep[0]); i++) {
        start();
        exchange(1000, 1000, 0, 0);
        exchange(1000, 1000, 0, 0);
        PD.meanLinkDelay = keep[i];
        ptp_gptp_pdelay_judge();
        CHECK(PD.asCapable, "judge: meanLinkDelay %" PRId64 " ns keeps asCapable", keep[i]);
    }

    start();
    exchange(1000, 1000, 0, 0);
    exchange(1000, 1000, 0, 0);
    PD.meanLinkDelay = 801;
    ptp_gptp_pdelay_judge();
    CHECK(!PD.asCapable, "judge: meanLinkDelay 801 ns clears asCapable (the threshold, 800 ns)");
}

/**
 * The Milan response policy (pdelay2011): a response completes its exchange up to half the current request interval
 * after the request (t4 - t1), and at the shortest intervals up to 15.006181 ms as before; a later one is left to
 * count as lost. Without the policy a response completes until the next request (IEEE 802.1AS-2020 11.2.19).
 */
static void test_response_deadline(void) {
    static const struct {
        int8_t logPdelay;
        int64_t limit;
    } at[] = {{0, 500000000}, {-1, 250000000}, {1, 1000000000}, {-5, 15625000}, {-6, 15006181}, {-7, 15006181}};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        int64_t limit = at[i].limit;

        start();
        S.gptp.pdelay2011 = true;
        S.gptp.allowedLostResponses = 3;
        S.gptp.logPdelay = at[i].logPdelay;
        exchange(1000, 1000, 0, 0);
        exchange(1000, 1000, 0, 0);

        bool done = true;
        for (int k = 0; k < 6; k++) {
            done = exchange(limit, limit, 0, 0) && done;
        }
        CHECK(done && PD.asCapable && PD.lostResponses == 0 && PD.meanLinkDelay == 0,
              "deadline: logPdelay %d, responses %" PRId64 " ns after their requests complete, asCapable kept",
              at[i].logPdelay, limit);

        // one nanosecond later: each stays open until its interval closes, the fifth in a row clears asCapable
        bool open = true;
        for (int k = 0; k < 5; k++) {
            open = !exchange(limit + 1, limit + 1, 0, 0) && open;
        }
        CHECK(open && PD.asCapable && PD.lostResponses == 4,
              "deadline: logPdelay %d, responses %" PRId64 " ns after their requests are lost, four keep asCapable",
              at[i].logPdelay, limit + 1);
        ptp_gptp_pdelay_tick();
        CHECK(!PD.asCapable, "deadline: logPdelay %d, the fifth clears asCapable", at[i].logPdelay);
    }

    start();
    exchange(1000, 1000, 0, 0);
    exchange(1000, 1000, 0, 0);
    CHECK(exchange(900000000, 900000000, 0, 0) && PD.asCapable,
          "deadline: without the policy a response 900 ms after its request completes");

    // an interval no port is given: the limit stays a number of nanoseconds, the longest one taken
    static const int8_t beyond[] = {35, 127};
    for (size_t i = 0; i < sizeof(beyond) / sizeof(beyond[0]); i++) {
        start();
        S.gptp.pdelay2011 = true;
        S.gptp.logPdelay = beyond[i];
        bool done = exchange(3600000000000ll, 3600000000000ll, 0, 0);
        done = exchange(3600000000000ll, 3600000000000ll, 0, 0) && done;
        CHECK(done && PD.asCapable, "deadline: logPdelay %d, a response an hour after its request completes",
              beyond[i]);
    }
}

/**
 * A request sent at t1: its sequenceId.
 */
static uint16_t request(TimestampI t1) {
    ptp_gptp_pdelay_tick();

    PtpHeader req;
    ptp_extract_header(&req, sSent.data);

    RawPtpMessage tx = sSent;
    tx.ts = t1;
    tx.pTxCb(&tx);

    return req.sequenceID;
}

/**
 * The neighbour's answer to request `seq` sent at t1, received `age` after it: its clock is 4000 s ahead of ours at
 * the same rate, and the link has no delay.
 */
static void answer(RawPtpMessage *resp, RawPtpMessage *fu, uint16_t seq, TimestampI t1, int64_t age) {
    TimestampI t2 = plus(t1, 4000 * 1000000000ll);
    peer_msg(resp, PTP_MT_PDelay_Resp, seq, t2, 0, plus(t1, age));
    peer_msg(fu, PTP_MT_PDelay_Resp_Follow_Up, seq, plus(t2, age), 0, zeroTs);
}

/**
 * A reset of the port between a request and its answer (the link went down and came back): the next request does
 * not take the sequenceId of the one before the reset (the MDPdelayReq state machine of IEEE 802.1AS-2020 11.2.19
 * does not put it back to a fixed value when it starts over; the clause number of that state is not verified here),
 * so that answer, and that request's egress timestamp, belong to no open exchange.
 */
static void test_reset_stale_answer(void) {
    start();
    S.gptp.pdelay2011 = true;

    TimestampI t1 = ts(1000, 0);
    uint16_t before = request(t1);
    RawPtpMessage oldTx = sSent;
    oldTx.ts = t1;

    RawPtpMessage resp, fu;
    answer(&resp, &fu, before, t1, 400000000);

    // the reset, and the next request 250 ms after the first
    ptp_gptp_pdelay_reset();
    TimestampI t1b = plus(t1, 250000000);
    uint16_t after = request(t1b);
    CHECK(after == (uint16_t)(before + 1), "reset: the sequenceId runs on, %u then %u", before, after);

    rx(&resp);
    rx(&fu);
    oldTx.pTxCb(&oldTx);
    CHECK(PD.inFlight && !PD.haveResp && !PD.delayValid && !PD.asCapable && nsI(&PD.t1) == nsI(&t1b),
          "reset: the answer to the request before it completes nothing (meanLinkDelay %" PRId64 " ns)",
          PD.meanLinkDelay);

    answer(&resp, &fu, after, t1b, 1000);
    rx(&resp);
    rx(&fu);
    CHECK(!PD.inFlight && PD.delayValid && PD.meanLinkDelay == 0, "reset: the new request's own answer completes it");
}

/**
 * Between a reset and the first request after it nothing has been asked: the answers to the last request before the
 * reset, which still carry the sequenceId the port holds, are not counted, in either profile. No responder is seen,
 * no loss is counted for a request never sent, and no run towards the multiple-responder cease starts.
 */
static void test_reset_gap(void) {
    static const uint64_t OTHER_ID = 0x02000000000000fdull;

    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        start();
        S.gptp.pdelay2011 = (milan != 0);
        S.gptp.allowedLostResponses = 3;
        S.gptp.ceaseS = 300;
        exchange(1000, 1000, 0, 0);
        exchange(1000, 1000, 0, 0);

        TimestampI t1 = ts(2000, 0);
        uint16_t seq = request(t1);

        RawPtpMessage resp, fu, other;
        answer(&resp, &fu, seq, t1, 400000000);
        other = resp;
        memcpy(other.data + 20, &OTHER_ID, 8);

        ptp_gptp_pdelay_reset();

        // the same answer twice, and one from another clock
        rx(&resp);
        rx(&resp);
        rx(&other);
        rx(&fu);
        CHECK(PD.responses == 0 && !PD.haveResp && !PD.inFlight && !PD.multipleResponders && !PD.otherClock &&
                  PD.multipleTotal == 0,
              "gap: %s, answers to the request before the reset are not counted before a new request", profile);

        request(plus(t1, 250000000));
        CHECK(PD.lostTotal == 0 && PD.lostResponses == 0 && PD.otherRun == 0 && PD.inFlight,
              "gap: %s, the first request after the reset starts with no loss and no cease run", profile);
    }
}

/**
 * A new run of the stack starts its Pdelay_Req sequenceId where its seed puts it, not at a fixed value: the answer to
 * the first request of the run before, still on its way, names no request of this run. From there the sequenceId
 * counts up by one, across 65535 too.
 */
static void test_run_start(void) {
    start();
    S.gptp.pdelay2011 = true;
    ptp_gptp_pdelay_seed(0x1234abcd);
    ptp_gptp_pdelay_reset();

    TimestampI t1 = ts(1000, 0);
    uint16_t first = request(t1);

    RawPtpMessage resp, fu;
    answer(&resp, &fu, first, t1, 400000000);

    // the next run: nothing kept but what the seed gives
    start();
    S.gptp.pdelay2011 = true;
    ptp_gptp_pdelay_seed(0x9e3779b9);
    ptp_gptp_pdelay_reset();

    TimestampI t1b = plus(t1, 250000000);
    uint16_t again = request(t1b);
    rx(&resp);
    rx(&fu);
    CHECK(again != first && PD.inFlight && !PD.haveResp && !PD.delayValid,
          "start: the first request of a run is %u, that of the run before was %u, whose answer completes nothing",
          again, first);

    start();
    ptp_gptp_pdelay_seed(0x0000fffe);
    ptp_gptp_pdelay_reset();
    uint16_t a = request(t1);
    uint16_t b = request(plus(t1, 1000000000));
    CHECK(a == 0xffff && b == 0, "start: seeded at 65534, the requests carry %u then %u", a, b);
}

/**
 * The response limit is that of the interval a request was sent at: a message interval request (IEEE 802.1AS-2020
 * 10.6.4.3) that changes the interval before the answer arrives does not move it.
 */
static void test_response_limit_of_the_request(void) {
    static const struct {
        int8_t to;
        int64_t age;
        bool completes;
    } at[] = {{-3, 200000000, true}, {1, 600000000, false}};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        start();
        S.gptp.pdelay2011 = true;

        TimestampI t1 = ts(1000, 0);
        uint16_t seq = request(t1);
        S.gptp.logPdelay = at[i].to;

        RawPtpMessage resp, fu;
        answer(&resp, &fu, seq, t1, at[i].age);
        rx(&resp);
        rx(&fu);
        CHECK(PD.inFlight == !at[i].completes,
              "limit: a request sent at logPdelay 0, then the interval set to %d: an answer after %" PRId64 " ns %s",
              at[i].to, at[i].age, at[i].completes ? "completes" : "is left to count as lost");
    }
}

// the egress timestamp of the last request sent, reported at the clock's time now
static void egress(void) {
    RawPtpMessage tx = sSent;
    tx.ts = ts(1000, 0);
    tx.pTxCb(&tx);
}

/**
 * The exchanges kept for the rate reported on taking over: each two-step one with its Pdelay_Resp_Follow_Up's
 * correctionField, fractional ns included; and they start over on an exchange that gives no rate (neighbour rate
 * ratio not computed, a one-step responder) and when the neighbour is lost.
 */
static void test_takeover_feed(void) {
    start();
    sIngress = sPoints = sRestarts = sFullClears = 0;
    exchange(1000, 1000, 0, 0);
    exchange(1000, 1000, 0, 0);
    CHECK(sIngress == 2 && sPoints == 2 && sRestarts == 0, "takeover: two exchanges kept (%u, %u, %u)", sIngress,
          sPoints, sRestarts);

    // a Pdelay_Resp_Follow_Up with a correctionField of -0.5 ns
    unsigned before = sSentN;
    ptp_gptp_pdelay_tick();
    CHECK(sSentN == before + 1, "takeover: a request");
    PtpHeader req;
    ptp_extract_header(&req, sSent.data);
    RawPtpMessage tx = sSent;
    tx.ts = ts(2000, 0);
    tx.pTxCb(&tx);
    RawPtpMessage m;
    peer_msg(&m, PTP_MT_PDelay_Resp, req.sequenceID, ts(6000, 0), 0, ts(2000, 1000));
    rx(&m);
    peer_msg(&m, PTP_MT_PDelay_Resp_Follow_Up, req.sequenceID, ts(6000, 1000), 0, zeroTs);
    put_be(m.data + 8, (uint64_t)(int64_t)-32768, 8);
    rx(&m);
    CHECK(sPoints == 3 && sCf3Ns == -0.5 && PD.cf3 == -1, "takeover: correctionField -0.5 ns kept as %.4f ns", sCf3Ns);

    S.gptp.computeNrr = false;
    exchange(1000, 1000, 0, 0);
    exchange(1000, 1000, 0, 0);
    CHECK(sPoints == 3 && sRestarts == 1, "takeover: neighbour rate ratio not computed, the history starts over once");
    S.gptp.computeNrr = true;
    exchange(1000, 1000, 0, 0);
    CHECK(sPoints == 4 && sRestarts == 2, "takeover: neighbour rate ratio computed again, the history starts over");

    // a one-step response: the turnaround in its correctionField, no t3 in the neighbour's clock
    before = sSentN;
    ptp_gptp_pdelay_tick();
    ptp_extract_header(&req, sSent.data);
    tx = sSent;
    tx.ts = ts(3000, 0);
    tx.pTxCb(&tx);
    peer_msg(&m, PTP_MT_PDelay_Resp, req.sequenceID, ts(7000, 0), 1000, ts(3000, 2000));
    m.data[6] = 0x00;
    rx(&m);
    CHECK(!PD.inFlight && sPoints == 4 && sRestarts == 3, "takeover: a one-step responder, the history starts over");

    // no answers: the neighbour is lost (the requests leave)
    unsigned restarts = sRestarts;
    for (int k = 0; k < PTP_GPTP_ALLOWED_LOST_RESPONSES + 3; k++) {
        ptp_gptp_pdelay_tick();
        egress();
    }
    CHECK(!PD.isMeasuringDelay && sRestarts > restarts, "takeover: the neighbour lost, the history starts over");
    CHECK(sFullClears == 0, "takeover: the Syncs followed are kept through all of it (%u full clears)", sFullClears);
}

// ---- the send schedule ----

#define TICK_NS ((int64_t)PTP_HEARTBEAT_TICK_US * 1000)
#define INTERVAL_NS ((int64_t)1000000000)

static uint32_t sRng;

static uint32_t rng(void) {
    sRng = sRng * 1664525u + 1013904223u;
    return sRng >> 8;
}

// how late the task handles a wake: mostly 20-100 us, one in eight 600-900 us
static int64_t wake_latency(void) {
    uint32_t r = rng();
    return (r % 8 == 0) ? 600000 + r % 300000 : 20000 + r % 80000;
}

// how long a request waits in the transmit queue: mostly 10-60 us, one in eight 0.5-2 ms (an event message before it)
static int64_t queue_delay(void) {
    uint32_t r = rng();
    return (r % 8 == 0) ? 500000 + r % 1500000 : 10000 + r % 50000;
}

/**
 * The PTP task over `n` requests at the 1 s interval: a heartbeat tick every 31.25 ms of the monotonic clock and the
 * Pdelay timer's expiry, each handled one wake latency late, in the order they are handled. Each request leaves a
 * queue delay after it is queued, and its egress timestamp comes back 30 us later. No request is answered. With
 * `timer` false the timer never fires: the ticks alone. The intervals between the requests on the wire in `out`; the
 * requests the timer sent counted in `byTimer`.
 */
static void schedule_run(bool milan, bool timer, int n, int64_t *out, int *byTimer) {
    start();
    S.gptp.pdelay2011 = milan;
    sTicksPerInterval = INTERVAL_NS / TICK_NS;
    sMonoDriven = true;
    sMonoNs = 0;
    sTimerAtNs = -1;
    sRng = 1;
    *byTimer = 0;

    int64_t tickAt = TICK_NS;
    int64_t tickWake = tickAt + wake_latency();
    int64_t timerWake = INT64_MAX;
    int64_t egressWake = INT64_MAX;
    int64_t last = -1;
    int k = 0;

    while (k < n) {
        // the timer set again since its last expiry: one wake latency after the time it is set for
        if (sTimerAtNs >= 0) {
            timerWake = timer ? MAX(sTimerAtNs, sMonoNs) + wake_latency() : INT64_MAX;
            sTimerAtNs = -1;
        }

        if (egressWake < MIN(tickWake, timerWake)) {
            sMonoNs = MAX(sMonoNs, egressWake);
            egressWake = INT64_MAX;
            egress();
            continue;
        }

        unsigned before = sSentN;
        bool fromTimer = timerWake < tickWake;

        if (fromTimer) {
            sMonoNs = MAX(sMonoNs, timerWake);
            timerWake = INT64_MAX;
            ptp_gptp_pdelay_timer();
        } else {
            sMonoNs = MAX(sMonoNs, tickWake);
            tickAt += TICK_NS;
            tickWake = tickAt + wake_latency();
            ptp_gptp_pdelay_tick();
        }

        if (sSentN == before) {
            continue;
        }

        int64_t wire = sSentAtNs + queue_delay();
        egressWake = wire + 30000;

        if (last >= 0) {
            out[k++] = wire - last;
            *byTimer += fromTimer;
        }
        last = wire;
    }

    sMonoDriven = false;
    sTicksPerInterval = 1;
}

/**
 * IEEE 802.1AS-2020 11.2.19.2.1, Figure 11-9: the request interval runs from the last request sent. The task handles
 * some ticks late: a request sent on a late tick, then a tick handled on time, would make an interval shorter than
 * 1 s. Over 1000 requests none is, and they keep the cadence: the mean interval within 0.1 % of 1 s.
 */
static void test_send_schedule(void) {
    enum { N = 1000 };
    static int64_t iv[N];

    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        for (int timer = 1; timer >= 0; timer--) {
            const char *wake = timer ? "ticks and timer" : "ticks alone";
            int byTimer;
            schedule_run(milan, timer, N, iv, &byTimer);

            int64_t lo = INT64_MAX;
            int64_t sum = 0;
            for (int i = 0; i < N; i++) {
                lo = MIN(lo, iv[i]);
                sum += iv[i];
            }
            double mean = (double)sum / N;

            CHECK(lo >= INTERVAL_NS, "schedule, %s, %s: shortest of %d intervals %" PRId64 " ns, not below 1 s",
                  profile, wake, N, lo);

            if (timer) {
                CHECK(fabs(mean - INTERVAL_NS) <= 1e-3 * INTERVAL_NS,
                      "schedule, %s: mean interval %.0f ns, within 0.1 %% of 1 s", profile, mean);
                CHECK(byTimer > 0, "schedule, %s: %d of %d requests held to the end of their interval", profile,
                      byTimer, N);
            }
        }
    }
}

/**
 * A request held past its tick: the request before still takes its answer until it is sent, and an expiry of the
 * timer after a reset sends nothing.
 */
static void test_held_request(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        start();
        S.gptp.pdelay2011 = milan;
        sTicksPerInterval = INTERVAL_NS / TICK_NS;
        sMonoDriven = true;
        sTimerAtNs = -1;

        // the first request on a tick handled 500 us late
        sMonoNs = 10 * INTERVAL_NS + 500000;
        TimestampI t1 = ts(1000, 0);
        uint16_t seq = request(t1);

        // the ticks of the next second, the last one handled on time
        unsigned before = sSentN;
        for (uint32_t i = 1; i < sTicksPerInterval; i++) {
            sMonoNs = 10 * INTERVAL_NS + i * TICK_NS;
            ptp_gptp_pdelay_tick();
        }
        sMonoNs = 11 * INTERVAL_NS;
        ptp_gptp_pdelay_tick();
        CHECK(sSentN == before && PD.held && sTimerAtNs == 11 * INTERVAL_NS + 500000,
              "held, %s: the tick 500 us early sends nothing, the timer is set for the end of the interval", profile);

        // the answer comes while the request is held
        RawPtpMessage resp, fu;
        answer(&resp, &fu, seq, t1, 1000);
        rx(&resp);
        rx(&fu);
        CHECK(!PD.inFlight && PD.delayValid && PD.lostResponses == 0,
              "held, %s: the request before completes with an answer that comes while the next is held", profile);

        // the timer
        sMonoNs = 11 * INTERVAL_NS + 500000 + 50000;
        ptp_gptp_pdelay_timer();
        CHECK(sSentN == before + 1 && !PD.held && sSentAtNs - (10 * INTERVAL_NS + 500000) == INTERVAL_NS + 50000,
              "held, %s: the timer sends it, %" PRId64 " ns after the one before", profile,
              sSentAtNs - (10 * INTERVAL_NS + 500000));

        // held again, then a reset: the timer's expiry is for a request no longer held
        sMonoNs += INTERVAL_NS - 1;
        PD.tmr = sTicksPerInterval - 1;
        ptp_gptp_pdelay_tick();
        bool held = PD.held;
        before = sSentN;
        ptp_gptp_pdelay_reset();
        sMonoNs += 1;
        ptp_gptp_pdelay_timer();
        CHECK(held && PD.tmr == UINT16_MAX && sSentN == before,
              "held, %s: after a reset the timer sends nothing; the first request is due on the next tick", profile);

        sMonoDriven = false;
        sTicksPerInterval = 1;
    }
}

/**
 * The ticks of the daemon on the driven clock, from 10 s on: a request on the first, handled `late` ns late.
 */
static void schedule_start(bool milan, int64_t late) {
    start();
    S.gptp.pdelay2011 = milan;
    sTicksPerInterval = INTERVAL_NS / TICK_NS;
    sMonoDriven = true;
    sTimerAtNs = -1;
    sMonoNs = 10 * INTERVAL_NS + late;
    ptp_gptp_pdelay_tick();
}

// the ticks of the interval after the first request, on time
static void schedule_ticks(void) {
    for (uint32_t i = 1; i <= sTicksPerInterval; i++) {
        sMonoNs = 10 * INTERVAL_NS + i * TICK_NS;
        ptp_gptp_pdelay_tick();
    }
}

static void schedule_end(void) {
    sMonoDriven = false;
    sTicksPerInterval = 1;
    sQueueNs = 0;
}

/**
 * The interval runs from the actual send. A request that the task, preempted, hands to the queue 850 us after it took
 * the clock, and that leaves 30 us later: the next is held to a whole interval after its egress timestamp came back.
 * One whose egress is never reported may still be in the queue until its message's time to live runs out, and may
 * have gone just before: the interval runs from that expiry, with the margin for an egress nobody saw.
 */
static void test_interval_from_the_send(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        sQueueNs = 850000;
        schedule_start(milan, 0);
        sQueueNs = 0;
        sMonoNs += 30000;
        egress();
        int64_t left = sMonoNs;

        unsigned before = sSentN;
        schedule_ticks();
        CHECK(sSentN == before && PD.held && sTimerAtNs == left + INTERVAL_NS,
              "from the send, %s: the request 880 us late in the queue holds the next to its egress + 1 s", profile);

        schedule_start(milan, 0);
        int64_t ttl = (FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2) * TICK_NS;
        int64_t expired = 10 * INTERVAL_NS + ttl; // the heartbeat after the one that releases the message

        before = sSentN;
        schedule_ticks();
        CHECK(sSentN == before && PD.held && sTimerAtNs == expired + INTERVAL_NS + ttl,
              "from the send, %s: no egress reported, the next waits for its message to expire, then an interval and "
              "the margin", profile);

        sMonoNs = expired + INTERVAL_NS + ttl;
        ptp_gptp_pdelay_timer();
        CHECK(sSentN == before + 1, "from the send, %s: then it goes", profile);

        schedule_end();
    }
}

/**
 * A full transmit queue refuses a request: nothing is sent, so nothing is counted as sent or lost for it, and it goes
 * again on the next tick, with the next sequenceId, without closing the window before it a second time.
 */
static void test_refused_request(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        uint16_t seq = PD.seq;

        // the queue full on the tick the next is due
        sRefuse = 1;
        unsigned sent = sSentN;
        unsigned events = sReqSentEvents;
        schedule_ticks();
        uint32_t lost = PD.lostTotal;
        CHECK(sSentN == sent && sReqSentEvents == events && !PD.inFlight && PD.seq == seq && PD.tmr == UINT16_MAX,
              "refused, %s: nothing sent, none counted as sent, due again on the next tick", profile);

        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
        PtpHeader h;
        ptp_extract_header(&h, sSent.data);
        CHECK(sSentN == sent + 1 && sReqSentEvents == events + 1 && h.sequenceID == (uint16_t)(seq + 1) &&
                  PD.lostTotal == lost,
              "refused, %s: sent on the next tick as #%u after #%u, no loss counted for it (%u lost)", profile,
              h.sequenceID, seq, (unsigned)(PD.lostTotal - lost));

        schedule_end();
    }
}

/**
 * A reset (a configuration change, a link down and up) does not forget the last request: the first after it, due on
 * the next tick, is held to a whole interval after the last one.
 */
static void test_reset_keeps_the_interval(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        int64_t left = sMonoNs;

        sMonoNs += 400000000;
        ptp_gptp_pdelay_reset();
        unsigned before = sSentN;
        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
        CHECK(sSentN == before && PD.held && sTimerAtNs == left + INTERVAL_NS,
              "reset, %s: the first request after it is held to 1 s after the last", profile);

        sMonoNs = left + INTERVAL_NS;
        ptp_gptp_pdelay_timer();
        CHECK(sSentN == before + 1 && sSentAtNs - left == INTERVAL_NS, "reset, %s: then it goes, 1 s after", profile);

        schedule_end();
    }
}

/**
 * At the shortest interval, 2^-7 s, the floor is 7 812 500 ns, not the 7 812 us of the interval in microseconds: a
 * request on a tick 23 437 750 ns late, then a tick on time, holds the next for the last 250 ns.
 */
static void test_shortest_interval(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 23437750);
        S.gptp.logPdelay = -7;
        sTicksPerInterval = 1;
        egress();
        int64_t left = sMonoNs;

        unsigned before = sSentN;
        sMonoNs = 10 * INTERVAL_NS + TICK_NS;
        ptp_gptp_pdelay_tick();
        CHECK(sSentN == before && PD.held && sTimerAtNs - left == 7812500,
              "log -7, %s: the tick %" PRId64 " ns after the request holds the next to 7812500 ns", profile,
              sMonoNs - left);

        schedule_end();
    }
}

// the ticks on their grid from the clock's time now, with the timer when it is due before the next, until a request
// is sent (at most two intervals)
static void run_until_sent(void) {
    unsigned before = sSentN;
    int64_t tick = (sMonoNs / TICK_NS + 1) * TICK_NS;
    int64_t end = sMonoNs + 2 * INTERVAL_NS;

    while ((sSentN == before) && (sMonoNs < end)) {
        if ((sTimerAtNs >= 0) && (sTimerAtNs < tick)) {
            sMonoNs = MAX(sMonoNs, sTimerAtNs);
            sTimerAtNs = -1;
            ptp_gptp_pdelay_timer();
        } else {
            sMonoNs = tick;
            tick += TICK_NS;
            ptp_gptp_pdelay_tick();
        }
    }
}

/**
 * The task, held up, hands a request to the driver 850 ms after it queued it, and the driver reports its timestamp
 * lost: the request left then, so the next waits a whole interval from that report, and the margin for an egress
 * not reported.
 */
static void test_lost_timestamp(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        schedule_ticks();
        int64_t queued = sSentAtNs;

        sMonoNs = queued + 850000000;
        ptp_gptp_pdelay_req_lost(&sSent, true);
        int64_t lost = sMonoNs;

        run_until_sent();
        int64_t ttl = (FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2) * TICK_NS;
        CHECK(sSentAtNs - lost >= INTERVAL_NS + ttl,
              "lost timestamp, %s: the next %" PRId64 " ns after the report of the one handed on 850 ms late", profile,
              sSentAtNs - lost);

        schedule_end();
    }
}

/**
 * At 2^-3 s, a request the task has queued but not yet handed to the driver: ten ticks over 850 ms while it waits
 * (the task held up) send nothing, as it may still go. It leaves, and the next goes 125 ms after it.
 */
static void test_request_still_queued(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        S.gptp.logPdelay = -3;
        sTicksPerInterval = 4;
        egress();
        schedule_ticks();
        int64_t queued = sSentAtNs;
        uint16_t seq = PD.seq;

        unsigned before = sSentN;
        for (int i = 1; i <= 10; i++) {
            sMonoNs = queued + i * 85000000;
            ptp_gptp_pdelay_tick();
            if ((sTimerAtNs >= 0) && (sTimerAtNs <= sMonoNs)) {
                sTimerAtNs = -1;
                ptp_gptp_pdelay_timer();
            }
        }
        CHECK(sSentN == before, "still queued, %s: ten ticks over 850 ms send nothing (%u sent)", profile,
              sSentN - before);

        sMonoNs += 30000;
        egress();
        int64_t left = sMonoNs;

        run_until_sent();
        PtpHeader h;
        ptp_extract_header(&h, sSent.data);
        CHECK(sSentN == before + 1 && sSentAtNs - left == INTERVAL_NS / 8 && h.sequenceID == (uint16_t)(seq + 1),
              "still queued, %s: then #%u goes %" PRId64 " ns after #%u left", profile, h.sequenceID,
              sSentAtNs - left, seq);

        schedule_end();
    }
}

/**
 * The driver could not send a request (the network stack refused it): it never left, so it is not counted as lost,
 * and it goes again on the next tick with the same sequenceId.
 */
static void test_failed_send(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        schedule_ticks();
        uint16_t seq = PD.seq;
        uint32_t lost = PD.lostTotal;

        sMonoNs += 1000000;
        ptp_gptp_pdelay_req_lost(&sSent, false);

        unsigned before = sSentN;
        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
        PtpHeader h;
        ptp_extract_header(&h, sSent.data);
        CHECK(sSentN == before + 1 && h.sequenceID == seq && PD.lostTotal == lost,
              "failed send, %s: sent again on the next tick as #%u (#%u failed), %u lost for it", profile,
              h.sequenceID, seq, (unsigned)(PD.lostTotal - lost));

        TimestampI t1 = ts(1004, 0);
        RawPtpMessage tx = sSent;
        tx.ts = t1;
        tx.pTxCb(&tx);
        RawPtpMessage resp, fu;
        answer(&resp, &fu, h.sequenceID, t1, 1000);
        rx(&resp);
        rx(&fu);
        CHECK(!PD.inFlight && PD.lostResponses == 0, "failed send, %s: the request sent again is answered", profile);

        schedule_end();
    }
}

/**
 * The task falls behind: a request waits in the transmit pipe while 20 heartbeats are handled 40 ms apart, is handed
 * to the driver on its last one, and the same pass's heartbeat releases its message, so its egress report finds
 * nothing and never comes. The next waits a whole interval and the margin from that expiry, not from the enqueue.
 */
static void test_sent_as_it_expires(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        schedule_ticks();
        int64_t queued = sSentAtNs;
        unsigned before = sSentN;

        // 200 ms stalled, then a heartbeat every 40 ms
        int64_t wire = 0;
        for (int i = 1; i <= FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2; i++) {
            sMonoNs = queued + 200000000 + i * 40000000ll;
            ptp_gptp_pdelay_tick();
            if (i == FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS) {
                wire = sMonoNs + 30000;
            }
        }

        run_until_sent();
        CHECK(sSentN == before + 1 && sSentAtNs - wire >= INTERVAL_NS,
              "sent as it expires, %s: the next %" PRId64 " ns after the one handed on at its last heartbeat", profile,
              sSentAtNs - wire);

        schedule_end();
    }
}

/**
 * The interval is raised (a Signaling message) between a request that did not go and its going again: the request
 * waits out the new interval from the last one that left, as any request does.
 */
static void test_not_sent_then_longer_interval(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        for (int refused = 0; refused < 2; refused++) {
            const char *how = refused ? "refused by the queue" : "failed send";

            schedule_start(milan, 0);
            egress();
            int64_t left = sMonoNs;

            // the next one is due a second later, and does not go
            sRefuse = refused;
            schedule_ticks();
            if (!refused) {
                ptp_gptp_pdelay_req_lost(&sSent, false);
            }

            // 2 s from now on
            S.gptp.logPdelay = 1;
            sTicksPerInterval = 2 * INTERVAL_NS / TICK_NS;

            unsigned before = sSentN;
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            CHECK(sSentN == before && PD.held && sTimerAtNs == left + 2 * INTERVAL_NS,
                  "%s then 2 s, %s: not sent on the next tick, held to 2 s after the last one that left", how, profile);

            sMonoNs = left + 2 * INTERVAL_NS;
            ptp_gptp_pdelay_timer();
            CHECK(sSentN == before + 1 && !PD.unsent, "%s then 2 s, %s: then it goes", how, profile);

            S.gptp.logPdelay = 0;
            schedule_end();
        }
    }
}

/**
 * The network stack refuses every request while the link stays up: each interval of that is a request that got no
 * answer, and the neighbour is given up after the allowed number, as when the requests go and nothing comes back.
 */
static void test_not_sent_for_good(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        PD.asCapable = true;
        PD.isMeasuringDelay = true;
        uint32_t lost = PD.lostTotal;

        // 12 s of ticks, every request refused by the network stack
        unsigned before = sSentN;
        for (uint32_t i = 1; i <= 12 * sTicksPerInterval; i++) {
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            if (sSentN != before) {
                before = sSentN;
                ptp_gptp_pdelay_req_lost(&sSent, false);
            }
        }

        CHECK(PD.lostTotal - lost >= 10 && !PD.isMeasuringDelay,
              "not sent for good, %s: %u requests counted as not answered in 12 s, the neighbour given up", profile,
              (unsigned)(PD.lostTotal - lost));

        schedule_end();
    }
}

/**
 * A frame the network stack still holds after its timestamp was reported lost. The next request allows for it to
 * leave within a message's time to live of that report (pdelay_due()), and keeps the interval from it then.
 *
 * The stated limit: the port has no sign of a frame held longer, so the next request may follow it early. Nothing on
 * the platform may hold a gPTP frame that long: a queue of its own, and no PAUSE.
 */
static void test_left_after_the_loss_report(void) {
    int64_t ttl = (FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS + 2) * TICK_NS;

    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        egress();
        schedule_ticks();
        int64_t reported = sSentAtNs + 20000000;

        sMonoNs = reported;
        ptp_gptp_pdelay_req_lost(&sSent, true);
        run_until_sent();
        CHECK(sSentAtNs - (reported + ttl) >= INTERVAL_NS,
              "held after the loss report, %s: the next %" PRId64 " ns after a frame that left as late as allowed for",
              profile, sSentAtNs - (reported + ttl));

        int64_t left = reported + 830000000;
        CHECK(sSentAtNs - left < INTERVAL_NS,
              "limit, %s: held 850 ms by the network stack, not seen: the next %" PRId64 " ns after it", profile,
              sSentAtNs - left);

        schedule_end();
    }
}

// a neighbour that answers, asCapable, then the first try of the next request, on the driven clock; the transmit
// queue refuses the next `refuse` tries, this one first
static void capable_then_request(bool milan, uint32_t refuse) {
    start();
    S.gptp.pdelay2011 = milan;
    sMonoDriven = true;
    sMonoNs = 10 * INTERVAL_NS;
    sTicksPerInterval = INTERVAL_NS / TICK_NS;

    for (int i = 0; i < 3; i++) {
        exchange(1000, 1000, 0, 0);
        for (uint32_t k = 1; k < sTicksPerInterval; k++) {
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
        }
        sMonoNs += TICK_NS;
    }

    sRefuse = refuse;
    ptp_gptp_pdelay_tick();
}

// the heartbeats of 2^log s, as gptp.c
static uint32_t ticks_of(int8_t log) {
    return MAX(1, (log < 0) ? 32 >> -log : 32 << log);
}

/**
 * No try of a request goes: the network stack fails it, and the task reads the failure before the next heartbeat, or
 * one or two heartbeats later; or the transmit queue refuses it. Each time the request is tried again, every whole
 * interval since its first try is lost, no more and no fewer, at any interval, and the neighbour is given up at the
 * fifth. While a try's outcome is open, nothing is counted.
 */
static void test_failures_counted_by_time(void) {
    for (int milan = 0; milan < 2; milan++) {
        for (int8_t log = -7; log <= 1; log++) {
            for (uint32_t every = 0; every <= 3; every++) { // heartbeats until a failure is read; 0: refused
                uint32_t ticks = ticks_of(log);
                uint32_t end = 12 * ticks;
                capable_then_request(milan, (every == 0) ? end + 1 : 0);
                S.gptp.allowedLostResponses = 4 - milan; // given up at the fifth in a row, as the Milan requester allows
                S.gptp.logPdelay = log;
                sTicksPerInterval = ticks;
                bool right = PD.asCapable;
                uint32_t before = PD.lostTotal, lost = 0, known = 0, i = 0;

                // up to the first heartbeat with a wrong count
                while (right && (i < end)) {
                    i++;
                    sMonoNs += TICK_NS;
                    if (every == 0) {
                        known = i / ticks;
                    } else if (i % every == 0) {
                        ptp_gptp_pdelay_req_lost(&sSent, false);
                        known = i / ticks;
                    }
                    ptp_gptp_pdelay_tick();
                    lost = PD.lostTotal - before;
                    right = (lost == known) && (PD.asCapable == (known < 5));
                }

                CHECK(right && known == 12,
                      "2^%d s, %s after %u heartbeats, %s, heartbeat %u: %u intervals lost, %u wanted, asCapable %d",
                      log, every ? "failures read" : "refused", (unsigned)every,
                      milan ? "Milan requester" : "default requester", (unsigned)i, (unsigned)lost, (unsigned)known,
                      PD.asCapable);
                S.gptp.logPdelay = 0;
                sRefuse = 0; // at 2 s fewer are tried: the first retry waits out the longer interval
                schedule_end();
            }
        }
    }
}

/**
 * After four intervals of failed tries one goes, just before the fifth ends, and is answered. The heartbeat that ends
 * the fifth may be handled before or after its egress timestamp: four are lost either way, and the neighbour stays.
 */
static void test_sent_before_the_fifth_loss(void) {
    for (int milan = 0; milan < 2; milan++) {
        for (int tickFirst = 0; tickFirst < 2; tickFirst++) {
            capable_then_request(milan, 0);
            S.gptp.allowedLostResponses = 4 - milan;
            uint32_t lost = PD.lostTotal;
            for (uint32_t i = 1; i < 5 * sTicksPerInterval; i++) {
                sMonoNs += TICK_NS;
                ptp_gptp_pdelay_req_lost(&sSent, false);
                ptp_gptp_pdelay_tick();
            }

            sMonoNs += TICK_NS;
            if (tickFirst) {
                ptp_gptp_pdelay_tick();
                egress();
            } else {
                egress();
                ptp_gptp_pdelay_tick();
            }
            RawPtpMessage resp, fu;
            answer(&resp, &fu, PD.seq, PD.t1, 1000);
            rx(&resp);
            rx(&fu);
            CHECK(PD.lostTotal - lost == 4 && PD.lostResponses == 0 && PD.asCapable && PD.nrrValid,
                  "sent before the fifth loss, %s, the %s first: %u lost, asCapable %d",
                  milan ? "Milan requester" : "default requester", tickFirst ? "heartbeat" : "timestamp",
                  (unsigned)(PD.lostTotal - lost), PD.asCapable);
            schedule_end();
        }
    }
}

/**
 * The transmit queue is full from the first request on: there is no message whose expiry could end the count.
 */
static void test_refused_from_the_start(void) {
    for (int milan = 0; milan < 2; milan++) {
        sRefuse = 10 * INTERVAL_NS / TICK_NS + 1;
        schedule_start(milan, 0);
        uint32_t first = 0;
        for (uint32_t i = 1; i <= 10 * sTicksPerInterval; i++) {
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            if ((first == 0) && (PD.lostTotal > 0)) {
                first = i;
            }
        }
        CHECK(first == sTicksPerInterval && PD.lostTotal == 10,
              "refused from the start, %s: the first loss after %u heartbeats, %u in 10 intervals",
              milan ? "Milan requester" : "default requester", (unsigned)first, (unsigned)PD.lostTotal);
        schedule_end();
    }
}

/**
 * Time in which no request was due is not lost: the requests were stopped by a Signaling message, or the port was
 * reset and the failure of a request from before the reset is read only then.
 */
static void test_time_with_no_request_due(void) {
    for (int milan = 0; milan < 2; milan++) {
        for (int reset = 0; reset < 2; reset++) {
            capable_then_request(milan, 0);
            uint32_t lost = PD.lostTotal;
            if (reset) {
                ptp_gptp_pdelay_reset();
                lost = 0;
            }
            ptp_gptp_pdelay_req_lost(&sSent, false);
            if (!reset) {
                S.gptp.pdelayStopped = true;
                for (uint32_t i = 0; i < 20 * sTicksPerInterval; i++) {
                    sMonoNs += TICK_NS;
                    ptp_gptp_pdelay_tick();
                }
                S.gptp.pdelayStopped = false;
            }
            unsigned before = sSentN;
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            CHECK(sSentN == before + 1 && PD.lostTotal == lost, "%s, %s: the next request goes, %u lost",
                  reset ? "reset before a failure is read" : "stopped for 20 s after a failure",
                  milan ? "Milan requester" : "default requester", (unsigned)(PD.lostTotal - lost));
            schedule_end();
        }
    }
}

// the neighbour's message interval request, as wire bytes: the Pdelay_Req interval, the others kept
static void signal_pdelay(int8_t log) {
    static const uint8_t TLV[] = {0, 3, 0, 12, 0x00, 0x80, 0xC2, 0, 0, 2, 0, 0x80, 0x80, 0x03, 0, 0};
    RawPtpMessage m;
    memset(&m, 0, sizeof(m));
    m.size = PTP_HEADER_LENGTH + PTP_PORT_ID_LENGTH + sizeof(TLV);
    memset(m.data + PTP_HEADER_LENGTH, 0xff, PTP_PORT_ID_LENGTH); // to every port
    memcpy(m.data + PTP_HEADER_LENGTH + PTP_PORT_ID_LENGTH, TLV, sizeof(TLV));
    m.data[PTP_HEADER_LENGTH + PTP_PORT_ID_LENGTH + 10] = (uint8_t)log;

    PtpHeader h = {.messageLength = (uint16_t)m.size};
    ptp_gptp_signaling_rx(&m, &h);
    sTicksPerInterval = ticks_of(S.gptp.logPdelay);
}

// the failure of the last try is read, then the next heartbeat; n times
static void fail_and_tick(uint32_t n) {
    while (n-- > 0) {
        ptp_gptp_pdelay_req_lost(&sSent, false);
        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
    }
}

/**
 * A Signaling message sets another interval, or stops and resumes the requests, between a try that failed and the
 * next: the time before is not measured in the new interval, nor is the time in which no request was due. No loss,
 * and the next request, answered, finds the neighbour as it was. A message that changes nothing leaves the count.
 */
static void test_signaling_after_a_failure(void) {
    static const struct {
        const char *what;
        int8_t first, then;     // the interval asked for after the failures, and the one after the pause
        uint32_t failures;      // heartbeats of failed tries before
        uint32_t held, paused;  // heartbeats between the two, and time of as many in which the task does not run
        uint32_t lost;
    } cases[] = {
        {"8 s for 6 s, then 1 s again", 3, 0, 0, 192, 0, 0},
        {"0.72 s of failures, then 125 ms", -3, -3, 23, 0, 0, 0},
        {"stopped, resumed 5 s later before a heartbeat", PTP_GPTP_INTERVAL_STOP, 0, 0, 0, 5 * 32, 0},
        {"1 s of failures, 1 s asked for again before its last heartbeat", 0, 0, 31, 0, 0, 1},
    };

    for (int milan = 0; milan < 2; milan++) {
        for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
            capable_then_request(milan, 0);
            S.gptp.allowedLostResponses = 4 - milan;
            uint32_t before = PD.lostTotal;
            fail_and_tick(cases[c].failures);
            ptp_gptp_pdelay_req_lost(&sSent, false);

            signal_pdelay(cases[c].first);
            for (uint32_t i = 0; i < cases[c].held; i++) {
                sMonoNs += TICK_NS;
                ptp_gptp_pdelay_tick();
            }
            sMonoNs += cases[c].paused * TICK_NS;
            signal_pdelay(cases[c].then);

            unsigned sent = sSentN;
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            uint32_t lost = PD.lostTotal - before;
            egress();
            RawPtpMessage resp, fu;
            answer(&resp, &fu, PD.seq, PD.t1, 1000);
            rx(&resp);
            rx(&fu);
            CHECK(sSentN == sent + 1 && lost == cases[c].lost && PD.lostResponses == 0 && PD.asCapable && PD.nrrValid,
                  "%s, %s: %u lost, %u wanted, asCapable %d once answered", cases[c].what,
                  milan ? "Milan requester" : "default requester", (unsigned)lost, (unsigned)cases[c].lost,
                  PD.asCapable);

            S.gptp.logPdelay = 0;
            schedule_end();
        }
    }
}

/**
 * Two neighbours answer a request that went at last, after a whole interval of failed tries. Milan's requester takes
 * back the loss counted for that request's own window only: the interval without a request stays lost.
 */
static void test_two_answers_after_a_failure(void) {
    capable_then_request(true, 0);
    for (uint32_t i = 1; i <= sTicksPerInterval; i++) {
        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_req_lost(&sSent, false);
        ptp_gptp_pdelay_tick();
    }
    egress();

    RawPtpMessage resp, fu;
    answer(&resp, &fu, PD.seq, PD.t1, 1000);
    rx(&resp);
    rx(&resp);
    CHECK(PD.multipleResponders && PD.lostResponses == 1,
          "two answers after an interval of failures: %u lost in a row, 1 wanted", (unsigned)PD.lostResponses);

    schedule_end();
}

/**
 * A request fails once and goes again. Once its second try has left, or may have (its timestamp lost, or its message
 * expired unreported), it is a request like any other: one loss when no answer comes, not another for each interval
 * since the first try.
 */
static void test_sent_after_a_failure(void) {
    for (int milan = 0; milan < 2; milan++) {
        for (int how = 0; how < 3; how++) {
            static const char *const HOW[] = {"left", "its timestamp lost", "expired unreported"};
            const char *profile = milan ? "Milan requester" : "default requester";

            capable_then_request(milan, 0);
            uint32_t lost = PD.lostTotal;
            ptp_gptp_pdelay_req_lost(&sSent, false);
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
            unsigned again = sSentN;
            if (how == 0) {
                egress();
            } else if (how == 1) {
                ptp_gptp_pdelay_req_lost(&sSent, true);
            }

            // no answer: until the next request goes
            for (uint32_t i = 0; (i < 4 * sTicksPerInterval) && (sSentN == again); i++) {
                sMonoNs += TICK_NS;
                ptp_gptp_pdelay_tick();
            }
            CHECK(sSentN == again + 1 && PD.lostTotal - lost == 1,
                  "sent after a failure, %s, %s: %u lost for it", HOW[how], profile, (unsigned)(PD.lostTotal - lost));

            schedule_end();
        }
    }
}

/**
 * The first request of a run does not go: there is no request before it to wait for, so it goes again on the next
 * tick.
 */
static void test_first_request_not_sent(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        schedule_start(milan, 0);
        uint16_t seq = PD.seq;
        ptp_gptp_pdelay_req_lost(&sSent, false);

        unsigned before = sSentN;
        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
        PtpHeader h;
        ptp_extract_header(&h, sSent.data);
        CHECK(sSentN == before + 1 && h.sequenceID == seq && !PD.held,
              "first not sent, %s: sent again on the next tick as #%u", profile, h.sequenceID);

        schedule_end();
    }
}

/**
 * While a request the queue refused waits for the next tick, the port holds the sequenceId of the one before, whose
 * window is closed: late copies of its answer count for nothing.
 */
static void test_stale_answer_in_the_gap(void) {
    for (int milan = 0; milan < 2; milan++) {
        const char *profile = milan ? "Milan requester" : "default requester";

        start();
        S.gptp.pdelay2011 = milan;
        sMonoDriven = true;
        sMonoNs = 10 * INTERVAL_NS;
        sTicksPerInterval = INTERVAL_NS / TICK_NS;
        for (int i = 0; i < 3; i++) {
            if (i > 0) {
                for (uint32_t k = 1; k < sTicksPerInterval; k++) {
                    sMonoNs += TICK_NS;
                    ptp_gptp_pdelay_tick();
                }
                sMonoNs += TICK_NS;
            }
            exchange(1000, 1000, 0, 0);
        }
        bool capable = PD.asCapable;

        RawPtpMessage resp, fu;
        answer(&resp, &fu, PD.seq, PD.t1, 1010000000);
        sRefuse = 1;
        unsigned before = sSentN;
        for (uint32_t k = 0; k < sTicksPerInterval; k++) {
            sMonoNs += TICK_NS;
            ptp_gptp_pdelay_tick();
        }
        sMonoNs += 10000000;
        rx(&resp);
        sMonoNs += 1000000;
        rx(&resp);
        CHECK(sSentN == before && capable && PD.asCapable && !PD.inFlight && PD.multipleTotal == 0,
              "stale answer, %s: two late answers to the request before, while the refused one waits: no multiple "
              "responders (%u), asCapable kept", profile, (unsigned)PD.multipleTotal);

        sMonoNs += TICK_NS;
        ptp_gptp_pdelay_tick();
        CHECK(sSentN == before + 1 && PD.inFlight, "stale answer, %s: the refused request goes on the next tick",
              profile);

        schedule_end();
    }
}

int main(void) {
    test_raw_exchanges();
    test_median_of_signed_samples();
    test_judge();
    test_response_deadline();
    test_reset_stale_answer();
    test_reset_gap();
    test_run_start();
    test_response_limit_of_the_request();
    test_takeover_feed();
    test_send_schedule();
    test_held_request();
    test_interval_from_the_send();
    test_refused_request();
    test_reset_keeps_the_interval();
    test_shortest_interval();
    test_lost_timestamp();
    test_left_after_the_loss_report();
    test_request_still_queued();
    test_failed_send();
    test_stale_answer_in_the_gap();
    test_sent_as_it_expires();
    test_not_sent_then_longer_interval();
    test_not_sent_for_good();
    test_failures_counted_by_time();
    test_sent_before_the_fifth_loss();
    test_refused_from_the_start();
    test_time_with_no_request_due();
    test_signaling_after_a_failure();
    test_sent_after_a_failure();
    test_two_answers_after_a_failure();
    test_first_request_not_sent();

    printf("test_pdelay_negative: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
