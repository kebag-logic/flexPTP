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
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "flexptp/event.h"
#include "flexptp/gptp.h"
#include "flexptp/gptp_status.h"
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

bool ptp_transmit_enqueue(const RawPtpMessage *pMsg) {
    sSent = *pMsg;
    sSentN++;
    return true;
}

void ptp_gptp_fill_header(PtpHeader *pHeader, PtpMessageType type, uint16_t length, uint8_t domain, uint16_t seq, int8_t logInterval) {
    memset(pHeader, 0, sizeof(*pHeader));
    pHeader->messageType = type;
    pHeader->transportSpecific = 1;
    pHeader->versionPTP = 2;
    pHeader->messageLength = length;
    pHeader->domainNumber = domain;
    pHeader->sequenceID = seq;
    pHeader->logMessagePeriod = logInterval;
    pHeader->clockIdentity = S.hwoptions.clockIdentity;
    pHeader->sourcePortID = PTP_PORT_ID;
}

// a request on every tick
uint32_t ptp_gptp_log_to_ticks(int8_t logInterval) {
    (void)logInterval;
    return 1;
}

void ptp_gptp_bmca_reselect(void) {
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

void ptp_invoke_user_event_cb(PtpUserEventCode uev) {
    (void)uev;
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

    // no answers: the neighbour is lost
    unsigned restarts = sRestarts;
    for (int k = 0; k < PTP_GPTP_ALLOWED_LOST_RESPONSES + 3; k++) {
        ptp_gptp_pdelay_tick();
    }
    CHECK(!PD.isMeasuringDelay && sRestarts > restarts, "takeover: the neighbour lost, the history starts over");
    CHECK(sFullClears == 0, "takeover: the Syncs followed are kept through all of it (%u full clears)", sFullClears);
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

    printf("test_pdelay_negative: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
