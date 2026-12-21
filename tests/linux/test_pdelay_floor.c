// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_pdelay_floor.c - the lowest link delay that keeps asCapable
// (neighborPropDelayFloor, gptp_settings.h; -150 ns by default) through the
// peer delay initiator's whole path: the neighbour's answers as wire bytes, the
// delay of each exchange and its median filter, the judgement, the slave's
// meanPathDelay and the status block.
//
// Milan v1.2 4.2.6.2.7: a measured delay from -80 ns to 0 does not clear
// asCapable. Below the floor the median clears it. The exchange is still
// answered and measured, and the delay used and published stays signed.

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "flexptp/event.h"
#include "flexptp/gptp.h"
#include "flexptp/gptp_settings.h"
#include "flexptp/gptp_status.h"
#include "flexptp/msg_utils.h"
#include "flexptp/ptp_core.h"
#include "flexptp/settings_interface.h"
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

_Static_assert((__typeof__(S.gptp.neighborPropDelayFloor_ns))-1 < 0, "the floor is signed: no unsigned compare");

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

int64_t ptp_gptp_log_to_ns(int8_t logInterval) {
    (void)logInterval;
    return 1000000000;
}

// the monotonic clock: a whole interval and more passes between two readings, so no request is held
int64_t ptp_monotonic_ns(void) {
    static int64_t ns;
    ns += 2000000000;
    return ns;
}

bool ptp_pdelay_timer_set(int64_t at_ns) {
    (void)at_ns;
    return true;
}

static unsigned sReselects; // asCapable changes reach the BMCA through this

void ptp_gptp_bmca_reselect(void) {
    sReselects++;
}

void ptp_gptp_takeover_response_ingress(const TimestampI *pT4) {
    (void)pT4;
}

void ptp_gptp_takeover_rate_point(const TimestampI *pT3, double cf3Ns, const TimestampI *pT4) {
    (void)pT3;
    (void)cf3Ns;
    (void)pT4;
}

void ptp_gptp_rate_history_cut(void) {
}

void ptp_gptp_sync_history_clear(void) {
}

void ptp_invoke_user_event_cb(PtpUserEventCode uev) {
    (void)uev;
}

// a setting is applied in the core's context, where ptp_gptp_apply() judges asCapable again
bool ptp_event_enqueue(const PtpCoreEvent *pEvent) {
    if (pEvent->code == PTP_CEV_GPTP_APPLY) {
        ptp_gptp_pdelay_judge();
    }
    return true;
}

static unsigned sFloorLogs; // log lines about the floor

int flexptpd_printf(const char *fmt, ...) {
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    if (strstr(line, "the floor of") != NULL) {
        sFloorLogs++;
    }

    return n;
}

// ---- the neighbour ----

static const uint64_t OWN_ID = 0x0200000000000001ull; // as the core keeps it: the wire's 8 bytes
static const uint64_t PEER_ID = 0x02000000000000feull;

static void put_be(uint8_t *p, uint64_t v, int n) {
    for (int i = n - 1; i >= 0; i--) {
        p[i] = (uint8_t)v;
        v >>= 8;
    }
}

/**
 * A Pdelay_Resp (t2, two-step) or a Pdelay_Resp_Follow_Up (t3) of the neighbour to request `seq`, received at `rx`.
 */
static void peer_msg(RawPtpMessage *m, uint8_t type, uint16_t seq, int64_t t, int64_t rx) {
    memset(m, 0, sizeof(*m));
    uint8_t *p = m->data;

    p[0] = 0x10 | type; // majorSdoId 1 (gPTP)
    p[1] = 0x02;        // versionPTP 2
    put_be(p + 2, PTP_PCKT_SIZE_PDELAY_RESP, 2);
    p[6] = (type == PTP_MT_PDelay_Resp) ? 0x02 : 0x00; // twoStepFlag
    memcpy(p + 20, &PEER_ID, 8);
    put_be(p + 28, 1, 2);
    put_be(p + 30, seq, 2);
    p[32] = 5;
    p[33] = 0x7f;

    // requestReceiptTimestamp or responseOriginTimestamp
    TimestampI ts;
    nsToTsI(&ts, t);
    put_be(p + 34, (uint64_t)ts.sec, 6);
    put_be(p + 40, (uint32_t)ts.nanosec, 4);

    // requestingPortIdentity: ours
    memcpy(p + 44, &OWN_ID, 8);
    put_be(p + 52, PTP_PORT_ID, 2);

    m->size = PTP_PCKT_SIZE_PDELAY_RESP;
    nsToTsI(&m->ts, rx);
}

static void rx(const RawPtpMessage *m) {
    PtpHeader h;
    ptp_extract_header(&h, m->data);
    ptp_gptp_pdelay_rx(m, &h);
}

#define SEC (1000000000ll)
#define MS (1000000ll)
#define US (1000ll)

static const int64_t PEER_AHEAD_NS = 4000 * SEC; // the neighbour's clock against ours when the run starts

static int64_t sStart; // our time when the run started (ns)
static int64_t sNow;   // our time of the next request: one a second (ns)

// this board's latencies from the MAC's timestamps to the cable, as built
static int32_t sTrueIngress, sTrueEgress;

/**
 * The link as the exchanges see it.
 */
typedef struct {
    int64_t wire;       ///< the cable's delay, each way (ns)
    int64_t turnaround; ///< the neighbour's t3 - t2, in its own clock (ns)
    int64_t t2Err;      ///< the neighbour's t2 is off by this (ns)
    int64_t t3Err;      ///< and its t3 by this (ns)
    double ppm;         ///< the neighbour's clock runs this much faster than ours (ppm)
} Link;

/**
 * A link whose mean delay reads `d` ns: a cable of that delay, or for a negative one no cable and the neighbour's t2
 * early and t3 late by -d each, as a conformance tester skews them.
 */
static Link reading(int64_t d) {
    Link l = {0, 1000, 0, 0, 0.0};

    if (d >= 0) {
        l.wire = d;
    } else {
        l.t2Err = d;
        l.t3Err = -d;
    }

    return l;
}

static int64_t peer_clock(int64_t ours, double ppm) {
    return PEER_AHEAD_NS + ours + llround((double)(ours - sStart) * ppm * 1e-6);
}

/**
 * One exchange from its four timestamps (ns) at the medium: the request, its egress timestamp t1 and the response
 * received at t4, both moved by this board's latencies and back to the reference plane by the ones set (as the task
 * does, task_ptp.c), and the neighbour's t2 and t3.
 *
 * @return the exchange completed
 */
static bool exchange_ts(int64_t t1, int64_t t2, int64_t t3, int64_t t4) {
    unsigned before = sSentN;
    ptp_gptp_pdelay_tick();
    sNow += SEC;

    if (sSentN != before + 1 || sSent.pTxCb == NULL) {
        return false;
    }

    PtpHeader req;
    ptp_extract_header(&req, sSent.data);

    RawPtpMessage tx = sSent;
    nsToTsI(&tx.ts, t1 - sTrueEgress + S.hwoptions.egressLatency_ns);
    tx.pTxCb(&tx);

    RawPtpMessage m;
    peer_msg(&m, PTP_MT_PDelay_Resp, req.sequenceID, t2, t4 + sTrueIngress - S.hwoptions.ingressLatency_ns);
    rx(&m);
    peer_msg(&m, PTP_MT_PDelay_Resp_Follow_Up, req.sequenceID, t3, 0);
    rx(&m);

    return !PD.inFlight;
}

static bool exchange(const Link *l) {
    int64_t t1 = sNow;
    int64_t at = t1 + l->wire; // the request at the neighbour
    int64_t back = at + llround((double)l->turnaround / (1.0 + l->ppm * 1e-6)); // its response leaves

    return exchange_ts(t1,
                       peer_clock(at, l->ppm) + l->t2Err,
                       peer_clock(at, l->ppm) + l->turnaround + l->t3Err,
                       back + l->wire);
}

// an exchange of round trip `rtt` and turnaround `turnaround`, the clocks at the same rate
static bool exchange_raw(int64_t rtt, int64_t turnaround) {
    int64_t t1 = sNow;
    return exchange_ts(t1, peer_clock(t1, 0.0), peer_clock(t1, 0.0) + turnaround, t1 + rtt);
}

// n exchanges at one reading
static bool run(int64_t d, int n) {
    Link l = reading(d);
    bool done = true;

    for (int k = 0; k < n; k++) {
        done = exchange(&l) && done;
    }

    return done;
}

/**
 * Exchanges on `l` until asCapable is `want`, at most `max`.
 *
 * @return how many it took, max + 1 if it never came
 */
static int until(const Link *l, bool want, int max) {
    for (int k = 1; k <= max; k++) {
        exchange(l);
        if (PD.asCapable == want) {
            return k;
        }
    }

    return max + 1;
}

/**
 * The port as the Milan profile configures it (pdelay2011, allowedLostResponses 3, one request a second) and the
 * defaults otherwise, the floor among them.
 */
static void start(void) {
    memset(&S, 0, sizeof(S));
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.enabled = true;
    S.gptp.linkUp = true;
    S.gptp.computeNrr = true;
    S.gptp.computeDelay = true;
    S.gptp.neighborPropDelayThresh_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_THRESH_NS;
    S.gptp.neighborPropDelayFloor_ns = PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS;
    S.gptp.allowedLostResponses = 3;
    S.gptp.pdelay2011 = true;
    S.gptp.logPdelay = 0;
    S.logging.info = true;
    ptp_gptp_pdelay_reset();

    sStart = sNow = 1000 * SEC + 999999950; // just before a second boundary: the differences borrow across it
    sTrueIngress = sTrueEgress = 0;
    sReselects = 0;
    sFloorLogs = 0;
}

/**
 * The delay where each stage leaves it: the filter, asCapable, the exchange answered, the slave's meanPathDelay and
 * a Sync's time error from it, the status block.
 */
static void check_path(const char *what, int64_t want, bool asCapable) {
    CHECK(PD.delayValid && PD.meanLinkDelay == want, "%s: meanLinkDelay %" PRId64 " ns (want %" PRId64 ")", what,
          PD.meanLinkDelay, want);
    CHECK(PD.asCapable == asCapable, "%s: asCapable %s", what, asCapable ? "kept" : "cleared");
    CHECK(PD.lostResponses == 0 && PD.isMeasuringDelay, "%s: the exchanges count as answered", what);

    TimestampI d;
    TimestampI sync;
    nsToTsI(&sync, 500);
    subTime(&d, &sync, &S.network.meanPathDelay);
    normTime(&d);
    CHECK(nsI(&S.network.meanPathDelay) == want && nsI(&d) == 500 - want,
          "%s: the slave's meanPathDelay %" PRId64 " ns, a Sync 500 ns late gives %" PRId64 " ns", what,
          nsI(&S.network.meanPathDelay), nsI(&d));

    PtpGptpStatus st;
    ptp_gptp_publish_status();
    ptp_gptp_get_status(&st);
    CHECK(st.meanLinkDelay_ns == want && st.asCapable == asCapable && st.isMeasuringDelay,
          "%s: status block meanLinkDelay_ns %" PRId64 ", asCapable %u", what, st.meanLinkDelay_ns,
          (unsigned)st.asCapable);
}

// ---- the cases ----

// the boundary: -150 ns keeps asCapable, -151 ns clears it, after the rounding of each exchange to whole ns
static void test_boundary(void) {
    static const struct {
        int64_t d;
        bool asCapable;
    } at[] = {{-149, true}, {-150, true}, {-151, false}};

    CHECK(PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS == -150, "floor: -150 ns by default");

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        char what[40];
        snprintf(what, sizeof(what), "boundary %" PRId64 " ns", at[i].d);

        start();
        CHECK(run(at[i].d, PTP_GPTP_DELAY_FILTER_LEN), "%s: %d exchanges completed", what, PTP_GPTP_DELAY_FILTER_LEN);
        check_path(what, at[i].d, at[i].asCapable);
    }

    // (1000 - 1301) / 2 = -150.5, rounded half away from zero
    start();
    for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
        exchange_raw(1000, 1301);
    }
    check_path("boundary -150.5 ns", -151, false);
}

// the judgement alone, at any magnitude below the floor: a signed compare
static void test_judge(void) {
    static const int64_t clear[] = {-151, -801, -5 * MS, INT64_MIN / 2, INT64_MIN};

    for (size_t i = 0; i < sizeof(clear) / sizeof(clear[0]); i++) {
        start();
        run(0, 2);
        bool before = PD.asCapable;
        PD.meanLinkDelay = clear[i];
        ptp_gptp_pdelay_judge();
        CHECK(before && !PD.asCapable, "judge: meanLinkDelay %" PRId64 " ns clears asCapable", clear[i]);
    }
}

// within the floor (Milan v1.2 4.2.6.2.7 down to -80 ns): used signed by the slave, published signed
static void test_within(void) {
    static const int64_t at[] = {-80, -1, 0};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        char what[40];
        snprintf(what, sizeof(what), "within %" PRId64 " ns", at[i]);

        start();
        run(at[i], PTP_GPTP_DELAY_FILTER_LEN);
        check_path(what, at[i], true);
    }
}

// below the floor: asCapable cleared, the delay still measured, used and published signed
static void test_below(void) {
    static const int64_t at[] = {-263, -300, -5 * MS};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        char what[40];
        snprintf(what, sizeof(what), "below %" PRId64 " ns", at[i]);

        start();
        run(at[i], PTP_GPTP_DELAY_FILTER_LEN);
        check_path(what, at[i], false);

        unsigned before = sSentN;
        ptp_gptp_pdelay_tick();
        CHECK(sSentN == before + 1 && PD.lostResponses == 0, "%s: the requests go on", what);
    }
}

// the median is the debounce: from a full history the fourth exchange on the other side of the floor decides
static void test_fall_and_recovery(void) {
    Link bad = reading(-300);
    Link good = reading(0);

    start();
    run(0, PTP_GPTP_DELAY_FILTER_LEN);
    unsigned reselects = sReselects;
    CHECK(PD.asCapable && until(&bad, false, 10) == 4, "fall: from 7 exchanges at 0 ns, -300 ns clears asCapable at the 4th");
    CHECK(sReselects == reselects + 1, "fall: one BMCA reselection (%u)", sReselects - reselects);

    start();
    run(-300, PTP_GPTP_DELAY_FILTER_LEN);
    CHECK(!PD.asCapable && until(&good, true, 10) == 4, "recovery: from 7 exchanges at -300 ns, 0 ns restores asCapable at the 4th");
}

// one exchange far off either way, as across a clock step, is absorbed by the median
static void test_outlier(void) {
    static const int64_t off[] = {-5 * MS, 5 * MS};

    for (size_t i = 0; i < sizeof(off) / sizeof(off[0]); i++) {
        start();
        run(0, PTP_GPTP_DELAY_FILTER_LEN);

        // t2 alone off by twice the outlier: the rate ratio does not see it
        Link outlier = reading(0);
        outlier.t2Err = 2 * off[i];

        bool cleared = !PD.asCapable;
        exchange(&outlier);
        cleared = cleared || !PD.asCapable;

        for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
            run(0, 1);
            cleared = cleared || !PD.asCapable;
        }

        CHECK(!cleared && PD.belowFloorTotal == 0, "outlier: one exchange at %" PRId64 " ns among 0 ns keeps asCapable throughout",
              off[i]);
    }
}

// above the threshold straight into below the floor: the median jumps across the window and asCapable stays cleared
static void test_above_into_below(void) {
    Link good = reading(0);

    start();
    run(1000, PTP_GPTP_DELAY_FILTER_LEN);

    bool ever = PD.asCapable;
    int64_t at4 = 0;

    for (int k = 1; k <= 10; k++) {
        run(-300, 1);
        ever = ever || PD.asCapable;
        if (k == 4) {
            at4 = PD.meanLinkDelay;
        }
    }

    CHECK(!ever && at4 == -300, "+1000 ns into -300 ns: asCapable never set, the median -300 ns from the 4th (%" PRId64 ")",
          at4);
    CHECK(until(&good, true, 10) == 4, "+1000 ns into -300 ns: then 0 ns restores asCapable at the 4th");
}

// from a cleared history: never at -300 ns; a first exchange off by 5 us, as before a rate ratio, costs nothing below
// and one exchange above
static void test_start_up(void) {
    Link good = reading(0);

    start();
    bool ever = false;
    for (int k = 0; k < 10; k++) {
        run(-300, 1);
        ever = ever || PD.asCapable;
    }
    CHECK(!ever, "start-up: -300 ns from the first exchange never sets asCapable");

    static const struct {
        int64_t first;
        int at;
    } off[] = {{-5 * US, 2}, {5 * US, 3}};

    for (size_t i = 0; i < sizeof(off) / sizeof(off[0]); i++) {
        start();
        Link first = reading(0);
        first.t2Err = 2 * off[i].first;
        exchange(&first);
        CHECK(!PD.asCapable && PD.meanLinkDelay == off[i].first, "start-up: first exchange %" PRId64 " ns, no asCapable yet",
              off[i].first);
        int n = 1 + until(&good, true, 10);
        CHECK(n == off[i].at, "start-up: first exchange %" PRId64 " ns, then 0 ns: asCapable at the exchange %d (want %d)",
              off[i].first, n, off[i].at);
    }
}

/**
 * The Milan response limit (half the 1 s interval): a response 400 ms after its request completes and is judged by the
 * floor; one 502 ms after is lost, its delay not in the filter, and the fifth lost in a row clears the history.
 */
static void test_response_limit(void) {
    static const int64_t at[] = {0, -300};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        start();
        Link l = reading(at[i]);
        l.turnaround = 400 * MS;
        bool done = true;
        for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
            done = exchange(&l) && done;
        }
        CHECK(done && PD.meanLinkDelay == at[i] && PD.asCapable == (at[i] >= -150) && PD.lostResponses == 0,
              "limit: responses 400 ms after their requests at %" PRId64 " ns complete, asCapable %s", at[i],
              PD.asCapable ? "kept" : "cleared");
    }

    // continuing at -300 ns
    unsigned below = PD.belowFloorTotal;
    Link late = reading(-300);
    late.turnaround = 502 * MS;
    bool open = true;
    for (int k = 0; k < 5; k++) {
        open = !exchange(&late) && open;
    }
    CHECK(open && PD.delayN == PTP_GPTP_DELAY_FILTER_LEN && PD.belowFloorTotal == below && PD.lostResponses == 4,
          "limit: responses 502 ms after are lost, none in the filter (%u lost)", (unsigned)PD.lostResponses);

    ptp_gptp_pdelay_tick();
    CHECK(PD.delayN == 0 && !PD.delayValid && !PD.isMeasuringDelay, "limit: the fifth lost in a row clears the history");
}

// a neighbour 27.5 ppm fast at 400 ms turnarounds: once the rate ratio is measured each exchange is within 2 ns
static void test_rate_ratio(void) {
    static const int64_t at[] = {0, -80, -300};

    for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
        start();
        Link l = reading(at[i]);
        l.turnaround = 400 * MS;
        l.ppm = 27.5;

        exchange(&l);
        int64_t first = PD.meanLinkDelay;

        for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
            exchange(&l);
        }

        int64_t worst = 0;
        for (int k = 0; k < PTP_GPTP_DELAY_FILTER_LEN; k++) {
            int64_t e = llabs(PD.delaySamples[k] - at[i]);
            worst = (e > worst) ? e : worst;
        }

        CHECK(PD.nrrValid && fabs(PD.nrr - (1.0 + 27.5e-6)) < 1e-9 && worst <= 2 && PD.asCapable == (at[i] >= -150),
              "rate: %" PRId64 " ns, first exchange %" PRId64 " ns, then within %" PRId64 " ns, asCapable %s", at[i],
              first, worst, PD.asCapable ? "kept" : "cleared");
    }
}

// the setting: it moves the boundary and judges again at once; the counter, the log
static void test_setting(void) {
    start();
    run(-100, PTP_GPTP_DELAY_FILTER_LEN);
    CHECK(PD.asCapable && sFloorLogs == 0 && ptp_gptp_pdelay_below_floor_total() == 0, "setting: -100 ns keeps asCapable");

    unsigned sent = sSentN;
    ptp_gptp_set_neighbor_prop_delay_floor(-80);
    CHECK(ptp_gptp_get_neighbor_prop_delay_floor() == -80 && !PD.asCapable && sSentN == sent && sFloorLogs == 1,
          "setting: floor -80 ns clears asCapable at once, one log line (%u)", sFloorLogs);
    CHECK(PD.belowFloorTotal == 0, "setting: no exchange counted below the floor for the change");

    run(-100, 1);
    CHECK(PD.belowFloorTotal == 1 && sFloorLogs == 1, "setting: an exchange below it counts, no new log line");

    ptp_gptp_set_neighbor_prop_delay_floor(PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS);
    CHECK(PD.asCapable && sFloorLogs == 2, "setting: floor -150 ns again restores asCapable at once, one log line");

    // the counter: only exchanges whose median is below
    start();
    run(0, PTP_GPTP_DELAY_FILTER_LEN);
    run(-300, 5);
    CHECK(PD.belowFloorTotal == 2 && ptp_gptp_pdelay_below_floor_total() == 2 && sFloorLogs == 1,
          "setting: 5 exchanges at -300 ns after 0 ns, 2 with the median below, one log line (%u, %u)",
          (unsigned)PD.belowFloorTotal, sFloorLogs);
}

/**
 * The latencies to the reference plane, per link speed (IEEE 802.1AS-2011 8.4.3): a pair that over-states this board's
 * sum by 300 ns reads -150 ns, by 302 ns -151 ns, at either speed; a speed change takes that speed's pair.
 */
static void test_speeds(void) {
    static const struct {
        uint32_t mbps;
        int32_t latency; // this board's, each way
    } speed[] = {{100, 426}, {1000, 209}};

    for (size_t i = 0; i < sizeof(speed) / sizeof(speed[0]); i++) {
        const uint32_t other = speed[1 - i].mbps;

        for (int32_t over = 300; over <= 302; over += 2) {
            start();
            ptp_set_latency(0, 0);
            ptp_set_speed_latency(other, 0, 0);
            ptp_set_speed_latency(speed[i].mbps, speed[i].latency + over / 2, speed[i].latency + over / 2);

            // the link comes up at this speed, as the core takes it (ptp_core.c, PTP_CEV_LINK_STATE)
            S.hwoptions.linkSpeed_mbps = speed[i].mbps;
            ptp_apply_latency();
            sTrueIngress = sTrueEgress = speed[i].latency;

            run(0, PTP_GPTP_DELAY_FILTER_LEN);
            int64_t want = -(int64_t)over / 2;
            CHECK(PD.meanLinkDelay == want && PD.asCapable == (over == 300),
                  "speeds: %u Mb/s, the pair %d ns over the sum: %" PRId64 " ns, asCapable %s", (unsigned)speed[i].mbps,
                  over, PD.meanLinkDelay, PD.asCapable ? "kept" : "cleared");
        }
    }

    // up at 100 Mb/s with its exact pair, then at 1000 Mb/s with the 100 Mb/s board's latencies still set
    start();
    ptp_set_latency(209, 209);
    ptp_set_speed_latency(100, 426, 426);
    S.hwoptions.linkSpeed_mbps = 100;
    ptp_apply_latency();
    sTrueIngress = sTrueEgress = 426;
    run(0, PTP_GPTP_DELAY_FILTER_LEN);
    CHECK(PD.meanLinkDelay == 0 && PD.asCapable, "speeds: 100 Mb/s, its own pair: 0 ns");

    S.hwoptions.linkSpeed_mbps = 1000;
    ptp_apply_latency();
    sTrueIngress = sTrueEgress = 209;
    ptp_gptp_pdelay_reset();
    run(0, PTP_GPTP_DELAY_FILTER_LEN);
    CHECK(S.hwoptions.ingressLatency_ns == 209 && PD.meanLinkDelay == 0 && PD.asCapable,
          "speeds: 1000 Mb/s after 100 Mb/s takes the pair of any speed: 0 ns");
}

int main(void) {
    test_boundary();
    test_judge();
    test_within();
    test_below();
    test_fall_and_recovery();
    test_outlier();
    test_above_into_below();
    test_start_up();
    test_response_limit();
    test_rate_ratio();
    test_setting();
    test_speeds();

    printf("test_pdelay_floor: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
