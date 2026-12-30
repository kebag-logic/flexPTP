// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_pdelay_step.c - our clock is stepped during a peer delay exchange, at each moment of it, forward and back.
//
// As the responder: t2 (the Pdelay_Req came) and t3 (our Pdelay_Resp left) are both on our clock, and the neighbour
// takes t3 - t2 as the time we held its request (IEEE 802.1AS-2020 11.2.20, MDPdelayResp). An answer with a step
// between the two gets no Pdelay_Resp_Follow_Up.
//
// As the requester: t1 and t4 are both on our clock. An exchange with a step between the two gives no link delay. It
// is answered or lost as any other is: by the Pdelay_Resp and its Follow_Up (11.2.19).
//
// The hardware stamps a message, then the kernel does, then the driver reads it: a step may fall in between as well.

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>

#include "gptp_msg.c"
#include "common.c"
#include "gptp_pdelay.c"

#include "port/example_netstack_drivers/nsd_linux.h"

static int failures;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        char what_[240];                                     \
        snprintf(what_, sizeof(what_), __VA_ARGS__);         \
        printf("[%s] %s\n", (cond) ? "PASS" : "FAIL", what_); \
        failures += !(cond);                                 \
    } while (0)

// ---- what the peer delay code calls outside the units under test ----

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};

static RawPtpMessage sSent; // the last message handed to the transmit queue
static unsigned sSentN;

static int64_t sStepAtEnqueue; // the clock steps as a message is queued

static void step(int64_t step_ns);

bool ptp_transmit_enqueue(const RawPtpMessage *pMsg) {
    sSent = *pMsg;
    sSentN++;
    if (sStepAtEnqueue != 0) {
        step(sStepAtEnqueue);
        sStepAtEnqueue = 0;
    }
    return true;
}

static int64_t sTrueNs; // true time, which is CLOCK_MONOTONIC and the neighbour's clock too

int64_t ptp_monotonic_ns(void) {
    return sTrueNs;
}

bool ptp_pdelay_timer_set(int64_t at_ns) {
    (void)at_ns;
    return true;
}

void ptp_gptp_bmca_reselect(void) {
}

void ptp_gptp_publish_status(void) {
}

void ptp_invoke_user_event_cb(PtpUserEventCode uev) {
    (void)uev;
}

int flexptpd_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}

// ---- our clock, and the driver ----

static int64_t sPhcOffsetNs = 1700000000000000000; // the clock less true time
static int64_t sLastStepNs = INT64_MIN;            // as the driver keeps it

static void step_begins(int64_t step_ns) {
    ptp_clock_step_count();
    sPhcOffsetNs += step_ns;
}

static void step_done(void) {
    sLastStepNs = sTrueNs;
    ptp_clock_step_count();
}

static void step(int64_t step_ns) {
    step_begins(step_ns);
    step_done();
}

static TimestampI ts_of(int64_t ns) {
    TimestampI t;
    nsToTsI(&t, ns);
    return t;
}

static TimestampI phc(void) {
    return ts_of(sTrueNs + sPhcOffsetNs);
}

static int64_t body_time_ns(const RawPtpMessage *pMsg) {
    TimestampI t;
    ptp_extract_timestamps(&t, (void *)pMsg->data, 1);
    return nsI(&t);
}

/// The moments of an exchange, in order: a step comes just before the thing named.
typedef enum {
    NO_STEP,
    LONG_BEFORE,    ///< 150 ms before the exchange
    LAUNCH_1,       ///< the first message's launch (the requester's t1)
    KERNEL_STAMP,   ///< the hardware has stamped the received message
    DRIVER_READ,    ///< the kernel has stamped it
    ACROSS_READ,    ///< begun before the driver's read, done after it
    TASK,           ///< the driver has read it
    LAUNCH_2,       ///< the answer is made
    FOLLOW_UP,      ///< the answer has left
    AFTER,          ///< all is done
    MOMENTS
} When;

static const char *const WHEN[MOMENTS] = {
    [NO_STEP] = "no step",
    [LONG_BEFORE] = "long before",
    [LAUNCH_1] = "before the request's launch",
    [KERNEL_STAMP] = "after the hardware's timestamp",
    [DRIVER_READ] = "after the kernel's timestamp",
    [ACROSS_READ] = "while the driver reads the message",
    [TASK] = "while the message waits for the PTP task",
    [LAUNCH_2] = "before the answer's launch",
    [FOLLOW_UP] = "before the Follow_Up",
    [AFTER] = "after the exchange",
};

static When sWhen;
static int64_t sStepNs;

/// Time goes on by `ns`, and the step comes if this is its moment.
static void at(When moment, int64_t ns) {
    sTrueNs += ns;
    if (sWhen == moment) {
        step(sStepNs);
    }
}

/// A message arrives now: stamped by the hardware, by the kernel 50 us later, read by the driver 50 us after that.
static void receive(RawPtpMessage *pMsg) {
    pMsg->ts = phc();
    at(KERNEL_STAMP, 20000);
    sTrueNs += 30000;
    at(DRIVER_READ, 50000);
    if (sWhen == ACROSS_READ) {
        step_begins(sStepNs);
    }
    pMsg->clockSteps = ptp_clock_steps();
    if (sTrueNs < sLastStepNs + LINUX_STAMP_TO_DRIVER_NS) {
        pMsg->clockSteps = ptp_clock_steps_unknown(pMsg->clockSteps);
    }
    if (sWhen == ACROSS_READ) {
        step_done();
    }
}

static const uint64_t OWN_ID = 0x0200000000000001ull, PEER_ID = 0x02000000000000feull;

static void start(When when, int64_t step_ns) {
    memset(&S, 0, sizeof(S));
    S.hwoptions.clockIdentity = OWN_ID;
    S.profile.transportSpecific = PTP_TSPEC_GPTP_8021AS;
    S.profile.delayMechanism = PTP_DM_P2P;
    S.profile.transportType = PTP_TP_802_3;
    S.gptp.enabled = true;
    S.gptp.linkUp = true;
    S.gptp.minorVersion = 1;
    S.gptp.computeDelay = true; // and not the rate ratio: a small step inside its window is another matter
    S.gptp.allowedLostResponses = 9;
    S.gptp.neighborPropDelayThresh_ns = 800;
    S.gptp.neighborPropDelayFloor_ns = -150;
    ptp_gptp_pdelay_reset();

    sSentN = 0;
    sWhen = when;
    sStepNs = step_ns;
    sTrueNs += 10 * 1000000000ll;
    at(LONG_BEFORE, 0);
    sTrueNs += 150000000;
}

// ---- the neighbour asks us ----

static void test_responder(When when, int64_t step_ns) {
    start(when, step_ns);

    RawPtpMessage req = {0};
    PtpHeader h;
    ptp_gptp_fill_header(&h, PTP_MT_PDelay_Req, PTP_PCKT_SIZE_PDELAY_REQ, 0, 7, 0);
    h.clockIdentity = PEER_ID;
    ptp_construct_binary_header(req.data, &h);
    req.size = PTP_PCKT_SIZE_PDELAY_REQ;

    int64_t came = sTrueNs;
    receive(&req);
    at(TASK, 100000);
    ptp_send_pdelay_resp(&req);
    RawPtpMessage resp = sSent;
    at(LAUNCH_2, 100000);
    int64_t held = sTrueNs - came;
    resp.ts = phc();
    at(FOLLOW_UP, 50000);
    resp.pTxCb(&resp);
    at(AFTER, 50000);

    bool completed = (sSentN == 2);
    bool want = (when == NO_STEP) || (when == LONG_BEFORE) || (when == AFTER);
    int64_t told = completed ? body_time_ns(&sSent) - body_time_ns(&resp) : 0;

    if (completed) {
        CHECK(want && (told == held), "responder, step %+" PRId64 " ns %s: t3 - t2 = %" PRId64 " ns (held %" PRId64 ")",
              step_ns, WHEN[when], told, held);
    } else {
        CHECK(!want && (sSentN == 1), "responder, step %+" PRId64 " ns %s: no Follow_Up", step_ns, WHEN[when]);
    }
}

// ---- we ask the neighbour ----

#define LINK_NS (300)
#define TURN_NS (400000)

/// The neighbour's Pdelay_Resp (t2) or its Follow_Up (t3), to the request with this sequenceId.
static RawPtpMessage peer_msg(PtpMessageType mt, uint16_t seq, int64_t t_ns) {
    RawPtpMessage m = {0};
    PtpHeader h;
    ptp_gptp_fill_header(&h, mt, PTP_PCKT_SIZE_PDELAY_RESP, 0, seq, 0x7f);
    h.clockIdentity = PEER_ID;
    h.flags.PTP_TWO_STEP = (mt == PTP_MT_PDelay_Resp);
    ptp_construct_binary_header(m.data, &h);
    TimestampI t = ts_of(t_ns);
    ptp_write_binary_timestamps(m.data, &t, 1);
    PtpDelay_RespIdentification id = {OWN_ID, PTP_PORT_ID};
    ptp_write_delay_resp_id_data(m.data, &id);
    m.size = PTP_PCKT_SIZE_PDELAY_RESP;
    return m;
}

/// One exchange of ours, the request due since a while. Returns whether it gave a link delay.
static bool exchange(void) {
    uint8_t before = PD.delayN;
    unsigned sent = sSentN;
    sTrueNs += 1100000000;
    PD.tmr = UINT16_MAX - 1;
    ptp_gptp_pdelay_tick();
    if (sSentN != sent + 1) {
        CHECK(false, "requester: %u requests sent, not one", sSentN - sent);
        return false;
    }

    RawPtpMessage req = sSent;
    at(LAUNCH_1, 50000);
    int64_t left = sTrueNs;
    req.ts = phc();
    req.pTxCb(&req);

    sTrueNs = left + 2 * LINK_NS + TURN_NS;
    RawPtpMessage resp = peer_msg(PTP_MT_PDelay_Resp, PD.seq, left + LINK_NS);
    receive(&resp);
    at(TASK, 50000);
    PtpHeader h;
    ptp_extract_header(&h, resp.data);
    ptp_gptp_pdelay_rx(&resp, &h);

    at(FOLLOW_UP, 50000);
    RawPtpMessage fu = peer_msg(PTP_MT_PDelay_Resp_Follow_Up, PD.seq, left + LINK_NS + TURN_NS);
    ptp_extract_header(&h, fu.data);
    ptp_gptp_pdelay_rx(&fu, &h);
    at(AFTER, 50000);

    return PD.delayN != before;
}

static void test_requester(When when, int64_t step_ns) {
    start(when, step_ns);

    // t1 to t4, and what the driver cannot tell from it. LAUNCH_1 costs a good exchange: the count is taken before it
    bool want = (when == NO_STEP) || (when == LONG_BEFORE) || (when == TASK) || (when == FOLLOW_UP) || (when == AFTER);
    bool used = exchange();
    bool right = !used || (PD.meanLinkDelay == LINK_NS);
    CHECK((used == want) && right, "requester, step %+" PRId64 " ns %s: %s, link delay %" PRId64 " ns", step_ns, WHEN[when],
          used ? "used" : "not used", PD.meanLinkDelay);

    sWhen = NO_STEP;
    used = exchange();
    CHECK(used && (PD.meanLinkDelay == LINK_NS) && PD.asCapable && (PD.lostTotal == 0),
          "requester, step %+" PRId64 " ns %s: the next exchange gives %" PRId64 " ns, asCapable %d, lost %u", step_ns,
          WHEN[when], PD.meanLinkDelay, PD.asCapable, (unsigned)PD.lostTotal);
}

// the neighbour takes 150 ms, longer than the driver's margin: only the count kept with the request tells
static void test_requester_step_after_t1(int64_t step_ns) {
    start(NO_STEP, step_ns);
    sTrueNs += 1100000000;
    PD.tmr = UINT16_MAX - 1;
    ptp_gptp_pdelay_tick();
    RawPtpMessage req = sSent;
    int64_t left = sTrueNs;
    req.ts = phc();
    req.pTxCb(&req);
    step(step_ns);
    sTrueNs = left + 150000000;
    RawPtpMessage resp = peer_msg(PTP_MT_PDelay_Resp, PD.seq, left + LINK_NS);
    receive(&resp);
    PtpHeader h;
    ptp_extract_header(&h, resp.data);
    ptp_gptp_pdelay_rx(&resp, &h);
    RawPtpMessage fu = peer_msg(PTP_MT_PDelay_Resp_Follow_Up, PD.seq, left + 150000000 - LINK_NS);
    ptp_extract_header(&h, fu.data);
    ptp_gptp_pdelay_rx(&fu, &h);
    CHECK(PD.delayN == 0, "requester, step %+" PRId64 " ns 150 ms before the answer: not used", step_ns);
}

// another thread is in the middle of a step as the first count is read: whether the clock has moved yet is not known, so
// not even an equal count says that two timestamps can be subtracted

static void test_requester_during_step(int64_t step_ns) {
    start(NO_STEP, step_ns);
    sTrueNs += 1100000000;
    PD.tmr = UINT16_MAX - 1;
    step_begins(0); // and moves the clock a little later
    ptp_gptp_pdelay_tick();
    RawPtpMessage req = sSent;
    int64_t left = sTrueNs;
    req.ts = phc();
    req.pTxCb(&req);
    sPhcOffsetNs += step_ns;
    step_done();
    sTrueNs = left + 2 * LINK_NS + TURN_NS;
    RawPtpMessage resp = peer_msg(PTP_MT_PDelay_Resp, PD.seq, left + LINK_NS);
    receive(&resp);
    PtpHeader h;
    ptp_extract_header(&h, resp.data);
    ptp_gptp_pdelay_rx(&resp, &h);
    RawPtpMessage fu = peer_msg(PTP_MT_PDelay_Resp_Follow_Up, PD.seq, left + LINK_NS + TURN_NS);
    ptp_extract_header(&h, fu.data);
    ptp_gptp_pdelay_rx(&fu, &h);
    CHECK(PD.delayN == 0, "requester, step %+" PRId64 " ns in progress as the request is made: not used", step_ns);
}

static void test_responder_during_step(int64_t step_ns) {
    start(NO_STEP, step_ns);
    RawPtpMessage req = {0};
    PtpHeader h;
    ptp_gptp_fill_header(&h, PTP_MT_PDelay_Req, PTP_PCKT_SIZE_PDELAY_REQ, 0, 7, 0);
    h.clockIdentity = PEER_ID;
    ptp_construct_binary_header(req.data, &h);
    req.size = PTP_PCKT_SIZE_PDELAY_REQ;
    step_begins(0); // and moves the clock a little later
    receive(&req);
    ptp_send_pdelay_resp(&req);
    RawPtpMessage resp = sSent;
    sPhcOffsetNs += step_ns;
    resp.ts = phc();
    resp.pTxCb(&resp);
    step_done();
    CHECK(sSentN == 1, "responder, step %+" PRId64 " ns in progress from the request to the Follow_Up: none sent", step_ns);
}

// ---- a step in our own exchange, and the count of lost responses ----

/// A request of ours goes out, the one before is judged by it.
static int64_t ask(void) {
    sTrueNs += 1100000000;
    PD.tmr = UINT16_MAX - 1;
    ptp_gptp_pdelay_tick();
    return sTrueNs;
}

static void sent(int64_t t1_offset_ns) {
    RawPtpMessage req = sSent;
    req.ts = ts_of(sTrueNs + t1_offset_ns);
    req.pTxCb(&req);
}

static void take(RawPtpMessage *pMsg) {
    PtpHeader h;
    ptp_extract_header(&h, pMsg->data);
    ptp_gptp_pdelay_rx(pMsg, &h);
}

static int64_t sTurnNs = TURN_NS; // how long the neighbour takes

/// The neighbour's answer to the request that left at `left`, with a Follow_Up or without.
static void answer(int64_t left, bool followUp) {
    sTrueNs = left + 2 * LINK_NS + sTurnNs;
    RawPtpMessage m = peer_msg(PTP_MT_PDelay_Resp, PD.seq, left + LINK_NS);
    receive(&m);
    take(&m);
    if (followUp) {
        m = peer_msg(PTP_MT_PDelay_Resp_Follow_Up, PD.seq, left + LINK_NS + sTurnNs);
        take(&m);
    }
}

/// One exchange, the clock stepped in it or not.
static void one(bool stepped, bool followUp) {
    int64_t left = ask();
    sent(sPhcOffsetNs);
    if (stepped) {
        step(1500000000);
    }
    answer(left, followUp);
}

static void locked(void) {
    start(NO_STEP, 0);
    for (int i = 0; i < 3; i++) {
        one(false, true);
    }
}

static void test_lost_count(bool stepped) {
    const char *with = stepped ? "a step in each" : "no step";

    locked();
    for (int i = 0; i < 9; i++) {
        one(stepped, false);
    }
    ask();
    CHECK((PD.lostResponses == 9) && PD.asCapable, "%s: 9 without a Follow_Up: %u lost in a row, asCapable %d", with,
          (unsigned)PD.lostResponses, PD.asCapable);
    one(stepped, false);
    ask();
    CHECK(!PD.asCapable, "%s: more than 9 without a Follow_Up: %u lost in a row, asCapable %d", with,
          (unsigned)PD.lostResponses, PD.asCapable);

    locked();
    for (int i = 0; i < 9; i++) {
        one(false, false);
    }
    one(stepped, true);
    one(false, false);
    ask();
    CHECK((PD.lostResponses == 1) && PD.asCapable, "%s: 9 lost, one answered in full, 1 lost: %u in a row, asCapable %d",
          with, (unsigned)PD.lostResponses, PD.asCapable);
}

static void test_no_measurement_yet(void) {
    start(NO_STEP, 0);
    one(true, true);
    CHECK(!S.gptp.tuningRec.valid, "answered, a step in it: the record of our tuning does not start at its t4");
    one(true, true);
    CHECK(!PD.asCapable && !PD.delayValid, "answered twice, a step in each: not asCapable, nothing is measured yet");
    one(false, true);
    CHECK(PD.asCapable && (PD.meanLinkDelay == LINK_NS), "then once without a step: asCapable");
    CHECK(S.gptp.tuningRec.valid, "and the record starts");
}

// a clock made in software: t1 is converted to the clock's time as it is reported, here after the answer and a step
static void test_late_t1(int64_t step_ns) {
    start(NO_STEP, 0);
    int64_t left = ask();
    RawPtpMessage req = sSent;
    answer(left, true);
    step(step_ns);
    req.ts = ts_of(left + sPhcOffsetNs);
    req.pTxCb(&req);
    CHECK((PD.delayN == 0) && !PD.inFlight, "requester, step %+" PRId64 " ns after the answer, before t1 is known: not used",
          step_ns);
}

static void test_step_as_queued(int64_t step_ns) {
    start(NO_STEP, 0);
    int64_t before = sPhcOffsetNs;
    sStepAtEnqueue = step_ns;
    int64_t left = ask();
    sent(before); // it had left when the step came
    sTurnNs = 150000000; // longer than the driver's margin: only the count kept with the request tells
    answer(left, true);
    sTurnNs = TURN_NS;
    CHECK(PD.delayN == 0, "requester, step %+" PRId64 " ns as the request is queued: not used", step_ns);
}

// the 2011 profile counts a late answer as lost. Across a step the times do not tell how late it was: it is not judged
static void test_2011(int64_t step_ns) {
    for (int late = 0; late <= 1; late++) {
        start(NO_STEP, 0);
        S.gptp.pdelay2011 = true;
        int64_t left = ask();
        sent(sPhcOffsetNs);
        if (step_ns != 0) {
            step(step_ns);
        }
        sTrueNs = left + (late ? 600000000 : TURN_NS);
        RawPtpMessage m = peer_msg(PTP_MT_PDelay_Resp, PD.seq, left + LINK_NS);
        receive(&m);
        take(&m);
        m = peer_msg(PTP_MT_PDelay_Resp_Follow_Up, PD.seq, left + LINK_NS + TURN_NS);
        take(&m);
        ask();
        unsigned want = (late && (step_ns == 0)) ? 1 : 0;
        CHECK((PD.lostTotal == want) && ((PD.delayN == 0) == (late || (step_ns != 0))),
              "2011, step %+" PRId64 " ns, the answer %s: %u lost", step_ns, late ? "late" : "in time",
              (unsigned)PD.lostTotal);
    }
}

int main(void) {
    static const int64_t STEPS[] = {100001, -100001, 10000000, -10000000, 1500000000, -1500000000};

    for (When w = NO_STEP; w < MOMENTS; w++) {
        for (unsigned i = 0; i < ((w == NO_STEP) ? 1 : sizeof(STEPS) / sizeof(STEPS[0])); i++) {
            int64_t ns = (w == NO_STEP) ? 0 : STEPS[i];
            if (w != LAUNCH_1) {
                test_responder(w, ns);
            }
            if (w != LAUNCH_2) {
                test_requester(w, ns);
            }
        }
    }
    for (unsigned i = 0; i < sizeof(STEPS) / sizeof(STEPS[0]); i++) {
        test_requester_step_after_t1(STEPS[i]);
        test_requester_during_step(STEPS[i]);
        test_responder_during_step(STEPS[i]);
        test_late_t1(STEPS[i]);
        test_step_as_queued(STEPS[i]);
        test_2011(STEPS[i]);
    }
    test_2011(0);
    test_lost_count(false);
    test_lost_count(true);
    test_no_measurement_yet();

    printf("test_pdelay_step: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
