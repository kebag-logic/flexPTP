// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_driver_steps.c - the Linux driver and the count of the clock's steps (clock_steps.h), its system calls answered
// here: every step it makes is counted twice, refused or not, and a received message carries the count its timestamp
// belongs to. In hardware mode, as on a board, the timestamp is older than the driver's read.

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/timex.h>
#include <time.h>

static int64_t sMonoNs = 1000000000000, sRealNs = 5000000000000; // the two system clocks
static bool sRefuse;                                             // the PHC takes no setting

static void pass_time(int64_t ns) {
    sMonoNs += ns;
    sRealNs += ns;
}

static int test_gettime(clockid_t c, struct timespec *t) {
    int64_t ns = (c == CLOCK_MONOTONIC) ? sMonoNs : sRealNs;
    *t = (struct timespec){ns / 1000000000, ns % 1000000000};
    return 0;
}

static int test_settime(clockid_t c, const struct timespec *t) {
    (void)c;
    (void)t;
    return sRefuse ? -1 : 0;
}

static int test_adjtime(clockid_t c, struct timex *t) {
    (void)c;
    (void)t;
    return sRefuse ? -1 : 0;
}

static ssize_t test_recvmsg(int fd, struct msghdr *pMsg, int flags);

#define clock_gettime test_gettime
#define clock_settime test_settime
#define clock_adjtime test_adjtime
#define recvmsg test_recvmsg
#include "nsd_linux.c"

static int failures;

static void check(bool ok, const char *what) {
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
    failures += !ok;
}

PtpCoreState gPtpCoreState;

int flexptpd_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}

// ---- one Pdelay_Req waits in the socket ----

static bool sWaiting;
static int64_t sKernelNs;                   // its software timestamp, 0 for none
static void (*sDuringRead)(void);           // what happens before recvmsg() returns

static ssize_t test_recvmsg(int fd, struct msghdr *pMsg, int flags) {
    (void)fd;
    (void)flags;
    if (!sWaiting) {
        return -1;
    }
    sWaiting = false;

    memset(pMsg->msg_iov[0].iov_base, 0, 54);
    ((uint8_t *)pMsg->msg_iov[0].iov_base)[0] = 0x12;

    struct scm_timestamping tss = {0};
    tss.ts[0] = (struct timespec){sKernelNs / 1000000000, sKernelNs % 1000000000};
    tss.ts[2] = (struct timespec){7, 0}; // the hardware's
    struct cmsghdr *cm = CMSG_FIRSTHDR(pMsg);
    cm->cmsg_level = SOL_SOCKET;
    cm->cmsg_type = SO_TIMESTAMPING;
    cm->cmsg_len = CMSG_LEN(sizeof(tss));
    memcpy(CMSG_DATA(cm), &tss, sizeof(tss));
    pMsg->msg_controllen = CMSG_SPACE(sizeof(tss));

    if (sDuringRead != NULL) {
        sDuringRead();
    }
    return 54;
}

static uint32_t sHandedSteps; // what the core got
static unsigned sHandedN;

void ptp_receive_enqueue_steps(const void *pPayload, uint32_t len, uint32_t ts_sec, uint32_t ts_ns, int tp,
                               uint32_t clockSteps) {
    (void)pPayload;
    (void)len;
    (void)ts_ns;
    (void)tp;
    sHandedN += (ts_sec == 7) || sw_mode;
    sHandedSteps = clockSteps;
}

/// The message is `waited_ns` old when it is read. Returns whether its timestamp counts as on today's time scale.
static bool receive_after(int64_t waited_ns) {
    sKernelNs = sRealNs;
    pass_time(waited_ns);
    sWaiting = true;
    receive_messages(0, true);
    return sHandedSteps == ptp_clock_steps();
}

static void step_now(void) {
    linux_step_time(-1000000);
}

static void step_then_read(void) {
    step_now();
    pass_time(20000);
}

int main(void) {
    uint32_t n = ptp_clock_steps();
    linux_step_time(1000);
    check(ptp_clock_steps() == n + 2, "linux_step_time() counts its step");
    linux_set_time(1, 0);
    check(ptp_clock_steps() == n + 4, "linux_set_time() counts its step");
    sRefuse = true;
    linux_step_time(1000);
    linux_set_time(1, 0);
    sRefuse = false;
    check(ptp_clock_steps() == n + 8, "a step the PHC refuses is counted too, and the count is even at rest");
    linux_adjust_clock(100.0);
    check(ptp_clock_steps() == n + 8, "a change of the frequency is no step");

    pass_time(NS_PER_SEC);
    check(receive_after(20000), "hardware: read 20 us after the kernel's timestamp, no step: on today's scale");
    check(receive_after(900000000), "hardware: read 900 ms after it, no step: on today's scale");

    sDuringRead = step_then_read;
    check(!receive_after(20000), "hardware: a step while the message waits: on the scale before");
    sDuringRead = NULL;

    pass_time(5000000);
    check(!receive_after(20000), "hardware: a step 5 ms before the kernel's timestamp: it may be on the scale before");
    pass_time(6000000);
    check(receive_after(20000), "hardware: a step 11 ms before: on today's scale");

    step_now();
    pass_time(500000000);
    sRealNs += 3600 * NS_PER_SEC; // no age from here on: the system's time is set while the message waits
    sKernelNs = sRealNs - 7200 * NS_PER_SEC;
    sWaiting = true;
    receive_messages(0, true);
    check(sHandedSteps != ptp_clock_steps(), "hardware: age not known, a step in the last second: may be on the scale before");
    pass_time(NS_PER_SEC);
    sWaiting = true;
    receive_messages(0, true);
    check(sHandedSteps == ptp_clock_steps(), "hardware: age not known, no step in the last second: on today's scale");

    linux_nsd_set_sw_mode(0, 0.0);
    step_now();
    check(receive_after(20000), "software: the timestamp is made at the read, after the step: on today's scale");

    check(sHandedN == 8, "every message was handed to the core");

    printf("test_driver_steps: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
