// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_driver_steps.c - the Linux driver and the steps of its clock (clock_steps.h, nsd_linux_steps.h), its system calls
// answered here by clocks the test moves.
//
// The count handed to the core with a message is compared with the truth, which only the test knows: does the
// timestamp still go with the clock as it is, and with one taken before? The driver may refuse a good timestamp just
// after a step, and never lets a bad one pass.

#include <inttypes.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/timex.h>
#include <time.h>

#include "flexptp/clock_steps.h"

#define US (1000LL)
#define MS (1000000LL)
#define SEC (1000000000LL)

#define PHC_ID (4242)

static int64_t sMonoNs = 1000 * SEC;       // CLOCK_MONOTONIC, and true time
static int64_t sRealOff = 5000 * SEC;      // CLOCK_REALTIME less that
static int64_t sPhcOff = 1700000000 * SEC; // the PHC less that
static bool sRefuse;                       // the PHC takes no setting
static bool sBlind;                        // the PHC cannot be read

// ---- the driver's calls: at each of them another thread may get in between ----

static void in_between(void);

static int test_gettime(clockid_t c, struct timespec *t) {
    in_between();
    if ((c == PHC_ID) && sBlind) {
        return -1;
    }
    int64_t ns = sMonoNs + ((c == PHC_ID) ? sPhcOff : (c == CLOCK_REALTIME) ? sRealOff : 0);
    *t = (struct timespec){ns / SEC, ns % SEC};
    return 0;
}

static int test_settime(clockid_t c, const struct timespec *t) {
    (void)c;
    if (sRefuse) {
        return -1;
    }
    sPhcOff = t->tv_sec * SEC + t->tv_nsec - sMonoNs;
    return 0;
}

static int test_adjtime(clockid_t c, struct timex *t) {
    (void)c;
    if (sRefuse) {
        return -1;
    }
    if (t->modes & ADJ_SETOFFSET) {
        sPhcOff += t->time.tv_sec * SEC + t->time.tv_usec;
    }
    return 0;
}

static ssize_t test_recvmsg(int fd, struct msghdr *pMsg, int flags);

static uint32_t test_steps(void) {
    in_between();
    return ptp_clock_steps();
}

static int test_lock(pthread_mutex_t *m) {
    in_between();
    return pthread_mutex_lock(m);
}

#define clock_gettime test_gettime
#define clock_settime test_settime
#define clock_adjtime test_adjtime
#define recvmsg test_recvmsg
#define ptp_clock_steps test_steps
#define pthread_mutex_lock test_lock
#include "nsd_linux.c"
#undef ptp_clock_steps
#undef pthread_mutex_lock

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
static int64_t sStampMono; // when the hardware, or in software mode the kernel, stamped it
static int64_t sStampPhc;  // the hardware's timestamp

static ssize_t test_recvmsg(int fd, struct msghdr *pMsg, int flags) {
    (void)fd;
    (void)flags;
    if (!sWaiting) {
        return -1;
    }
    sWaiting = false;

    memset(pMsg->msg_iov[0].iov_base, 0, 54);
    ((uint8_t *)pMsg->msg_iov[0].iov_base)[0] = 0x12;

    int64_t sw = sStampMono + sRealOff;
    struct scm_timestamping tss = {0};
    tss.ts[0] = (struct timespec){sw / SEC, sw % SEC};
    if (!sw_mode) {
        tss.ts[2] = (struct timespec){sStampPhc / SEC, sStampPhc % SEC};
    }
    struct cmsghdr *cm = CMSG_FIRSTHDR(pMsg);
    cm->cmsg_level = SOL_SOCKET;
    cm->cmsg_type = SO_TIMESTAMPING;
    cm->cmsg_len = CMSG_LEN(sizeof(tss));
    memcpy(CMSG_DATA(cm), &tss, sizeof(tss));
    pMsg->msg_controllen = CMSG_SPACE(sizeof(tss));
    return 54;
}

static uint32_t sHandedSteps; // what the core got
static int64_t sHandedNs;
static unsigned sHandedN;

void ptp_receive_enqueue_steps(const void *pPayload, uint32_t len, uint32_t ts_sec, uint32_t ts_ns, int tp,
                               uint32_t clockSteps) {
    (void)pPayload;
    (void)len;
    (void)tp;
    sHandedN++;
    sHandedNs = ts_sec * SEC + ts_ns;
    sHandedSteps = clockSteps;
}

static void stamp(void) {
    sStampMono = sMonoNs;
    sStampPhc = sMonoNs + sPhcOff;
}

static void read_it(void) {
    sWaiting = true;
    receive_messages(0, true);
}

/// The core takes the timestamp to be on the clock's present time scale.
static bool taken(void) {
    return ptp_clock_not_stepped(sHandedSteps, ptp_clock_steps());
}

/// The clock now, less true time.
static int64_t clock_off(void) {
    return sw_mode ? vclock_at_locked(sMonoNs + sRealOff) - sMonoNs : sPhcOff;
}

/// The timestamp is on that time scale (to the ns the virtual clock's rounding may cost).
static bool goes_with(int64_t off) {
    return llabs(sHandedNs - sStampMono - off) <= 1;
}

// ---- a step in three parts, each at any point of the driver's reading ----

enum { BEGIN, CHANGE, END, PARTS };

static int sAt[PARTS] = {-1, -1, -1}; // the point at which each part is done
static int sPoint = -1;               // the one reached, -1 outside the test
static int sPart;                     // the next part
static int64_t sDelta;
static StepBegun sBegun;

static void reach(int point) {
    while ((sPart < PARTS) && (sAt[sPart] <= point)) {
        int part = sPart++;
        int was = sPoint;
        sPoint = -1; // the driver's calls in here are the other thread's
        if (part == BEGIN) {
            sBegun = step_begin();
        } else if (part == CHANGE) {
            if (sw_mode) {
                vclock_v_base += sDelta;
            } else {
                sPhcOff += sDelta;
            }
        } else {
            step_end(&sBegun);
        }
        sPoint = was;
    }
}

static void in_between(void) {
    if (sPoint >= 0) {
        sMonoNs += 3 * US;
        reach(++sPoint);
    }
}

static unsigned sPoints; // the most points seen

/// Points: 0 before the message is stamped, 1 after it, then one at each of the driver's calls. Returns if it was taken.
static bool step_in_parts(int begin, int change, int end, int64_t delta, bool another) {
    sMonoNs += 10 * SEC;
    if (another) { // done 5 ms before
        linux_step_time(MS);
        sMonoNs += 5 * MS;
    }
    sAt[BEGIN] = begin;
    sAt[CHANGE] = change;
    sAt[END] = end;
    sPart = 0;
    sDelta = delta;

    uint32_t reqSteps = ptp_clock_steps(); // a request of ours left now
    int64_t reqOff = clock_off();

    sMonoNs += 100 * US;
    reach(0);
    sMonoNs += 2 * US; // a step may have begun, and read the clock, a moment ago
    stamp();
    sMonoNs += 5 * US;
    sPoint = 1;
    reach(1);
    read_it();
    sPoints = ((unsigned)sPoint > sPoints) ? (unsigned)sPoint : sPoints;
    sPoint = -1;
    reach(1000);

    bool bad = (taken() && !goes_with(clock_off())) ||
               (ptp_clock_not_stepped(reqSteps, sHandedSteps) && !goes_with(reqOff));
    if (bad) {
        printf("       step %+" PRId64 " ns begun at point %d, made at %d, done at %d\n", delta, begin, change, end);
        failures++;
    }
    return taken();
}

static void test_every_interleaving(const char *mode) {
    static const int64_t STEPS[] = {100 * US, -100 * US, MS, -MS, 20 * MS, -20 * MS, 1500 * MS, -1500 * MS};
    int before = failures;
    unsigned n = 0;

    sPoints = 0;
    for (unsigned i = 0; i < sizeof(STEPS) / sizeof(STEPS[0]); i++) {
        for (int b = 0; b <= 12; b++) {
            for (int c = b; c <= 12; c++) {
                for (int e = c; e <= 12; e++, n += 2) {
                    step_in_parts(b, c, e, STEPS[i], false);
                    step_in_parts(b, c, e, STEPS[i], true);
                }
            }
        }
    }
    char what[160];
    snprintf(what, sizeof(what), "%s: a step in every order with the read, alone or 5 ms after another, %u cases: no bad timestamp taken", mode, n);
    check(failures == before, what);
    check((sPoints > 3) && (sPoints < 12), "the orders cover every call the driver makes");
}

// ---- chosen cases, hardware mode ----

/// A step, a message stamped `after_ns` after it (before it if negative), read `wait_ns` later. Returns if it was taken.
static bool step_and_read(int64_t delta, int64_t after_ns, int64_t wait_ns) {
    sMonoNs += 10 * SEC;
    if (after_ns < 0) {
        stamp();
        sMonoNs -= after_ns;
        linux_step_time(delta);
        sMonoNs += wait_ns + after_ns;
    } else {
        linux_step_time(delta);
        sMonoNs += after_ns;
        stamp();
        sMonoNs += wait_ns;
    }
    read_it();
    if (taken() && !goes_with(sPhcOff)) {
        check(false, "a bad timestamp taken");
    }
    return taken();
}

static void test_chosen(void) {
    static const int64_t YEARS = 50LL * 365 * 86400 * SEC;

    check(!step_and_read(1500 * MS, -10 * US, 11 * MS), "+1.5 s, stamped 10 us before it, read 11 ms later: not taken");
    check(!step_and_read(-MS, -10 * US, 30 * US), "-1 ms, stamped 10 us before it, read 30 us later: not taken");
    check(!step_and_read(-MS, -300 * US, 11 * MS), "-1 ms, stamped 300 us before it, read 11 ms later: not taken");
    check(!step_and_read(-MS, -300 * US, 950 * MS), "-1 ms, stamped 300 us before it, read 950 ms later: not taken");
    check(!step_and_read(-MS, 500 * US, 30 * US), "-1 ms, stamped 500 us after it, a time the clock shows twice: not taken");
    check(step_and_read(-MS, 1100 * US, 30 * US), "-1 ms, stamped 1.1 ms after it: taken");
    check(step_and_read(MS, 10 * US, 30 * US), "+1 ms, stamped 10 us after it: taken");
    check(step_and_read(1500 * MS, 10 * US, 30 * US), "+1.5 s, stamped 10 us after it: taken");
    check(!step_and_read(-800 * MS, 700 * MS, 30 * US), "-0.8 s, stamped 700 ms after it, a time shown twice: not taken");
    check(step_and_read(-800 * MS, 801 * MS, 30 * US), "-0.8 s, stamped 801 ms after it: taken");
    check(!step_and_read(-1500 * MS, -10 * US, 30 * US), "-1.5 s, stamped 10 us before it: not taken");
    check(step_and_read(-1500 * MS, 10 * US, 30 * US), "-1.5 s, stamped 10 us after it: taken, as it would be 1.5 s old");
    check(step_and_read(YEARS, 10 * US, 30 * US), "+50 years, stamped 10 us after it: taken");
    check(!step_and_read(-YEARS, -10 * US, 30 * US), "-50 years, stamped 10 us before it: not taken");
    check(step_and_read(-YEARS, 10 * US, 30 * US), "-50 years, stamped 10 us after it: taken");

    step_and_read(-MS, 2 * MS, 30 * US);
    unsigned n = 0;
    for (int i = 0; i < 8; i++) {
        sMonoNs += 125 * MS;
        stamp();
        sMonoNs += 30 * US;
        read_it();
        n += taken();
    }
    check(n == 8, "8 messages a second after a step: all taken");

    sMonoNs += 10 * SEC;
    stamp();
    sMonoNs += 900 * MS;
    read_it();
    check(taken(), "no step, read 900 ms after its timestamp: taken");

    // the system's time is set while a message waits: it plays no part
    sMonoNs += 10 * SEC;
    stamp();
    linux_step_time(-MS);
    sRealOff -= 20 * MS;
    sMonoNs += 21 * MS;
    read_it();
    check(!taken(), "a step, and the system's time set back, while it waits: not taken");

    sMonoNs += 10 * SEC;
    sBlind = true;
    linux_step_time(MS);
    sBlind = false;
    sMonoNs += MS;
    stamp();
    read_it();
    check(!taken(), "the PHC not readable around the step: not taken");
    sMonoNs += STEPS_OLDEST_NS;
    stamp();
    read_it();
    check(taken(), "and taken again 1 s later");

    for (int i = 0; i <= STEPS_KEPT; i++) {
        linux_step_time(MS);
        sMonoNs += MS;
    }
    stamp();
    read_it();
    check(!taken(), "more steps than are kept, within 1 s: not taken");
    sMonoNs += STEPS_OLDEST_NS;
    stamp();
    read_it();
    check(taken(), "and taken again 1 s later");
}

// ---- many steps and messages at random ----

static uint32_t rnd(uint32_t n) {
    static uint64_t x = 88172645463325252ull;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    return (uint32_t)((x >> 16) % n);
}

static void test_random(void) {
    static const int64_t SIZES[] = {2 * US, 150 * US, MS, 30 * MS, 400 * MS, 1500 * MS, 40 * SEC};
    int64_t start = sPhcOff;
    unsigned good = 0, refused = 0, stale = 0, bad = 0;

    for (int i = 0; i < 300000; i++) {
        sMonoNs += (rnd(4) == 0) ? 3 * SEC : rnd(300) * MS;
        unsigned before = rnd(3), during = rnd(3);
        for (unsigned k = 0; k < before + during; k++) {
            if (k == before) {
                stamp();
            }
            int64_t d = SIZES[rnd(7)] + rnd(1000);
            linux_step_time((sPhcOff > start) ? -d : d);
            sMonoNs += rnd(2) ? rnd(2000) * US : rnd(400) * MS;
        }
        if (during == 0) {
            stamp();
            sMonoNs += rnd(20) * US;
        }
        read_it();
        bool fits = goes_with(sPhcOff);
        bad += taken() && !fits;
        good += taken() && fits;
        refused += !taken() && fits;
        stale += !fits;
    }
    char what[200];
    snprintf(what, sizeof(what), "300000 messages among steps: %u good ones taken, %u refused, of %u bad ones %u taken", good,
             refused, stale, bad);
    check((bad == 0) && (good > 50000) && (stale > 100000), what);
}

int main(void) {
    phc_clkid = PHC_ID;

    uint32_t n = ptp_clock_steps();
    linux_step_time(1000);
    check(ptp_clock_steps() == n + 2, "linux_step_time() counts its step");
    linux_set_time(1700001000, 0);
    check(ptp_clock_steps() == n + 4, "linux_set_time() counts its step");
    sRefuse = true;
    linux_step_time(1000);
    linux_set_time(1, 0);
    sRefuse = false;
    check(ptp_clock_steps() == n + 8, "a step the PHC refuses is counted too, and the count is even at rest");
    linux_adjust_clock(100.0);
    check(ptp_clock_steps() == n + 8, "a change of the frequency is no step");

    test_chosen();
    test_every_interleaving("hardware");
    test_random();

    linux_nsd_set_sw_mode(0, 0.0);
    test_every_interleaving("software");
    sMonoNs += 10 * SEC;
    linux_step_time(-MS);
    stamp();
    sMonoNs += 20 * US;
    read_it();
    check(taken() && goes_with(clock_off()), "software: stamped and read just after a step: taken");

    printf("test_driver_steps: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
