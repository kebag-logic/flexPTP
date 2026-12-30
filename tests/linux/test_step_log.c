/* SPDX-License-Identifier: MIT
 * Every step the slave makes of our clock is said, with its number, its size and sign, its reason and the two times
 * of the Sync that led to it, whatever logging channels are on: a product runs with all of them off. A grandmaster
 * that makes us step with every Sync does not fill the log: ten lines at once, then one a minute, numbered. A step the
 * clock refuses is none: no line, no number. The line keeps to the formats that every port's MSG() knows.
 *
 * The real slave correction (slave.c) on a clock without rate error. A Sync is fed as its Follow_Up arrives.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "slave.c"

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};

#define SEC (1000000000LL)
#define MS (1000000LL)
#define SYNC_NS (125 * MS)
#define START_NS (1000 * SEC)
#define AT_ONCE (10) // lines that may come at once, then one a minute (slave.c)

static int64_t clockNs;      // our clock
static int64_t gmNs;         // the grandmaster's
static unsigned clockSteps;  // how often the clock was set or stepped
static bool refuse;          // the clock takes no step
static unsigned refused;     // how often it did not
static unsigned lines;       // step lines printed
static unsigned otherLines;  // everything else printed
static unsigned linesAtStep; // step lines printed as the clock was moved last
static char lastLine[512];   // the last step line
static bool plainFormats;    // all step lines used only the formats of manual/porting.dox
static unsigned failures;

// Only %d %i %u %lu %f %x %X %s %c %%, with a width or a precision: a small printf() does not take a 64-bit value from
// its arguments, and then prints the wrong ones (manual/porting.dox)
static bool plain(const char *fmt) {
    for (const char *p = strchr(fmt, '%'); p != NULL; p = strchr(p + 1, '%')) {
        p += 1 + strspn(p + 1, "0123456789.");
        p += (p[0] == 'l') && (p[1] == 'u');
        if ((*p == '\0') || (strchr("diufxXsc%", *p) == NULL)) {
            return false;
        }
    }
    return true;
}

int flexptpd_printf(const char *fmt, ...) {
    char text[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    if (strncmp(text, "Clock step ", 11) == 0) {
        lines++;
        plainFormats &= plain(fmt);
        strcpy(lastLine, text);
    } else {
        otherLines++;
    }
    return 0;
}

void linux_get_time(TimestampU *t) {
    t->sec = clockNs / SEC;
    t->nanosec = clockNs % SEC;
}

static bool step_to(int64_t ns) {
    if (refuse) {
        refused++;
        return false;
    }
    clockNs = ns;
    clockSteps++;
    linesAtStep = lines;
    return true;
}

bool linux_set_time(uint32_t s, uint32_t ns) { return step_to(s * SEC + ns); }
bool linux_step_time(int64_t delta_ns) { return step_to(clockNs + delta_ns); }

void linux_adjust_clock(double ppb) { (void)ppb; }
void kalman_filter_reset(void) {}
float kalman_filter_run(int32_t d, PtpServoAuxInput *a) { (void)d; (void)a; return 0; }
void ptp_collect_stats(int64_t d) { (void)d; }
void ptp_send_delay_req_message(void) {}
void ptp_invoke_user_event_cb(PtpUserEventCode event) { (void)event; }
void ptp_gptp_sync_history_clear(void) {}
void ptp_gptp_sync_sample(int64_t rx, int64_t d, double tuning, int64_t at, double before) {
    (void)rx; (void)d; (void)tuning; (void)at; (void)before;
}

static void check(bool ok, const char *what) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    failures += !ok;
}

// SLAVE and in step with the grandmaster, every logging channel off. The ticks run on: the ration of lines counts them
static void start(void) {
    uint32_t ticks = S.ticks;
    memset(&S, 0, sizeof(S));
    S.ticks = ticks;
    S.gptp.enabled = true;
    S.gptp.pdelay.delayValid = true;
    S.slave.coarseLimit = PTP_DEFAULT_COARSE_TRIGGER_NS;
    clockNs = gmNs = START_NS;
    clockSteps = refused = lines = otherLines = 0;
    refuse = false;
    lastLine[0] = '\0';
}

// the next Sync, its receive time wrong by `wrongNs`
static void sync_wrong_by(int64_t wrongNs) {
    clockNs += SYNC_NS;
    gmNs += SYNC_NS;
    S.ticks += FLEXPTP_MS_TO_TICKS(125);
    S.slave.messaging.sequenceID++;
    nsToTsI(&S.slave.scd.t[T1], gmNs);
    nsToTsI(&S.slave.scd.t[T2], clockNs + wrongNs);
    ptp_commence_e2e_correction();
}

static void good_syncs(unsigned n) {
    while (n--) {
        sync_wrong_by(0);
    }
}

static bool said(const char *text) {
    if (strstr(lastLine, text) != NULL) {
        return true;
    }
    printf("     no \"%s\" in: %s\n", text, lastLine);
    return false;
}

// One Sync 1.5 s off steps the clock at once, and the next good one steps it back
static void one_wrong_sync(void) {
    start();
    good_syncs(8);
    check(lines == 0 && clockSteps == 0, "in step with the grandmaster: no step, no line");
    sync_wrong_by(1500 * MS);
    check(clockSteps == 1 && lines == 1, "a Sync 1.5 s off: one step, one line, all channels off");
    check(said(": -1.500000000 s, ") && said("a time error of 1 s or more"), "its size, sign and reason");
    check(linesAtStep == 0, "said once the clock is stepped, not before");
    check(said("(Sync 9: T1 1001.125000000, T2 1002.625000000)"), "the Sync's number and its two times");
    sync_wrong_by(0);
    check(clockSteps == 2 && lines == 2 && said(": +1.500000000 s, "), "the step back is said too, with a +");
    good_syncs(8);
    check(clockSteps == 2 && lines == 2, "then no more");
}

// Without gPTP the clock is set to the Sync's sending time instead: said the same way
static void without_gptp(void) {
    start();
    S.gptp.enabled = false;
    good_syncs(8);
    clockNs -= 5 * SEC;
    good_syncs(1);
    check(clockSteps == 1 && lines == 1 && linesAtStep == 0 && said(": +5.000000000 s, "),
          "without gPTP: set, then said the same way");
}

// The clock really off by more than the coarse limit: said on the Sync that steps it, not on the one that trips it
static void coarse(int64_t offNs, const char *size) {
    start();
    good_syncs(8);
    clockNs += offNs;
    good_syncs(1);
    check(clockSteps == 0 && lines == 0, "coarse correction begun: no step yet, no line");
    good_syncs(12);
    check(clockSteps == 1 && lines == 1 && linesAtStep == 0, "coarse correction: one step, then one line");
    check(said(size) && said("the coarse correction"), "its size, sign and reason");
    check(clockNs == gmNs, "and the clock is right after it");
}

// The channels do not change it: said once, beside the lines the information channel has
static void channels_on(void) {
    start();
    S.logging.info = S.logging.logid = true;
    good_syncs(8);
    clockNs += 50 * MS;
    good_syncs(13);
    check(lines == 1 && otherLines > 0, "information channel on: said once, its own lines stay");
}

// On a network the path and the bridges are part of the step: the size said is the one the clock was moved by
static void with_delays(void) {
    start();
    good_syncs(8);
    nsToTsI(&S.network.meanPathDelay, 700);
    S.slave.scd.cf[T1] = 30000;
    S.slave.scd.cf[T2] = 400000;
    int64_t before = clockNs + SYNC_NS;
    sync_wrong_by(1500 * MS);
    check(clockNs - before == -1499569300 && said(": -1.499569300 s, "), "with a link delay and corrections: what the clock was moved by");
}

// The number of the last step line
static unsigned number(void) {
    unsigned n = 0;
    sscanf(lastLine, "Clock step %u:", &n);
    return n;
}

static void minutes(unsigned n) {
    good_syncs(n * 60 * 8);
}

// The clock refuses: no line, and no number, for each of the three ways it is stepped. Once it takes a step, that is said
// with the next number.
static void refusals(void) {
    start();
    minutes(AT_ONCE + 1);
    sync_wrong_by(1500 * MS);
    sync_wrong_by(0);
    unsigned before = number();

    refuse = true;
    sync_wrong_by(1500 * MS);
    good_syncs(8);
    check(refused == 1 && lines == 2, "a Sync 1.5 s off, the step refused: no line");
    clockNs += 50 * MS;
    good_syncs(40);
    check(refused > 1 && lines == 2, "coarse correction, the step refused: no line");
    S.gptp.enabled = false;
    refused = 0;
    clockNs -= 5 * SEC;
    good_syncs(1);
    check(refused == 1 && lines == 2, "without gPTP, the setting refused: no line");

    refuse = false;
    good_syncs(1);
    check(clockSteps == 3 && lines == 3 && number() == before + 1, "the next step taken has the next number");
}

// A grandmaster that makes us step with every Sync for ten minutes: ten lines, then one a minute, and the numbers
// count the steps not said. After a quiet while a pair of steps is said whole again.
static void a_step_every_sync(void) {
    start();
    minutes(AT_ONCE + 1);
    sync_wrong_by(1500 * MS);
    unsigned first = number();
    for (int k = 1; k < 10 * 60 * 8; ++k) {
        sync_wrong_by((k & 1) ? 0 : 1500 * MS);
    }
    printf("     %u steps, %u lines, the first number %u, the last %u\n", clockSteps, lines, first, number());
    check(clockSteps == 10 * 60 * 8, "ten minutes of a step with every Sync");
    check(lines >= AT_ONCE + 9 && lines <= AT_ONCE + 10, "said: ten at once, then one a minute");
    check(number() - first > 9 * 60 * 8 - 1, "the number counts the ones not said");

    unsigned before = number();
    minutes(3);
    lines = 0;
    sync_wrong_by(1500 * MS);
    unsigned there = number();
    sync_wrong_by(0);
    check(lines == 2 && there > before && number() == there + 1, "three quiet minutes later: there and back, both said");
}

// The ticks go round after some years: the ration goes on
static void ticks_go_round(void) {
    start();
    S.ticks = UINT32_MAX - 40;
    good_syncs(2);
    sync_wrong_by(1500 * MS);
    minutes(3);
    lines = 0;
    sync_wrong_by(1500 * MS);
    sync_wrong_by(0);
    check(lines == 2, "over the end of the tick count: still said");
}

int main(void) {
    plainFormats = true;
    one_wrong_sync();
    without_gptp();
    coarse(50 * MS, ": -0.050000000 s, ");
    coarse(-300 * MS, ": +0.300000000 s, ");
    with_delays();
    channels_on();
    refusals();
    a_step_every_sync();
    ticks_go_round();
    check(plainFormats, "every line keeps to the formats a port's MSG() must know");
    printf(failures ? "%u FAILED\n" : "all passed\n", failures);
    return failures != 0;
}
