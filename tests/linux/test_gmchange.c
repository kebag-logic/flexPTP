/* SPDX-License-Identifier: MIT
 * Exercise the real slave correction and GM estimator against an independent
 * piecewise-linear clock. The ratios are from gptp-gmchange-7l/run.log; the
 * settling trajectory and processing delays are synthetic, not a board trace.
 */
#include <stdio.h>
#include <stdarg.h>
#include "slave.c"
#include "gptp.c"

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};
static double now, local, applied, target, delay;
static unsigned failures;

int flexptpd_printf(const char *fmt, ...) { (void)fmt; return 0; }
void ptp_collect_stats(int64_t d) { (void)d; }
void kalman_filter_reset(void) {}

static void advance(double t) {
    local += (t - now) * (1.0 + applied * 1e-9);
    now = t;
}

void linux_get_time(TimestampU *t) {
    int64_t n = llround(local * 1e9);
    t->sec = n / 1000000000;
    t->nanosec = n % 1000000000;
}

void linux_set_time(uint32_t s, uint32_t ns) { local = s + ns * 1e-9; }
void linux_step_time(int64_t delta_ns) { local += delta_ns * 1e-9; }
void linux_adjust_clock(double ppb) { applied = ppb; }

float kalman_filter_run(int32_t d, PtpServoAuxInput *a) {
    (void)d; (void)a;
    advance(now + delay);
    return target - S.hwclock.tuning_ppb;
}

static void check(const char *name, bool ok) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    failures += !ok;
}

static void run(const char *name, double rr, double gm, double startup, double lag, int cycles) {
    double final = (rr * gm - 1.0) * 1e9;
    memset(&S, 0, sizeof(S));
    S.gptp.enabled = true;
    S.gptp.pdelay.delayValid = true;
    S.slave.coarseLimit = PTP_DEFAULT_COARSE_TRIGGER_NS;
    S.gptp.ownInfo.gmTimeBaseIndicator = 6;
    // Neither ratio alone supplies the post-servo clock frequency. The Sync
    // timestamps already describe the GM timescale, including cumulative rate.
    S.gptp.rateRatio = 1.01;
    S.gptp.pdelay.nrr = .99;
    now = local = 1;
    applied = S.hwclock.tuning_ppb = final + startup;
    for (int k = 0; k <= cycles; ++k) {
        double t = 1.0 + k * 0.125;
        advance(t);
        nsToTsI(&S.slave.scd.t[T1], llround((1 + (t - 1) * gm) * 1e9));
        nsToTsI(&S.slave.scd.t[T2], llround(local * 1e9));
        target = k == cycles ? final : final + startup * exp(-(t-1)/4);
        delay = lag < 0 ? (k % 2 ? .001 : .04) : lag;
        ptp_perform_correction();
    }
    // Measured independently from the virtual clock's actual held tuning.
    double measured = (1 + applied * 1e-9) / gm;
    double expected = TWO_POW_41 * (measured - 1);
    double estimatedGm;
    int64_t phase;
    check("history supplies a rate", gm_rate_ppb(&estimatedGm, &phase));
    double encoded = floor((S.hwclock.tuning_ppb - estimatedGm) * 1e-9 * TWO_POW_41);
    ptp_gptp_new_time_base();
    int got = S.gptp.ownInfo.scaledLastGmFreqChange;
    printf("%s: rr=%.15f expected=%.3f got=%d error=%.3f ppb\n",
           name, measured, expected, got, (got-expected)/TWO_POW_41*1e9);
    // The feature's 50% tolerance is unchanged; no software-timestamp floor.
    check(name, fabs(got-expected) <= .5*fabs(expected));
    check("time base increments and history is consumed",
          S.gptp.ownInfo.gmTimeBaseIndicator == 7 && S.gptp.syncHist.n == 0);
    check("11.4.4.3.9 rounds toward the next smaller signed integer", got == encoded);
}

int main(void) {
    const double slow = 0.999999992641193;
    const double fast = 0.9999999879784353;
    run("7l slower GM, immediate tuning", slow, 1-10e-6, -20000, 0, 256);
    run("7l slower GM, delayed tuning", slow, 1-10e-6, -20000, .01, 256);
    run("7l faster GM, delayed tuning", fast, 1+10e-6, 20000, .05, 256);
    run("positive frequency change", 1 + (1-slow), 1-10e-6, 20000, .01, 256);
    run("variable processing delay", slow, 1-10e-6, -20000, -1, 256);
    run("wrapped history", slow, 1-10e-6, -20000, .01, 512);
    run("unsettled takeover", slow, 1-10e-6, -20000, .01, 64);
    return failures != 0;
}
