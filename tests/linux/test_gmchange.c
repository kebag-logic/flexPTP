/* SPDX-License-Identifier: MIT
 * Exercise the real slave correction and GM estimator against an independent
 * piecewise-linear clock. The ratios are from gptp-gmchange-7l/run.log; the
 * settling trajectory and processing delays are synthetic, not a board trace.
 * The replayed cases take their oscillator wander from two held phases
 * recorded on a PocketBeagle 2 bench (gmchange_bench.h).
 */
#include <stdio.h>
#include <stdarg.h>
#include "slave.c"
#include "gptp.c"
#include "gmchange_bench.h"

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};
static double now, local, applied, target, delay;
static double drift;   // our free oscillator against the grandmaster over the current interval, ppb
static double gain;    // the stand-in servo's response to the time error, ppb/ns (0: follows target alone)
static int lateFrom = -1, lateTo = -1; // the Syncs whose receive stamps come 12 ns late
static unsigned failures;
static unsigned moved; // takeovers that changed our clock's rate or time

int flexptpd_printf(const char *fmt, ...) { (void)fmt; return 0; }
void ptp_collect_stats(int64_t d) { (void)d; }
void kalman_filter_reset(void) {}

static void advance(double t) {
    local += (t - now) * (1.0 + drift * 1e-9) * (1.0 + applied * 1e-9);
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
    (void)a;
    advance(now + delay);
    return target - gain * d - S.hwclock.tuning_ppb;
}

static void check(const char *name, bool ok) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    failures += !ok;
}

static void reset(double tuning) {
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
    drift = gain = 0;
    applied = S.hwclock.tuning_ppb = tuning;
}

// one Sync received at the grandmaster's time t (s), sent at gmNs
static void sync_at(double t, int64_t gmNs, int k) {
    advance(t);
    nsToTsI(&S.slave.scd.t[T1], gmNs);
    nsToTsI(&S.slave.scd.t[T2], llround(local * 1e9) + ((k >= lateFrom && k < lateTo) ? 12 : 0));
    ptp_perform_correction();
}

static void follow(double rr, double gm, double startup, double lag, int cycles) {
    double final = (rr * gm - 1.0) * 1e9;
    reset(final + startup);
    for (int k = 0; k <= cycles; ++k) {
        double t = 1.0 + k * 0.125;
        target = k == cycles ? final : final + startup * exp(-(t-1)/4);
        delay = lag < 0 ? (k % 2 ? .001 : .04) : lag;
        sync_at(t, llround((1 + (t - 1) * gm) * 1e9), k);
    }
}

// the change reported on taking over, less the clock's actual rate against the grandmaster (gmPpb: its rate
// against our free oscillator), in ppb; taking over must leave our clock's rate and time as they are
static double take_over(double gmPpb, double *pGot) {
    double measured = (1 + applied * 1e-9) / (1 + gmPpb * 1e-9);
    double expected = TWO_POW_41 * (measured - 1);
    double heldTuning = S.hwclock.tuning_ppb, heldApplied = applied, heldLocal = local;
    ptp_gptp_new_time_base();
    moved += S.hwclock.tuning_ppb != heldTuning || applied != heldApplied || local != heldLocal;
    *pGot = S.gptp.ownInfo.scaledLastGmFreqChange;
    return (*pGot - expected) / TWO_POW_41 * 1e9;
}

static void run(const char *name, double rr, double gm, double startup, double lag, int cycles) {
    follow(rr, gm, startup, lag, cycles);
    // Measured independently from the virtual clock's actual held tuning.
    double estimatedGm;
    int64_t phase;
    check("history supplies a rate", gm_rate_ppb(&estimatedGm, &phase));
    double encoded = floor((S.hwclock.tuning_ppb - estimatedGm) * 1e-9 * TWO_POW_41);
    double got;
    double error = take_over((gm - 1) * 1e9, &got);
    printf("%s: got=%.0f error=%.3f ppb\n", name, got, error);
    // The feature's 50% tolerance is unchanged; no software-timestamp floor.
    check(name, fabs(error) <= .5 * fabs(got / TWO_POW_41 * 1e9 - error));
    check("time base increments and history is consumed",
          S.gptp.ownInfo.gmTimeBaseIndicator == 7 && S.gptp.syncHist.n == 0);
    check("11.4.4.3.9 rounds toward the next smaller signed integer", got == encoded);
}

/* A coherent 12 ns delay on 16 consecutive receive stamps, anywhere in the history: a
 * short fit must not read it as a rate (the bound is the 4 ppb floor of the max(50 %, 4 ppb) grade). */
static void late_stamps(void) {
    double worst = 0;
    for (int end = 257; end >= 16; --end) {
        lateFrom = end - 16;
        lateTo = end;
        follow(0.999999992641193, 1 - 10e-6, -20000, .01, 256);
        double got, error = fabs(take_over(-10e3, &got));
        worst = error > worst ? error : worst;
    }
    lateFrom = lateTo = -1;
    printf("12 ns late on 16 consecutive Syncs: worst error %.2f ppb\n", worst);
    check("12 ns late on 16 consecutive Syncs moves the change by at most 4 ppb", worst <= 4.0);
}

// the previous estimator's error rms on the replayed takeovers below (a parabola through the whole history, 4.6785
// and 10.7534 ppb), rounded down: it fails these cases
#define PREVIOUS_RMS_PLUS10 (4.678)
#define PREVIOUS_RMS_MINUS10 (10.753)

// least-squares slope of y (ns) over x (s) for the points within h of c: ppb; NAN under minN points
static double slope(const double *x, const double *y, int n, double c, double h, int minN) {
    double s0 = 0, s1 = 0, s2 = 0, sy = 0, sxy = 0;
    for (int k = 0; k < n; ++k) {
        if (fabs(x[k] - c) > h) {
            continue;
        }
        double t = x[k] - c;
        s0 += 1; s1 += t; s2 += t * t; sy += y[k]; sxy += t * y[k];
    }
    return s0 < minN ? NAN : (s0 * sxy - s1 * sy) / (s0 * s2 - s1 * s1);
}

/* Follow a grandmaster whose rate against our oscillator wanders as on the bench, and take over every
 * quarter second from 8 s into the phase on. The truth is the two-sided 3 s line through the bench data at
 * the last Sync followed (about 1 ppb). The bound is the previous estimator's rms on the same cuts (a
 * parabola through the whole history): the new one must be closer to the wire on both phases. */
static void replay(const char *name, const int64_t (*row)[2], int n, double rate, double previousRms) {
    double x[n], y[n];
    for (int k = 0; k < n; ++k) {
        double g = row[k][1] * rate;
        x[k] = g * 1e-9;
        y[k] = row[k][0] - g; // our free oscillator less the grandmaster, ns
    }
    double mean = slope(x, y, n, x[n - 1] / 2, x[n - 1], 3);
    double sum2 = 0, worst = 0;
    int cuts = 0;
    for (double cut = 8.0; cut <= x[n - 1] - 1.5; cut += 0.25) {
        int m = 0;
        while (m < n && x[m] <= cut) {
            m++;
        }
        double truth = slope(x, y, n, x[m - 1], 1.5, 20);
        if (isnan(truth)) {
            continue; // a hole in the peer's stamps
        }
        reset(-mean);
        gain = 0.5;
        delay = .01;
        for (int k = 0; k < m; ++k) {
            drift = k ? (y[k] - y[k - 1]) / (x[k] - x[k - 1]) : 0;
            target = -mean;
            sync_at(1.0 + x[k], llround((1.0 + x[k]) * 1e9), k);
        }
        double got, error = take_over(-truth, &got);
        sum2 += error * error;
        worst = fabs(error) > worst ? fabs(error) : worst;
        cuts++;
    }
    double rms = sqrt(sum2 / cuts);
    printf("%s: %d takeovers, error rms %.2f ppb, max %.2f ppb (previous estimator rms %.3f)\n", name, cuts, rms,
           worst, previousRms);
    check(name, cuts >= 40 && rms < previousRms);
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
    late_stamps();
    replay("bench phase after a +10 ppm grandmaster", benchPlus10,
           (int)(sizeof(benchPlus10) / sizeof(benchPlus10[0])), benchRatePlus10, PREVIOUS_RMS_PLUS10);
    replay("bench phase after a -10 ppm grandmaster", benchMinus10,
           (int)(sizeof(benchMinus10) / sizeof(benchMinus10[0])), benchRateMinus10, PREVIOUS_RMS_MINUS10);
    check("taking over leaves the clock's rate and time as they are", moved == 0);
    return failures != 0;
}
