/* SPDX-License-Identifier: MIT
 * Exercise the real slave correction and GM estimator against an independent
 * piecewise-linear clock. The ratios are from gptp-gmchange-7l/run.log; the
 * settling trajectory and processing delays are synthetic, not a board trace.
 * The replayed cases take their oscillator wander from two held phases
 * recorded on a PocketBeagle 2 bench (gmchange_bench.h).
 * The Pdelay cases feed (t3, t4) pairs with a known rate between our time base
 * as grandmaster and the one we follow, as a peer measures it from our
 * Pdelay_Resp and Pdelay_Resp_Follow_Up, through a servo tuning the clock.
 */
#include <stdio.h>
#include <stdarg.h>
#include "slave.c"
#include "gptp.c"
#include "gptp_msg.c"
#include "gptp_signaling.c"
#include "gmchange_bench.h"

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};
static double now, local, applied, target, delay;
static double drift;   // our free oscillator against the grandmaster over the current interval, ppb
static double gain;    // the stand-in servo's response to the time error, ppb/ns (0: follows target alone)
static int lateFrom = -1, lateTo = -1; // the Syncs whose receive stamps come 12 ns late
static unsigned failures;
static unsigned moved; // takeovers that changed our clock's rate or time

static char lastLog[512]; // the last line logged

int flexptpd_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(lastLog, sizeof(lastLog), fmt, ap);
    va_end(ap);
    return 0;
}

// what the takeover's log line names between `key` and the next ')' or ','
static const char *logged(const char *key) {
    static char word[64];
    const char *p = strstr(lastLog, key);
    size_t n = 0;
    if (p == NULL) {
        return "(not logged)";
    }
    p += strlen(key);
    while (p[n] != '\0' && p[n] != ')' && p[n] != ',' && n + 1 < sizeof(word)) {
        n++;
    }
    memcpy(word, p, n);
    word[n] = '\0';
    return word;
}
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

bool linux_set_time(uint32_t s, uint32_t ns) { local = s + ns * 1e-9; return true; }
bool linux_step_time(int64_t delta_ns) { local += delta_ns * 1e-9; return true; }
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
// against our free oscillator), in ppb; taking over must leave our clock's rate and time as they are. No Pdelay
// exchange is fed here: the rate comes from the Syncs followed (the fallback), and our time base is taken to have
// run, while we were last grandmaster, at the tuning the clock keeps, so the change is the clock's rate.
static double take_over(double gmPpb, double *pGot) {
    S.gptp.ownTuningPpb = applied;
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
    check("history supplies a rate", gm_rate_ppb(S.gptp.syncRateN, &estimatedGm, &phase));
    double encoded = floor(((1 + S.hwclock.tuning_ppb * 1e-9) / (1 + estimatedGm * 1e-9) - 1) * TWO_POW_41);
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
 * short fit must not read it as a rate. The 4 ppb bound is this fallback's own regression bound; the
 * grading of the frequency change has no absolute floor. */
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

// ---- the rate from the Pdelay exchanges ----

void ptp_gptp_pdelay_tick(void) {}
void ptp_gptp_bmca_tick(void) {}
void ptp_gptp_publish_status(void) {}
void ptp_gptp_pdelay_reset(void) {}
void ptp_gptp_pdelay_interval_changed(void) {}
void ptp_gptp_bmca_reset(void) {}
void ptp_gptp_bmca_reselect(void) {}
void ptp_gptp_rsync_update(void) {}
void ptp_master_update_intervals(void) {}

#define OWN_ID (0x0102030405060708ULL)
#define OLD_GM_ID (0x1112131415161718ULL)
#define NB_ID (0x2122232425262728ULL)

static double gmT, ourT, nbT; // the old grandmaster's time, our clock's, the neighbour's, s
static double osc;            // our oscillator against the grandmaster's time, ppb
static double nbRate;         // the grandmaster's time against the neighbour's clock, ppb
static double oscDrift;       // how fast osc moves while we follow, ppb/s
static double cfNs;           // the correctionField of the neighbour's Pdelay_Resp_Follow_Up grows by this, ns
static int exchanges;         // Pdelay exchanges so far
static double lateTuning;     // a tuning applied between a Pdelay_Resp and its Follow_Up (NAN: none), ppb
static bool beforeIngress;    // applied before the Pdelay_Resp is processed already, after its t4
static uint64_t nbId;         // the neighbour's clockIdentity

// the grandmaster's time moves on by dt s; our clock runs at our oscillator's x (1 + its tuning)
static void pd_advance(double dt) {
    ourT += dt * (1 + osc * 1e-9) * (1 + S.hwclock.tuning_ppb * 1e-9);
    nbT += dt / (1 + nbRate * 1e-9);
    gmT += dt;
}

// the servo applies a tuning 5 ms after the Sync it followed
static void pd_tune(float ppb) {
    int64_t at = llround(ourT * 1e9);
    float previous = S.hwclock.tuning_ppb;
    S.hwclock.tuning_ppb = ppb;
    ptp_gptp_sync_sample(at - 5000000, llround((ourT - gmT) * 1e9), ppb, at, previous);
}

/* A completed Pdelay exchange: t3 on the neighbour's clock, as responseOriginTimestamp + correctionField (the
 * correctionField growing by cfNs each exchange, fractional ns included), t4 on ours. With lateTuning, the servo
 * applies that tuning 3 ms after t4, before the Pdelay_Resp_Follow_Up completes the exchange, or with
 * beforeIngress before the Pdelay_Resp itself is processed. */
static void pd_exchange(void) {
    TimestampI t3, t4;
    double event = nbT * 1e9;
    int64_t origin = (int64_t)floor(event - cfNs * exchanges++);
    nsToTsI(&t3, origin);
    nsToTsI(&t4, llround(ourT * 1e9));
    S.gptp.pdelay.responder = nbId;
    S.gptp.pdelay.responderPort = 1;
    if (!isnan(lateTuning) && beforeIngress) {
        pd_advance(0.003);
        pd_tune((float)lateTuning);
    }
    ptp_gptp_takeover_response_ingress(&t4);
    if (!isnan(lateTuning) && !beforeIngress) {
        pd_advance(0.003);
        pd_tune((float)lateTuning);
    }
    ptp_gptp_takeover_rate_point(&t3, event - (double)origin, &t4);
}

// 1 s of the grandmaster's time, a Pdelay exchange in it; following: a tuning after each of 8 Syncs
static void pd_second(bool following, double lock, double own, int *pk) {
    for (int i = 0; i < 8; ++i, ++*pk) {
        int k = *pk;
        if (following) {
            osc += oscDrift / 8;
            lock = (1 / (1 + osc * 1e-9) - 1) * 1e9;
            pd_advance(0.120);
            // pulled from the tuning it had to the grandmaster's rate in a few s, then wandering about it
            pd_tune((float)(lock + (own - lock) * exp(-k / 16.0) + 3.0 * sin(k * 0.9) + 1.5 * cos(k * 2.3)));
            pd_advance(0.005);
        } else {
            pd_advance(0.125);
        }
        if (i == 3) {
            pd_exchange();
        }
        ptp_gptp_tick();
    }
}

// the Follow_Up information of the grandmaster followed, matched to its Sync and sent by the neighbour
static void pd_source(double viaPpb) {
    PtpGptpFollowUpInfo info = {.valid = true,
                                .cumulativeScaledRateOffset = (int32_t)floor(viaPpb * 1e-9 * TWO_POW_41)};
    ptp_gptp_source_rate(&info, nbId, 1, S.gptp.bmca.gmChanges);
}

typedef struct {
    double gmS;       // seconds as grandmaster before following
    double driftPpbS; // our oscillator's drift while following, ppb/s
    double stepUs;    // a step of our clock while following (0: none), us
    double stepBeforeS; // that many s before the takeover
    bool stepSeen;    // the step clears the history, as every step of the slave does
    double newPeerBeforeS; // another neighbour from that many s before the takeover on (0: none)
    bool viaKnown;    // matched sync information of the grandmaster followed
    bool late;        // each Pdelay_Resp_Follow_Up completes after a tuning applied since its t4
    double cf;        // the neighbour's correctionField grows by this each exchange, ns
    const char *from; // where the rate must come from
} PdOptions;

static const PdOptions PD_PLAIN = {.gmS = 10, .viaKnown = true, .from = "Pdelay as grandmaster"};

/* Grandmaster for o.gmS s, our clock at the tuning own (ppb) kept from an earlier takeover or 0; then 60 s
 * following a grandmaster against which our time base, as it ran, is ppb fast, the servo tuning the clock after
 * every Sync; the grandmaster stops, 3 s pass, we take over. viaPpb: the grandmaster's time against the
 * neighbour's clock, as the Follow_Up's cumulativeScaledRateOffset carries it. A peer measures our time base's
 * rate from our Pdelay responses while we are grandmaster: 2^41 x (RR - 1) = 2^41 x ppb x 1e-9 is the change
 * expected. The bound, 10 % (for 0 untuned: exactly 0; tuned: 2^41 x 0.05 ppb, the timestamps being whole ns), is
 * this estimator's own regression bound, tighter than any grading. Taking over must not touch the clock. */
static double pd_run(const char *name, double ppb, double own, double viaPpb, PdOptions o) {
    memset(&S, 0, sizeof(S));
    S.logging.info = true;
    S.gptp.enabled = true;
    S.gptp.computeNrr = true;
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.ownInfo.gmTimeBaseIndicator = 6;
    S.hwclock.tuning_ppb = (float)own;
    applied = S.hwclock.tuning_ppb;
    osc = ((1 + ppb * 1e-9) / (1 + S.hwclock.tuning_ppb * 1e-9) - 1) * 1e9;
    nbRate = viaPpb;
    oscDrift = 0;
    cfNs = o.cf;
    exchanges = 0;
    nbId = NB_ID;
    lateTuning = NAN;
    gmT = nbT = ourT = 1000.0;
    double lock = (1 / (1 + osc * 1e-9) - 1) * 1e9; // the tuning that runs our clock at the grandmaster's rate
    int k = 0;

    S.gptp.bmca.gmIdentity = OWN_ID;
    for (int sec = 0; sec < o.gmS; ++sec) {
        pd_second(false, lock, own, &k);
    }

    // a better grandmaster: the port turns SlavePort
    S.gptp.bmca.gmIdentity = viaPpb == 0 && o.viaKnown ? NB_ID : OLD_GM_ID;
    S.gptp.bmca.gmChanges++;
    ptp_gptp_sync_history_clear();
    oscDrift = o.driftPpbS;
    k = 0;
    for (int sec = 0; sec < 63; ++sec) {
        if (o.stepUs != 0 && sec == 63 - (int)o.stepBeforeS) {
            ourT += o.stepUs * 1e-6;
            if (o.stepSeen) {
                ptp_gptp_sync_history_clear();
            }
        }
        if (o.newPeerBeforeS != 0 && sec == 63 - (int)o.newPeerBeforeS) {
            nbId = NB_ID + 1;
        }
        if (o.late && sec < 60) {
            lateTuning = S.hwclock.tuning_ppb + ((sec % 2) ? 50000.0 : -50000.0);
        }
        bool following = sec < 60;
        if (following && o.viaKnown) {
            pd_source(viaPpb);
        }
        pd_second(following, lock, own, &k);
        if (o.late && !isnan(lateTuning)) {
            pd_tune((float)lock); // back to the lock before the next Sync
            lateTuning = NAN;
        }
    }
    oscDrift = 0;

    float heldTuning = S.hwclock.tuning_ppb;
    double heldLocal = local;
    applied = NAN;
    ptp_gptp_new_time_base();
    check("taking over leaves the clock's rate and time as they are",
          S.hwclock.tuning_ppb == heldTuning && isnan(applied) && local == heldLocal);
    const char *from = logged("(rate from ");
    check(o.from, strcmp(from, o.from) == 0);
    check("the rate kept as grandmaster is used once", !S.gptp.gmRate.valid);

    double expected = TWO_POW_41 * ppb * 1e-9;
    double got = S.gptp.ownInfo.scaledLastGmFreqChange;
    double tol = ppb == 0 && own == 0 ? 0.0 : fmax(0.1 * fabs(expected), TWO_POW_41 * 0.05e-9);
    printf("%s: got=%.0f expected=%.0f (%+.3f ppb off, rate from %s)\n", name, got, expected,
           (got - expected) / TWO_POW_41 * 1e9, from);
    check(name, fabs(got - expected) <= tol);
    return (got - expected) / TWO_POW_41 * 1e9;
}

static void pd_case(const char *name, double ppb, double own, double viaPpb) {
    pd_run(name, ppb, own, viaPpb, PD_PLAIN);
}

/* Not grandmaster long enough to measure our time base then (2 s: 2 exchanges, 3 are taken): the rate comes from our
 * oscillator now, at the tuning we last had as grandmaster (Pdelay), or without enough exchanges from the Syncs
 * followed. */
static void pd_fallbacks(void) {
    PdOptions o = PD_PLAIN;
    o.gmS = 2;
    o.from = "Pdelay";
    pd_run("current Pdelay rate, not grandmaster long enough", -98, 0, 0, o);
    pd_run("current Pdelay rate, tuned, the grandmaster 10 ppm from the neighbour", 15, 20000.5, 10000, o);

    // a clock step 10 s before the takeover: the 10 exchanges after it are enough, those before it are not used
    o.stepUs = 300;
    o.stepBeforeS = 10;
    o.stepSeen = true;
    pd_run("300 us step 10 s before the takeover", -98, 0, 0, o);
    o.stepSeen = false;
    pd_run("300 us step 10 s before the takeover, the history not cleared", -98, 0, 0, o);
    o.stepUs = -900;
    pd_run("-900 us step 10 s before the takeover, the history not cleared", 98, 0, 0, o);

    // 5 s before: too few exchanges after it, the Syncs since the step tell the rate
    o.stepUs = 300;
    o.stepBeforeS = 5;
    o.stepSeen = true;
    o.from = "Sync";
    pd_run("300 us step 5 s before the takeover", -98, 0, 0, o);

    // another neighbour since we were grandmaster: not the one our time base was measured against
    o = PD_PLAIN;
    o.newPeerBeforeS = 30;
    o.from = "Pdelay";
    pd_run("another neighbour since we were grandmaster", -98, 0, 0, o);
    o.newPeerBeforeS = 5;
    o.from = "Sync";
    pd_run("another neighbour 5 s before the takeover", -98, 0, 0, o);

    // sync information unmatched or of another grandmaster: the Syncs followed
    o = PD_PLAIN;
    o.gmS = 2;
    o.viaKnown = false;
    o.from = "Sync";
    pd_run("no matched sync information from the grandmaster followed", 15, 20000.5, 10000, o);
}

// the grandmaster's sync information of an earlier grandmaster, or unmatched, is not taken (only the matched kind
// reaches ptp_gptp_source_rate); a neighbour other than the one measured as grandmaster gives the current rate
static void pd_source_checks(void) {
    PdOptions o = PD_PLAIN;
    o.viaKnown = false;
    o.from = "Sync";
    memset(&S, 0, sizeof(S));
    pd_source(10000);
    S.gptp.bmca.gmIdentity = OLD_GM_ID;
    S.gptp.bmca.gmChanges = 1;
    double via = 0;
    check("sync information from before the grandmaster changed is not used",
          !gm_over_neighbour(NB_ID, 1, &via));
    pd_source(10000);
    check("sync information of the grandmaster followed is used",
          gm_over_neighbour(NB_ID, 1, &via) && via == floor(10000e-9 * TWO_POW_41) / TWO_POW_41);
    check("sync information through another neighbour is not used", !gm_over_neighbour(NB_ID + 1, 1, &via));
    // a Follow_Up that came after the grandmaster changed, its Sync before: of the grandmaster followed by its identity
    // then, but not by the Sync
    PtpGptpFollowUpInfo info = {.valid = true, .cumulativeScaledRateOffset = 21990};
    S.gptp.bmca.gmChanges = 2;
    ptp_gptp_source_rate(&info, NB_ID, 1, 1);
    check("sync information whose Sync came under the previous grandmaster is not used",
          !gm_over_neighbour(NB_ID, 1, &via));
    S.gptp.sourceRate.valid = false;
    S.gptp.bmca.gmIdentity = NB_ID;
    check("the neighbour is the grandmaster: its rate is ours to it", gm_over_neighbour(NB_ID, 1, &via) && via == 0.0);
    ptp_gptp_reset();
    check("a reset starts our time base over", S.gptp.timeBaseEpoch == 1 && !S.gptp.sourceRate.valid);
}

// Measured while grandmaster and kept: our oscillator wandering while we follow does not move it, as it does not
// move the rate the peer measured before; at exactly the grandmaster's rate it is exactly 0.
static void pd_kept(void) {
    PdOptions o = PD_PLAIN;
    o.driftPpbS = 1.4;
    pd_run("-98 ppb, our oscillator drifting +1.4 ppb/s while following", -98, 0, 0, o);
    o.driftPpbS = -1.4;
    pd_run("+98 ppb, our oscillator drifting -1.4 ppb/s while following", 98, 0, 0, o);
    o.driftPpbS = 1.4;
    pd_run("+2 ppb tuned, drifting +1.4 ppb/s, the grandmaster 10 ppm from the neighbour", 2, 20000.5, 10000, o);
    o.driftPpbS = 0;
    pd_run("exactly the grandmaster's rate", 0, 0, 0, o);
    o.stepUs = 300;
    o.stepBeforeS = 10;
    pd_run("300 us step 10 s before the takeover, kept as grandmaster", -98, 0, 0, o);

    // the Pdelay_Resp_Follow_Up's correctionField counts, fractional ns included (IEEE 802.1AS-2020 11.2.19.3.3)
    o = PD_PLAIN;
    o.cf = -0.75;
    pd_run("-5 ppb, correctionField growing by -0.75 ns an exchange", -5, 0, 0, o);
    o.cf = 100.25;
    pd_run("+15 ppb, correctionField growing by 100.25 ns an exchange", 15, 0, 0, o);

    // the tuning at t4 is the one taken as the Pdelay_Resp came, not after a later adjustment
    o = PD_PLAIN;
    o.gmS = 2;
    o.late = true;
    o.from = "Pdelay";
    pd_run("-5 ppb, each Pdelay_Resp_Follow_Up after a 50 ppm adjustment", -5, 0, 0, o);
    beforeIngress = true;
    pd_run("-5 ppb, each Pdelay_Resp processed after a 50 ppm adjustment since its t4", -5, 0, 0, o);
    beforeIngress = false;
}

/* The reference timeline: the peer answers our Pdelay_Req from when its test starts, we become asCapable, listen
 * announceReceiptTimeout, announce, and it announces a better grandmaster after our 20th Follow_Up: 3 to 8 exchanges
 * complete while we are grandmaster, which its rate ratio is measured from. Our oscillator drifting while we follow
 * does not move the rate kept. */
static void pd_reference_timeline(void) {
    const double drifts[] = {0.0, 0.3, -0.3, 0.75, -0.75, 1.4, -1.4};
    for (int gmS = 3; gmS <= 8; ++gmS) {
        for (unsigned d = 0; d < sizeof(drifts) / sizeof(drifts[0]); ++d) {
            PdOptions o = PD_PLAIN;
            char name[128];
            o.gmS = gmS;
            o.driftPpbS = drifts[d];
            snprintf(name, sizeof(name), "reference timeline: %d s as grandmaster, drifting %+.2f ppb/s, -98 ppb",
                     gmS, drifts[d]);
            pd_run(name, -98, 0, 0, o);
            snprintf(name, sizeof(name), "reference timeline: %d s as grandmaster, drifting %+.2f ppb/s, +15 ppb tuned",
                     gmS, drifts[d]);
            pd_run(name, 15, 20000.5, 10000, o);
        }
    }
}

/* the grandmaster followed is the neighbour, from now on, s seconds, then 3 s silent (Pdelay goes on) */
static void pd_follow(int secs, double own, int *pk) {
    double lock = (1 / (1 + osc * 1e-9) - 1) * 1e9;
    S.gptp.bmca.gmIdentity = NB_ID;
    S.gptp.bmca.gmChanges++;
    ptp_gptp_sync_history_clear();
    *pk = 0;
    for (int sec = 0; sec < secs; ++sec) {
        pd_source(0);
        pd_second(true, lock, own, pk);
    }
    for (int sec = 0; sec < 3; ++sec) {
        pd_second(false, lock, own, pk);
    }
}

/* We take over; the value is checked against truthPpb, our time base's rate against the grandmaster's in our latest
 * period as grandmaster, within 10 %. Returns the tuning our clock holds. */
static double pd_take_over(const char *name, double truthPpb, const char *wantFrom) {
    float held = S.hwclock.tuning_ppb;
    ptp_gptp_new_time_base();
    S.gptp.bmca.gmIdentity = OWN_ID;
    S.gptp.bmca.gmChanges++;
    double expected = TWO_POW_41 * truthPpb * 1e-9;
    double got = S.gptp.ownInfo.scaledLastGmFreqChange;
    const char *from = logged("(rate from ");
    printf("%s: got=%.0f expected=%.0f (%+.3f ppb off, rate from %s)\n", name, got, expected,
           (got - expected) / TWO_POW_41 * 1e9, from);
    check(wantFrom, strcmp(from, wantFrom) == 0);
    check(name, fabs(got - expected) <= fmax(0.1 * fabs(expected), TWO_POW_41 * 0.05e-9));
    check("taking over leaves the clock's tuning", S.hwclock.tuning_ppb == held);
    return held;
}

/* Two periods as grandmaster, each followed by 60 s following: the second takeover reports the second period's time
 * base (our oscillator at the tuning held since the first takeover), measured in it from as few as 3 exchanges, never
 * the rate kept from the first; with fewer, the current one. cut: the neighbour stops answering between the two (as
 * between test cases), the rate history is cut. */
static void pd_periods(const char *name, double ppb, int gmS0, int gmS1, bool cut) {
    char line[200];
    int k = 0;
    memset(&S, 0, sizeof(S));
    S.logging.info = true;
    S.gptp.enabled = true;
    S.gptp.computeNrr = true;
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.ownInfo.gmTimeBaseIndicator = 6;
    osc = ppb;
    nbRate = oscDrift = cfNs = 0;
    exchanges = 0;
    nbId = NB_ID;
    lateTuning = NAN;
    gmT = nbT = ourT = 1000.0;
    S.gptp.bmca.gmIdentity = OWN_ID;

    for (int sec = 0; sec < gmS0; ++sec) {
        pd_second(false, 0, 0, &k);
    }
    pd_follow(60, 0, &k);
    snprintf(line, sizeof(line), "%s: the first takeover", name);
    double held = pd_take_over(line, ppb, "Pdelay as grandmaster");

    if (cut) {
        ptp_gptp_rate_history_cut();
    }
    for (int sec = 0; sec < gmS1; ++sec) {
        pd_second(false, 0, held, &k);
    }
    double truth = ((1 + osc * 1e-9) * (1 + held * 1e-9) - 1) * 1e9;
    pd_follow(60, held, &k);
    snprintf(line, sizeof(line), "%s: the second takeover, %d s as grandmaster at %.3f ppb held (%.3f ppb)", name, gmS1,
             held, truth);
    pd_take_over(line, truth, gmS1 >= 3 ? "Pdelay as grandmaster" : "Pdelay");
}

static void pd_consecutive(void) {
    pd_periods("-98 ppb, 20 s then 5 s as grandmaster", -98, 20, 5, false);
    pd_periods("-98 ppb, 20 s then 5 s as grandmaster, cut between", -98, 20, 5, true);
    pd_periods("+20 ppm, 20 s then 8 s as grandmaster", 20000, 20, 8, false);
    pd_periods("+20 ppm, 20 s then 3 s as grandmaster, cut between", 20000, 20, 3, true);
    pd_periods("-98 ppb, 20 s then 2 s as grandmaster: not the first period's rate", -98, 20, 2, false);
    pd_periods("+20 ppm, 5 s then 1 s as grandmaster: not the first period's rate", 20000, 5, 1, true);
    pd_periods("-98 ppb, 3 s then 12 s as grandmaster", -98, 3, 12, false);
}

/* Our time base as grandmaster at exactly the neighbour's rate: whole-ns t3 and t4 1 s apart, whatever our clock's
 * tuning, a constant fractional correctionField, 3 to 21 exchanges as grandmaster. Exactly 0 is reported. */
static void pd_exact_zero(void) {
    const double tunings[] = {0.0, 20000.0, -10000.0, 9999.0, 20000.5};
    const int64_t s = 1000000000;
    unsigned wrong = 0, cases = 0;
    for (unsigned i = 0; i < sizeof(tunings) / sizeof(tunings[0]); ++i) {
        for (int n = 3; n <= 21; ++n) {
            memset(&S, 0, sizeof(S));
            S.logging.info = true;
            S.gptp.enabled = true;
            S.gptp.computeNrr = true;
            S.hwoptions.clockIdentity = OWN_ID;
            S.hwclock.tuning_ppb = (float)tunings[i];
            S.gptp.bmca.gmIdentity = OWN_ID;
            S.gptp.pdelay.responder = NB_ID;
            S.gptp.pdelay.responderPort = 1;
            nbId = NB_ID;
            int64_t k = 0;
            for (; k < 60 + n; ++k) {
                TimestampI t3, t4;
                if (k == n) {
                    S.gptp.bmca.gmIdentity = NB_ID;
                    S.gptp.bmca.gmChanges++;
                    ptp_gptp_sync_history_clear();
                }
                nsToTsI(&t3, (k + 5000) * s + 123456789);
                nsToTsI(&t4, (k + 1000) * s);
                ptp_gptp_takeover_response_ingress(&t4);
                ptp_gptp_takeover_rate_point(&t3, 100.25, &t4);
                if (k >= n) {
                    pd_source(0);
                    ptp_gptp_sync_sample((k + 1000) * s + 1000, 0, S.hwclock.tuning_ppb, (k + 1000) * s + 2000,
                                         S.hwclock.tuning_ppb);
                }
                ptp_gptp_tick();
            }
            ptp_gptp_new_time_base();
            cases++;
            if (S.gptp.ownInfo.scaledLastGmFreqChange != 0 || strcmp(logged("(rate from "), "Pdelay as grandmaster")) {
                printf("exact: tuning %.1f ppb, %d exchanges: %" PRId32 " (rate from %s)\n", tunings[i], n,
                       S.gptp.ownInfo.scaledLastGmFreqChange, logged("(rate from "));
                wrong++;
            }
        }
    }
    printf("exactly the neighbour's rate: %u of %u takeovers report 0\n", cases - wrong, cases);
    check("exactly the neighbour's rate, whole-ns timestamps, any tuning: exactly 0", wrong == 0);
}

/* lastGmPhaseChange is of the Syncs followed alone: a cut of the rate history (a one-step responder, the neighbour's
 * rate no longer computed, the neighbour lost) leaves it as it is, and with it the Syncs it is taken from */
static void phase_kept_across_cuts(void) {
    uint8_t bytes[2][12];
    for (int cut = 0; cut < 2; ++cut) {
        follow(0.999999992641193, 1 - 10e-6, -20000, .01, 128);
        if (cut) {
            ptp_gptp_rate_history_cut();
        }
        ptp_gptp_new_time_base();
        memcpy(bytes[cut], S.gptp.ownInfo.lastGmPhaseChange, sizeof(bytes[cut]));
    }
    bool nonzero = false;
    for (int i = 0; i < 12; ++i) {
        nonzero |= bytes[0][i] != 0;
    }
    check("lastGmPhaseChange measured", nonzero);
    check("lastGmPhaseChange the same across a cut of the rate history", memcmp(bytes[0], bytes[1], 12) == 0);

    // the cut leaves the Syncs followed, and the rate counts from the next one
    follow(0.999999992641193, 1 - 10e-6, -20000, .01, 64);
    uint16_t syncs = S.gptp.syncHist.n;
    double ppb;
    int64_t lastNs;
    ptp_gptp_rate_history_cut();
    check("a cut of the rate history keeps the Syncs followed, the rate counts from the next",
          S.gptp.syncHist.n == syncs && S.gptp.syncRateN == 0 && !gm_rate_ppb(S.gptp.syncRateN, &ppb, &lastNs));
}

/* Without the exchanges for it, the rate reported is the Syncs': only those since the rate history was last cut (the
 * link delay they are corrected by changed its source): the grandmaster 200 ppb slow against us for 2 s, after 5 s
 * 200 ppb fast */
static void sync_rate_after_cut(void) {
    memset(&S, 0, sizeof(S));
    S.logging.info = true;
    S.gptp.enabled = true;
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.bmca.gmIdentity = NB_ID;
    int64_t at = 1000000000000LL, errorNs = 0;
    for (int k = 0; k < 56; ++k, at += 125000000) {
        errorNs -= 25; // our time less the grandmaster's: it runs 200 ppb fast against us
        ptp_gptp_sync_sample(at, errorNs, 0, at, 0);
    }
    ptp_gptp_rate_history_cut();
    for (int k = 0; k < 17; ++k, at += 125000000) {
        errorNs += 25; // 200 ppb slow
        ptp_gptp_sync_sample(at, errorNs, 0, at, 0);
    }
    ptp_gptp_new_time_base();
    double got = S.gptp.ownInfo.scaledLastGmFreqChange, expected = TWO_POW_41 * (1 / (1 - 200e-9) - 1);
    printf("Syncs since the cut: got=%.0f expected=%.0f (rate from %s)\n", got, expected, logged("(rate from "));
    check("the Syncs since the rate history was cut tell the rate",
          strcmp(logged("(rate from "), "Sync") == 0 && fabs(got - expected) <= 0.01 * fabs(expected));
}

/* A Pdelay_Resp received before our clock stepped (or the servo reset, or the role changed), its exchange completed
 * after: what the tuning had added to our time at its t4 no longer holds, the exchange is not kept */
static void ingress_across_clear(void) {
    TimestampI t3, t4;
    memset(&S, 0, sizeof(S));
    S.gptp.enabled = true;
    S.gptp.computeNrr = true;
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.pdelay.responder = NB_ID;
    S.gptp.pdelay.responderPort = 1;
    nsToTsI(&t3, 5000000000000LL);
    nsToTsI(&t4, 1000000000000LL);
    ptp_gptp_takeover_response_ingress(&t4);
    ptp_gptp_takeover_rate_point(&t3, 0.0, &t4);
    check("an exchange completed is kept", S.gptp.pdelay.takeoverPtsN == 1);
    nsToTsI(&t3, 5001000000000LL);
    nsToTsI(&t4, 1001000000000LL);
    ptp_gptp_takeover_response_ingress(&t4);
    ptp_gptp_sync_history_clear();
    ptp_gptp_takeover_rate_point(&t3, 0.0, &t4);
    check("an exchange whose Pdelay_Resp came before a clear is not kept", S.gptp.pdelay.takeoverPtsN == 0);
}

// a message interval request with flags (computeNeighborRateRatio 0x01, computeNeighborPropDelay 0x02)
static void interval_request(uint8_t flags) {
    RawPtpMessage m;
    PtpHeader h;
    memset(&m, 0, sizeof(m));
    memset(&h, 0, sizeof(h));
    uint8_t *tlv = m.data + PTP_HEADER_LENGTH + PTP_PORT_ID_LENGTH;
    memset(m.data + PTP_HEADER_LENGTH, 0xff, PTP_PORT_ID_LENGTH); // every port
    tlv[1] = PTP_TLV_ORGANIZATION_EXTENSION;
    tlv[3] = 12;
    tlv[5] = 0x80, tlv[6] = 0xc2; // IEEE 802.1
    tlv[9] = 2;                   // the message interval request
    tlv[10] = tlv[11] = tlv[12] = 127; // the intervals as they are
    tlv[13] = flags;
    m.size = h.messageLength = PTP_HEADER_LENGTH + PTP_PORT_ID_LENGTH + 16;
    ptp_gptp_signaling_rx(&m, &h);
}

/* The neighbour's rate computed no longer, or again, as a message interval request asks: the exchanges kept and the
 * Syncs counted for the rate start over, the Syncs followed stay for lastGmPhaseChange */
static void signaling_cuts(void) {
    memset(&S, 0, sizeof(S));
    S.gptp.enabled = true;
    S.gptp.computeNrr = true;
    S.hwoptions.clockIdentity = OWN_ID;
    S.gptp.pdelay.takeoverPtsN = 5;
    S.gptp.syncHist.n = S.gptp.syncRateN = 40;
    interval_request(0x03);
    check("an interval request that keeps the neighbour's rate computed cuts nothing",
          S.gptp.pdelay.takeoverPtsN == 5 && S.gptp.syncRateN == 40 && S.gptp.signalingRx == 1);
    interval_request(0x02);
    check("an interval request that stops the neighbour's rate cuts the rate history",
          !S.gptp.computeNrr && S.gptp.pdelay.takeoverPtsN == 0 && S.gptp.syncRateN == 0 && S.gptp.syncHist.n == 40);
    S.gptp.pdelay.takeoverPtsN = 2;
    S.gptp.syncRateN = 16;
    interval_request(0x03);
    check("an interval request that computes the neighbour's rate again cuts the rate history",
          S.gptp.computeNrr && S.gptp.pdelay.takeoverPtsN == 0 && S.gptp.syncRateN == 0 && S.gptp.syncHist.n == 40);
}

// the request interval in nanoseconds, exact: 2^-7 s is 7 812 500 ns, not the 7 812 us of the interval in microseconds
static void interval_ns(void) {
    check("interval: 2^-7 s is 7812500 ns", ptp_gptp_log_to_ns(-7) == 7812500);
    check("interval: 2^0 s is 1000000000 ns", ptp_gptp_log_to_ns(0) == 1000000000);
    check("interval: 2^8 s is 256000000000 ns", ptp_gptp_log_to_ns(8) == 256000000000ll);
    check("interval: below 2^-7 s and above 2^8 s clamped as in ticks",
          ptp_gptp_log_to_ns(-128) == 7812500 && ptp_gptp_log_to_ns(127) == 256000000000ll);

    bool same = true;
    for (int l = -6; l <= 8; l++) {
        same = same && (ptp_gptp_log_to_ns((int8_t)l) == (int64_t)ptp_gptp_log_to_us((int8_t)l) * 1000);
    }
    check("interval: from 2^-6 s up, the interval in microseconds times 1000", same);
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

    // our time base as grandmaster untuned (0: just started), or at a tuning kept from an earlier takeover; measured
    // while grandmaster and kept
    pd_case("Pdelay 0 ppb, untuned", 0, 0, 0);
    pd_case("Pdelay +2 ppb, untuned", 2, 0, 0);
    pd_case("Pdelay -5 ppb, untuned", -5, 0, 0);
    pd_case("Pdelay +15 ppb, untuned", 15, 0, 0);
    pd_case("Pdelay 0 ppb, tuned", 0, 20000.5, 0);
    pd_case("Pdelay +2 ppb, tuned", 2, 20000.5, 0);
    pd_case("Pdelay -5 ppb, tuned", -5, -9991.25, 0);
    pd_case("Pdelay +15 ppb, tuned", 15, -9991.25, 0);
    pd_case("Pdelay +15 ppb, tuned, the grandmaster 10 ppm from the neighbour", 15, 20000.5, 10000);
    pd_case("Pdelay -9.835 ppm (a bench takeover)", -9835.4, 163, 10000);
    pd_kept();
    pd_fallbacks();
    pd_source_checks();
    pd_reference_timeline();
    pd_consecutive();
    pd_exact_zero();
    phase_kept_across_cuts();
    ingress_across_clear();
    signaling_cuts();
    sync_rate_after_cut();
    interval_ns();
    return failures != 0;
}
