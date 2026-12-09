// SPDX-License-Identifier: MIT
#include <flexptp/servo/kalman_filter.h>
#include <math.h>
#include <stdio.h>

/* Model the first corrected Sync and the warm oscillator settling at 8 Hz.
 * The PHC integrates the cumulative frequency adjustment between Syncs. */
static int startup(double sign)
{
    PtpServoAuxInput sync = {.measSyncPeriodNs = 125000000};
    double phase = sign * 3000, adjustment = 0, filtered = 10000;
    unsigned first = 0, losses = 0;
    int was_locked = 0;
    kalman_filter_reset();
    for (unsigned i = 1; i <= 320; i++) {
        double seconds = i / 8.0;
        double drift = sign * (600 + 200 * (1 - exp(-seconds / 6)));
        double correction = kalman_filter_run((int32_t)llround(phase), &sync);
        if (!isfinite(correction)) return 1;
        filtered += (1 - exp(-2 * M_PI * .1 / 8)) * (phase - filtered);
        int locked = fabs(filtered) < 100;
        if (locked && !first) first = i;
        if (was_locked && !locked) losses++;
        adjustment += correction;
        phase += .125 * (drift + adjustment);
        was_locked = locked;
    }
    printf("initial phase %+.0f ns, first lock Sync %u, losses %u\n",
           sign * 3000, first, losses);
    return !first || losses || !was_locked;
}

int main(void)
{
    kalman_filter_init();
    int positive = startup(1);
    int negative = startup(-1);
    return positive || negative;
}
