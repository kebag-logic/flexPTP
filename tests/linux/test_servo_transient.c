// SPDX-License-Identifier: MIT
#include <flexptp/servo/kalman_filter.h>
#include <math.h>
#include <stdio.h>

// A 125 ms Sync on a PHC whose free-running rate slews as load comes and
// goes. Offset and oscillator rate are independent of the servo under test.
static int run(double sign)
{
    PtpServoAuxInput sync = {.measSyncPeriodNs = 125000000};
    double phase = 0, correction = 0, filtered = 0, worst = 0;
    kalman_filter_reset();
    for (unsigned i = 0; i < 1600; i++) {
        double seconds = i / 8.0;
        double drift = fmin(20, fmax(0, seconds - 40)) -
                       fmin(20, fmax(0, seconds - 110));
        double tuning = kalman_filter_run((int32_t)llround(phase), &sync);
        if (!isfinite(tuning)) return 1;
        filtered += (1 - exp(-2 * M_PI * .1 / 8)) * (phase - filtered);
        worst = fmax(worst, fabs(filtered));
        correction += tuning;
        phase += .125 * (sign * 10 * drift + correction);
    }
    printf("rate slope %+.0f ppb/s peak filtered error %.2f ns\n", sign*10, worst);
    return worst >= 100;
}

int main(void)
{
    kalman_filter_init();
    int rising = run(1);
    int falling = run(-1);
    return rising || falling;
}
