/* (C) Kebag-Logic, 2026 */

#include "clock_steps.h"

#include <stdatomic.h>

static _Atomic uint32_t sSteps;

void ptp_clock_step_count(void) {
    atomic_fetch_add(&sSteps, 1);
}

uint32_t ptp_clock_steps(void) {
    return atomic_load(&sSteps);
}
