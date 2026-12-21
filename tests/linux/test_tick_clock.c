// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_tick_clock.c - the monotonic clock of a platform without one (task_ptp.c built FLEXPTP_OSLESS): the heartbeat
// ticks counted. The core's count is 32 bits and wraps (after 4.2 years at 31 ms a tick); the clock must not, or the
// Pdelay_Req interval, which it times, would end after the largest time the count can give and no request would go.

#include <inttypes.h>
#include <stdio.h>

#include "flexptp/ptp_defs.h"
#include "flexptp/task_ptp.h"

static int failures = 0;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        char what_[200];                                              \
        snprintf(what_, sizeof(what_), __VA_ARGS__);                  \
        if (cond) {                                                   \
            printf("[PASS] %s\n", what_);                             \
        } else {                                                      \
            printf("[FAIL] %s (%s:%d)\n", what_, __FILE__, __LINE__); \
            failures++;                                               \
        }                                                             \
    } while (0)

// the core's tick count (ptp_core.c)
static uint32_t sTick;

uint32_t ptp_get_tick() {
    return sTick;
}

int main(void) {
    const int64_t tick_ns = (int64_t)PTP_HEARTBEAT_TICK_US * 1000;

    // read on every tick, from 10 before the wrap to 10 after
    sTick = UINT32_MAX - 10;
    int64_t before = ptp_monotonic_ns();
    bool steady = true;
    for (int i = 0; i < 20; i++) {
        sTick++;
        int64_t now = ptp_monotonic_ns();
        steady = steady && (now - before == tick_ns);
        before = now;
    }
    CHECK(steady, "tick clock: one tick (%" PRId64 " ns) a tick, through the wrap of the 32-bit count", tick_ns);

    // read once an interval: 1 s is 33 ticks of 31 ms, across the wrap
    sTick = UINT32_MAX - 10;
    before = ptp_monotonic_ns();
    sTick += 33;
    int64_t after = ptp_monotonic_ns();
    CHECK(after - before == 33 * tick_ns, "tick clock: 33 ticks across the wrap read as %" PRId64 " ns", after - before);

    printf("test_tick_clock: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
