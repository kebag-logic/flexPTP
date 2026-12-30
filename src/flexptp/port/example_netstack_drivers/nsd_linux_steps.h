/**
 ******************************************************************************
 * @file    nsd_linux_steps.h
 * @copyright Kebag-Logic, 2026
 * @brief   Which side of a step of the clock a received message's hardware
 * timestamp is from, for the Linux Network Stack Driver.
 *
 * The hardware stamps a message before the driver reads it. A step in between
 * leaves the timestamp on the time scale before the step, and nothing in the
 * message tells. The clock's own reading just before and just after each step
 * does: a timestamp from before it is not above the first, one from after it
 * not below the second.
 *
 * After a step back both can hold. The timestamp then counts as new only if
 * the message would otherwise be older than STEPS_OLDEST_NS.
 *
 * Pure logic: no clock is read here. One thread adds steps at a time, as the
 * count of clock_steps.h is odd. A reader checks that count before and after.
 ******************************************************************************
 */

#ifndef FLEXPTP_LINUX_NSD_LINUX_STEPS_H
#define FLEXPTP_LINUX_NSD_LINUX_STEPS_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

/**
 * No message is taken to wait longer than this for the driver: an assumed
 * bound, not a measured one. A neighbour asks once a second, and does not use
 * an answer that comes after its next request.
 *
 * It is also the longest time after a step back in which good timestamps are
 * refused. A neighbour that asks 8 times a second loses 8 answers at most, of
 * the 9 it allows; one that asks faster can lose more than that.
 */
#define STEPS_OLDEST_NS (1000000000)

#define STEPS_KEPT (8) ///< more steps than this within STEPS_OLDEST_NS: no timestamp is trusted

/// The last steps of the clock. All zero: none yet.
typedef struct {
    struct {
        _Atomic int64_t doneNs;   ///< when it was done [CLOCK_MONOTONIC]
        _Atomic int64_t beforeNs; ///< no timestamp from before the step is above this
        _Atomic int64_t afterNs;  ///< one from after it and below this is taken as from before
    } s[STEPS_KEPT];
    _Atomic uint32_t n; ///< steps ever
} LinuxSteps;

static inline void steps_add(LinuxSteps *p, int64_t done_ns, int64_t before_ns, int64_t after_ns) {
    uint32_t i = p->n % STEPS_KEPT;

    p->s[i].doneNs = done_ns;
    p->s[i].beforeNs = before_ns;
    p->s[i].afterNs = after_ns;
    p->n++;
}

/**
 * Whether a hardware timestamp is surely from after the last step.
 *
 * @param p the steps
 * @param ts_ns the timestamp
 * @param now_ns the time now, the message being read [CLOCK_MONOTONIC]
 */
static inline bool steps_none_since(const LinuxSteps *p, int64_t ts_ns, int64_t now_ns) {
    uint32_t n = p->n;

    for (uint32_t k = 1; k <= n; k++) {
        if (k > STEPS_KEPT) {
            return false;
        }

        uint32_t i = (n - k) % STEPS_KEPT;
        int64_t since = now_ns - p->s[i].doneNs;

        // the message is not that old: neither this step nor one before it came after its timestamp
        if (since > STEPS_OLDEST_NS) {
            break;
        }

        if ((k == 1) && (ts_ns < p->s[i].afterNs)) {
            return false;
        }

        // it could be from before this step, if the message is not too old for it
        if ((ts_ns <= p->s[i].beforeNs) && (p->s[i].beforeNs - ts_ns <= STEPS_OLDEST_NS - since)) {
            return false;
        }
    }

    return true;
}

#endif // FLEXPTP_LINUX_NSD_LINUX_STEPS_H
