/**
 ******************************************************************************
 * @file    clock_steps.h
 * @copyright Kebag-Logic, 2026
 * @brief   A count of the clock's steps: whether two of its timestamps are on
 * the same time scale.
 *
 * The platform calls ptp_clock_step_count() twice around each step. The count
 * is odd while a step is in progress. Two timestamps can be subtracted if
 * ptp_clock_not_stepped() says so of the count read before the first was taken
 * and the one that goes with the second.
 ******************************************************************************
 */

#ifndef FLEXPTP_CLOCK_STEPS_H_
#define FLEXPTP_CLOCK_STEPS_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Count a step of the clock: once as it begins, once when it is done. From
 * any thread, but one step at a time: two that overlap would make the count
 * even. A change of the clock's frequency is no step.
 */
void ptp_clock_step_count(void);

/**
 * The count now. Only good for comparing: it wraps.
 */
uint32_t ptp_clock_steps(void);

/**
 * The count to keep with a timestamp a step may have come after: odd, so that
 * it goes with no other.
 */
static inline uint32_t ptp_clock_steps_unknown(uint32_t steps) {
    return steps | 1u;
}

/**
 * Whether the clock was left alone between two counts. Never from an odd one:
 * whether the clock had moved yet is not known.
 */
static inline bool ptp_clock_not_stepped(uint32_t from, uint32_t to) {
    return (from == to) && ((from & 1u) == 0);
}

#ifdef __cplusplus
}
#endif

#endif /* FLEXPTP_CLOCK_STEPS_H_ */
