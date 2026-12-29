/**
 ******************************************************************************
 * @file    nsd_linux_steps.h
 * @copyright Kebag-Logic, 2026
 * @brief   The count of the clock's steps (clock_steps.h) a received message's
 * timestamp belongs to, for the Linux Network Stack Driver.
 *
 * The hardware stamps a message before the driver reads it. A step in between
 * leaves the timestamp on the time scale before the step.
 *
 * Pure logic, on CLOCK_MONOTONIC times: no clock is read here.
 ******************************************************************************
 */

#ifndef FLEXPTP_LINUX_NSD_LINUX_STEPS_H
#define FLEXPTP_LINUX_NSD_LINUX_STEPS_H

#include <stdint.h>

/**
 * The kernel's software timestamp comes after the hardware's: by the interrupt
 * and the wait for the network thread. Longer than both on a busy system. A
 * margin too long only costs an answer, just after a step.
 */
#define STEPS_KERNEL_DELAY_NS (10000000)

#define STEPS_OLDEST_NS (1000000000) ///< taken as the age of a message whose age is not known

/**
 * The count to keep with a message's hardware timestamp.
 *
 * @param steps the count, read before the other two
 * @param last_step_ns when the last step was done
 * @param kernel_ns when the kernel stamped the message
 * @return steps, or a count already past if a step may have come after the hardware's timestamp
 */
static inline uint32_t steps_at_receipt(uint32_t steps, int64_t last_step_ns, int64_t kernel_ns) {
    return (last_step_ns >= kernel_ns - STEPS_KERNEL_DELAY_NS) ? steps - 1 : steps;
}

#endif // FLEXPTP_LINUX_NSD_LINUX_STEPS_H
