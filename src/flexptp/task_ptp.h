/**
  ******************************************************************************
  * @file    task_ptp.h
  * @copyright András Wiesner, 2019-\showdate "%Y"
  * @brief   The entry point of the whole PTP-implementation. Calling
  * reg_task_ptp() initializes the PTP-engine, invoking unreg_task_ptp()
  * shuts it down.
  ******************************************************************************
  */

#ifndef TASK_PTP_H_
#define TASK_PTP_H_

#include <stdint.h>
#include <stdbool.h>

#include "event.h"
#include "ptp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start the heartbeat timer.
 */
void ptp_start_heartbeat_tmr();

/**
 * Stop the heartbeat timer.
 */
void ptp_stop_heartbeat_tmr();

/**
 * Register PTP task.
 * 
 * @return initialization successful
 */
bool reg_task_ptp();

/**
 * Unreg PTP task.
 */
void unreg_task_ptp();

/**
 * Is the PTP task operating?
 */
bool is_flexPTP_operating();

/**
 * Enqueue PTP message.
 * 
 * @param pPayload message payload
 * @param len message length
 * @param ts_sec reception timestamp seconds part
 * @param ts_ns reception timestamp nanoseconds part
 * @param tp transport protocol (L2/L4)
 */
void ptp_receive_enqueue(const void *pPayload, uint32_t len, uint32_t ts_sec, uint32_t ts_ns, int tp);

/**
 * Enqueue PTP message, from a driver that knows which time scale its
 * timestamp is on. ptp_receive_enqueue() takes it to be the present one.
 *
 * @param pPayload message payload
 * @param len message length
 * @param ts_sec reception timestamp seconds part
 * @param ts_ns reception timestamp nanoseconds part
 * @param tp transport protocol (L2/L4)
 * @param clockSteps ptp_clock_steps() no later than the timestamp was taken, or a count already past if a step may
 * have come since
 */
void ptp_receive_enqueue_steps(const void *pPayload, uint32_t len, uint32_t ts_sec, uint32_t ts_ns, int tp,
                               uint32_t clockSteps);

/**
 * Put a PTP message into the transmit queue.
 * 
 * @param pMsg pointer to raw PTP message. Can be discarded after the function has returned.
 * @return successful insertion
 */
bool ptp_transmit_enqueue(const RawPtpMessage * pMsg);

/**
 * Transmit timestamp callback handler.
 * 
 * @param tag unique message tag
 * @param seconds transmit timestamp seconds part
 * @param nanoseconds transmit timestamp nanoseconds part
 */
void ptp_transmit_timestamp_cb(uint32_t uid, uint32_t seconds, uint32_t nanoseconds);

/**
 * Report that the transmit timestamp of a message will never arrive: the
 * Network Stack Driver gave up waiting for it, or the transmission failed.
 * The message is released without its transmit callback, and the loss is
 * counted. Callable from any thread.
 *
 * @param uid UID of the message
 */
void ptp_transmit_timestamp_lost(uint32_t uid);

/**
 * Report that a message was not sent: the network stack refused it, and it
 * never left. Otherwise as ptp_transmit_timestamp_lost(), which a driver that
 * cannot tell the two apart reports instead.
 *
 * @param uid UID of the message
 */
void ptp_transmit_unsent(uint32_t uid);

/**
 * Start, restart or stop the auxiliary timer. While it runs, a
 * PTP_CEV_AUX_TIMER core event arrives once every period. On a platform
 * without a timer of its own, the period is rounded to whole heartbeat ticks.
 *
 * @param period_us period in microseconds, 0 stops the timer
 * @return true if the timer now runs (or has stopped, for 0) as asked
 */
bool ptp_aux_timer_set(uint32_t period_us);

/**
 * The monotonic clock: never set, never stepped (but slewed with the system
 * clock's frequency correction). On a platform without one, the heartbeat
 * ticks counted. Called by the PTP task only.
 *
 * @return the time in nanoseconds
 */
int64_t ptp_monotonic_ns(void);

/**
 * Have a PTP_CEV_PDELAY_TIMER core event arrive once, at a time of
 * ptp_monotonic_ns(); a later call replaces the time. Called by the PTP task
 * only. On a platform without a timer of its own, none arrives: the heartbeat
 * ticks are the only wakes.
 *
 * @param at_ns when, in nanoseconds of ptp_monotonic_ns()
 * @return true if the event will arrive
 */
bool ptp_pdelay_timer_set(int64_t at_ns);

/**
 * Read transmit timestamp and release message buffer area.
 * 
 * @param tag unique message tag
 * @param pTs pointer to a TimestampI object
 * 
 * @return successful timestamp fetch
 */
bool ptp_read_and_clear_transmit_timestamp(uint32_t tag, TimestampI * pTs);

/**
 * Post an event.
 * 
 * @param event pointer to a filled event object
 * @return successful posting
 */
bool ptp_event_enqueue(const PtpCoreEvent * event);

#ifdef FLEXPTP_OSLESS
/**
 * Provide the flexPTP with periodic ticks of PTP_HEARTBEAT_TICK_US intervals.
 * This function is only exposed if operating in FLEXPTP_OSLESS mode!
 * 
 * Call this function at PTP_HEARTBEAT_TICK_US intervals if operating in FLEXPTP_OSLESS
 * mode, otherwise flexPTP manages it.
 */
void ptp_heartbeat_tmr_cb();

/**
 * flexPTP's main loop.
 * This function is only exposed if operating in FLEXPTP_OSLESS mode!
 * 
 * Call this function periodically to advance internal processing if operating in
 * FLEXPTP_OSLESS mode, otherwise the library internally manages it.
 */
void task_ptp();
#endif

#ifdef __cplusplus
}
#endif

#endif // TASK_PTP_H_
