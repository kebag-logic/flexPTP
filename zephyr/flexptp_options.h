/*
 * flexPTP options for Zephyr. The application implements the functions
 * below and the ones of task_ptp.h and network_stack_driver.h that the
 * core calls, all in one thread, with gPtpPort set to the port in hand.
 */

#ifndef FLEXPTP_OPTIONS_H
#define FLEXPTP_OPTIONS_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FLEXPTP_CUSTOM_PORT
#define FLEXPTP_PORTS CONFIG_FLEXPTP_PORTS
extern uint8_t gPtpPort;
#define PTP_PORT_ID (gPtpPort + 1)

#define PTP_HLT_INTERFACE
/* 1/32 s: every interval from 125 ms up is a whole number of ticks. */
#define PTP_HEARTBEAT_TICK_US (31250)

/* A complete Ethernet payload, including the longest path trace. */
#define MAX_PTP_MSG_SIZE (1500)
#define PTP_GPTP_PATH_TRACE_MAX PTP_GPTP_PATH_TRACE_ROOM
/* 6 s of Syncs at 8 per second, with margin. */
#define PTP_GPTP_SYNC_HISTORY (64)

/* The application logs from the user events. */
#define MSG(...)
#define CLILOG(en, ...)
#define FLEXPTP_SNPRINTF(...) snprintf(__VA_ARGS__)

void flexptp_clock_set(int64_t ns);
void flexptp_clock_step(int64_t ns);
void flexptp_clock_tune(float ppb);
int64_t flexptp_clock_get(void);

#define PTP_HW_INIT()
#define PTP_SET_CLOCK(s, ns) flexptp_clock_set((int64_t)(s) * 1000000000 + (ns))
#define PTP_STEP_CLOCK_NS(delta) flexptp_clock_step(delta)
#define PTP_SET_TUNING(tuning_ppb) flexptp_clock_tune(tuning_ppb)
/* What the clock of the switch takes (LAN9645X_PTP_RATE_MAX_PPB). */
#define PTP_TUNING_MAX_PPB (300000.0f)
/*
 * Removing an offset changes the rate of the clock, and every Follow_Up
 * passed on meanwhile carries that rate: about 80 ppm for half a millisecond.
 * Larger offsets are stepped. A long step of the switch clock lands about a
 * millisecond off, which a second, exact step then removes.
 */
#define PTP_DEFAULT_COARSE_TRIGGER_NS (500000)
#define PTP_HW_GET_TIME(pt)                                \
    {                                                      \
        int64_t now_ns = flexptp_clock_get();              \
        (pt)->sec = (uint64_t)(now_ns / 1000000000);       \
        (pt)->nanosec = (uint32_t)(now_ns % 1000000000);   \
    }

#include <flexptp/servo/kalman_filter.h>
#define PTP_SERVO_INIT() kalman_filter_init()
#define PTP_SERVO_DEINIT() kalman_filter_deinit()
#define PTP_SERVO_RESET() kalman_filter_reset()
#define PTP_SERVO_RUN(d, pscd) kalman_filter_run(d, pscd)

#define PTP_ENABLE_MASTER_OPERATION (1)
#define PTP_CLOCK_PRIORITY1 (246)
#define PTP_CLOCK_PRIORITY2 (247)

#endif /* FLEXPTP_OPTIONS_H */
