/**
 ******************************************************************************
 * @file    flexptp_options.h
 * @copyright Kebag-Logic, 2026
 * @brief   flexPTP build options for flexptpd, the Linux daemon: the PHC and
 * hardware timestamps of the Linux network stack driver (or its virtual
 * clock), the Kalman servo, the CLI, and the defaults of an IEEE 802.1AS end
 * station.
 ******************************************************************************
 */

#ifndef FLEXPTP_OPTIONS_H
#define FLEXPTP_OPTIONS_H

// ---- platform ----

#define FLEXPTP_LINUX
#define PTP_HLT_INTERFACE

// the heartbeat: exactly 1/32 s, so that every gPTP interval from 125 ms up is a whole number of ticks
// (src/flexptp/ptp_defs.h, PTP_HEARTBEAT_TICK_US); the POSIX timer takes nanoseconds
#define PTP_HEARTBEAT_TICK_US (31250)

// ---- messages: an Announce with a path trace of 63 entries (64 + 4 + 8 x 63 octets), so that the 62
// the BMCA keeps arrive whole and the status block is layout 3 (63 entries; gptp_status.h) ----

#define MAX_PTP_MSG_SIZE (572)

// ---- printing: coloured on a terminal only (flexptpd_print.h) ----

#include <stdio.h>

int flexptpd_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#define MSG(...) flexptpd_printf(__VA_ARGS__)

#define CLILOG(en, ...)                  \
    {                                    \
        if (en)                          \
            flexptpd_printf(__VA_ARGS__); \
    }

#define FLEXPTP_SNPRINTF(...) snprintf(__VA_ARGS__)

// ---- hardware clock: the PHC behind the interface ----

#include <stdlib.h>

#include <flexptp/port/example_netstack_drivers/nsd_linux.h>

extern char ptp_if_name[];

#define PTP_HW_INIT()                      \
    if (!linux_nsd_preinit(ptp_if_name)) { \
        exit(1);                           \
    }

#define PTP_SET_CLOCK(s, ns) linux_set_time((s), (ns))
#define PTP_SET_CLOCK_TELLS // true if the clock was set
#define PTP_STEP_CLOCK_NS(delta) linux_step_time(delta) // true if the clock was stepped
#define PTP_SET_TUNING(tuning_ppb) linux_adjust_clock(tuning_ppb)
#define PTP_HW_GET_TIME(pt) linux_get_time(pt)

// ---- servo ----

#include <flexptp/servo/kalman_filter.h>

#define PTP_SERVO_INIT() kalman_filter_init()
#define PTP_SERVO_DEINIT() kalman_filter_deinit()
#define PTP_SERVO_RESET() kalman_filter_reset()
#define PTP_SERVO_RUN(d, pscd) kalman_filter_run(d, pscd)

// ---- CLI: the core registers its commands with flexptpd's ----

#include <cli/cli.h>

#define CLI_REG_CMD(cmd_hintline, n_cmd, n_min_arg, cb) cli_register_command(cmd_hintline, n_cmd, n_min_arg, cb)

// ---- clock dataset: an 802.1AS end station that may become grandmaster ----

#define PTP_ENABLE_MASTER_OPERATION (1)

#define PTP_CLOCK_PRIORITY1 (248)
#define PTP_CLOCK_PRIORITY2 (248)
#define PTP_BEST_CLOCK_CLASS (PTP_CC_DEFAULT)
#define PTP_WORST_ACCURACY (PTP_CA_UNKNOWN)
#define PTP_TIME_SOURCE (PTP_TSRC_INTERNAL_OSCILLATOR)

// ---- user events ----

#include <flexptp/event.h>

extern void flexptpd_user_event_cb(PtpUserEventCode uev);

#define PTP_USER_EVENT_CALLBACK flexptpd_user_event_cb

#endif // FLEXPTP_OPTIONS_H
