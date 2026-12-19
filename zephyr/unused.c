/*
 * Parts of the core a bridge does not use: the reverse sync, the status
 * snapshot and the timers of flexPTP's own task.
 */

#include "gptp.h"
#include "task_ptp.h"

void ptp_gptp_rsync_update(void) {
}

void ptp_gptp_rsync_send(void) {
}

void ptp_gptp_publish_status(void) {
}

void ptp_start_heartbeat_tmr(void) {
}

void ptp_stop_heartbeat_tmr(void) {
}

/* Transmit timestamps come with the transmission. */
bool ptp_read_and_clear_transmit_timestamp(uint32_t tag, TimestampI *pTs) {
    (void)tag;
    (void)pTs;

    return false;
}
