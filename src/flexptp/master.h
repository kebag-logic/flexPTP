/**
  ******************************************************************************
  * @file    master.h
  * @copyright András Wiesner, 2025-\showdate "%Y"
  * @brief   This module implements the master clock functionality.
  ******************************************************************************
  */

#ifndef FLEXPTP_MASTER
#define FLEXPTP_MASTER

#include "ptp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialize the Master module.
 */
void ptp_master_init();

/**
 * Destroy th eMaster module.
 */
void ptp_master_destroy();

/**
 * Reset the Master module.
 */
void ptp_master_reset();

/**
 * Pass ticks to the Master module.
 */
void ptp_master_tick();

/**
 * Recompute the Sync and Announce schedule from the current intervals (in
 * 802.1AS, after a message interval request moved them).
 */
void ptp_master_update_intervals();

/**
 * Enable the master module.
 */
void ptp_master_enable();

/**
 * Disable the master module.
 */
void ptp_master_disable();

/**
 * Send an Announce now, as a MasterPort does on new information (IEEE 802.1AS-2011 Figure 10-15), if the periodic
 * Announce may go (asCapable, not stopped by a message interval request); the next periodic one follows one announce
 * interval later.
 */
void ptp_master_announce_now();


// -------------

/**
 * Process a message by the master module.
 * 
 * @param pRawMsg Pointer to the raw PTP message.
 * @param pHeader Pointer to the extracted PTP message header.
 */
void ptp_master_process_message(RawPtpMessage *pRawMsg, PtpHeader *pHeader);

/**
 * Render a PTP Sync message based on header data.
 * @param pData pointer to target the PTP message
 * @param pHeader pointer to a filled-out PtpHeader object
 */
void ptp_construct_binary_sync(void * pData, const PtpHeader * pHeader); // create Sync message

#ifdef __cplusplus
}
#endif

#endif /* FLEXPTP_MASTER */
