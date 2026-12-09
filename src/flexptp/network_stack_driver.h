/**
  ******************************************************************************
  * @file    network_stack_driver.h
  * @copyright András Wiesner, 2025-\showdate "%Y"
  * @brief   This file is a header for the employed Network Stack Driver (NSD).
  * A NSD must define ALL four functions listed below.
  ******************************************************************************
  */

#ifndef FLEXPTP_NETWORK_STACK_DRIVER
#define FLEXPTP_NETWORK_STACK_DRIVER

#include <stdbool.h>

#include "ptp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
* @brief Network Stack Driver initialization object
*/
typedef struct {
  PtpTransportType tp; ///< Transport Type
  PtpDelayMechanism dm; ///< Delay Mechanism
  uint8_t primary_p2p_8023_dest[6]; ///< Destination address for primary P2P messages over Ethernet
  uint8_t pdelay_p2p_8023_dest[6];  ///< Destination address for PDel* P2P messages over Ethernet
} NsdInitSettings;

/**
 * Initialize or reinitialize the Network Stack Driver.
 * 
 * @param init NSD initialization settings
 */
void ptp_nsd_init(const NsdInitSettings * init);

/**
 * Fetch the Ethernet network interface hardware address.
 * 
 * @param hwa pointer to a 6-byte array where the hardware address is going to be stored to
 */
void ptp_nsd_get_interface_address(uint8_t * hwa);

/**
 * Transmit a PTP message.
 * 
 * @param pMsg pointer to a RawPtpMessage
 * @param uid UID of the message
 */
void ptp_nsd_transmit_msg(RawPtpMessage *pMsg, uint32_t uid);

/**
 * Join or leave IGMP groups associated with the current PTP profile.
 */
void ptp_nsd_igmp_join_leave(bool join);

/**
 * Report a change of the link state (carrier) to the core. Implemented by the
 * core, called by a Network Stack Driver that can observe the link; from any
 * thread.
 *
 * A driver that cannot observe the link never calls it, and the core assumes
 * the link is up.
 *
 * @param up true if the link is up
 */
void ptp_nsd_link_state_changed(bool up);

/**
 * Report a change of the link state, and the speed the link came up at, to
 * the core: ptp_nsd_link_state_changed() for a driver that can also read the
 * link's speed. The core then uses that speed's latencies
 * (ptp_set_speed_latency()). From any thread.
 *
 * @param up true if the link is up
 * @param speed_mbps the link's speed in Mb/s when up, 0 if not known
 */
void ptp_nsd_link_changed(bool up, uint32_t speed_mbps);

#ifdef __cplusplus
}
#endif

#endif /* FLEXPTP_NETWORK_STACK_DRIVER */
