/**
 ******************************************************************************
 * @file    gptp_settings.h
 * @copyright Kebag-Logic, 2026
 * @brief   Settings of the IEEE 802.1AS (gPTP) layer and of the reverse sync.
 *
 * Callable from any thread: a setter stores the value and has the core apply
 * it in its own context. The settings survive a core reset.
 ******************************************************************************
 */

#ifndef FLEXPTP_GPTP_SETTINGS_H_
#define FLEXPTP_GPTP_SETTINGS_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Set neighborPropDelayThresh: asCapable needs a link delay at most this.
 *
 * @param ns threshold in nanoseconds
 */
void ptp_gptp_set_neighbor_prop_delay_thresh(int64_t ns);

/**
 * @return neighborPropDelayThresh in nanoseconds
 */
int64_t ptp_gptp_get_neighbor_prop_delay_thresh(void);

/**
 * Set the lowest link delay that keeps asCapable: the filtered meanLinkDelay
 * (the median of the latest exchanges) must be at least this, as it must be at
 * most neighborPropDelayThresh. The value used and published stays signed.
 *
 * A link delay below zero is a timestamp error, not a cable. Milan v1.2
 * 4.2.6.2.7 asks that one down to -80 ns not clear asCapable; a value far
 * below that is not a measurement to synchronize by. The default,
 * PTP_GPTP_NEIGHBOR_PROP_DELAY_FLOOR_NS (-150 ns), keeps that tolerance with
 * a margin.
 *
 * Each crossing of the floor is logged once, in either direction; a reset of
 * the requester (link down, ptp reset) starts again from "not below", without
 * a line.
 *
 * @param ns floor in nanoseconds (signed)
 */
void ptp_gptp_set_neighbor_prop_delay_floor(int64_t ns);

/**
 * @return the link delay floor in nanoseconds
 */
int64_t ptp_gptp_get_neighbor_prop_delay_floor(void);

/**
 * Set allowedLostResponses: consecutive unanswered Pdelay_Req tolerated
 * before asCapable drops.
 *
 * @param n number of requests
 */
void ptp_gptp_set_allowed_lost_responses(uint16_t n);

/**
 * @return allowedLostResponses
 */
uint16_t ptp_gptp_get_allowed_lost_responses(void);

/**
 * Allow or forbid the grandmaster role. The build must allow master
 * operation (PTP_ENABLE_MASTER_OPERATION), and the profile must not be
 * slave-only, for the role to be taken.
 *
 * @param en true to allow it
 */
void ptp_gptp_set_gm_capable(bool en);

/**
 * @return true if the grandmaster role is allowed
 */
bool ptp_gptp_get_gm_capable(void);

/**
 * Set the minorVersionPTP of every message sent: 1, as IEEE 802.1AS-2020 10.6.2.2.3 asks (the default), or 0, for a
 * profile built on IEEE 802.1AS-2011, where that nibble is reserved and sent as 0 (10.5.1, 11.4.1, Table 10-4),
 * as Milan v1.2 4.2.6 is. Receivers of either edition ignore it. With 0 the Sync, Follow_Up and peer delay messages
 * also carry ptpTimescale, as 802.1AS-2011 has it (ptp_gptp_timescale_flag()).
 *
 * @param minor 0 or 1
 * @return false, and nothing changed, for another value
 */
bool ptp_gptp_set_minor_version(uint8_t minor);

/**
 * @return the minorVersionPTP sent
 */
uint8_t ptp_gptp_get_minor_version(void);

/**
 * Choose what a SLAVE publishes as its path trace when its master's Announce carries no path trace TLV: by
 * default nothing, the path being unknown (IEEE 802.1AS-2020 10.3.9.23 NOTE 2, 10.3.11.2.1 d)); on, the path it
 * published last, as IEEE 802.1AS-2011 10.3.10.2.1 d) copies the pathTrace only from a path trace TLV and so
 * leaves it as it was without one (Milan v1.2 4.2.6 builds on that edition).
 *
 * @param en true to keep the last path
 */
void ptp_gptp_set_path_retain(bool en);

/**
 * @return true if a master's Announce without a path trace TLV leaves the path as it was
 */
bool ptp_gptp_get_path_retain(void);

/**
 * Set the multiple-responder cease of Milan v1.2 4.2.6.2.5: once Pdelay_Resp from more than one clockIdentity
 * answered each of three successive Pdelay_Req, no Pdelay_Req is sent for this long, or until the link toggles or
 * the port is re-enabled. Milan gives 300 s. 0, the default, ceases never, as IEEE 802.1AS-2020 does not.
 *
 * @param seconds the cease, 0 for none
 */
void ptp_gptp_set_cease(uint16_t seconds);

/**
 * Select Milan requester loss handling and its bounded-response policy: a Pdelay_Resp later after its request than
 * half the request interval (and than 15 ms) counts as lost. The half interval is not from a clause, and is
 * stricter than Milan v1.2 4.2.6.2.6 recommends (gptp_pdelay.c).
 */
void ptp_gptp_set_pdelay_2011(bool enabled);

/** Return whether the Milan requester policy is selected. */
bool ptp_gptp_get_pdelay_2011(void);

/**
 * @return the multiple-responder cease (s), 0 for none
 */
uint16_t ptp_gptp_get_cease(void);

/**
 * Turn reverse sync (reverseSyncEnabled) on or off.
 *
 * @param en true to turn it on
 */
void ptp_rsync_enable(bool en);

/**
 * @return true if reverse sync is on
 */
bool ptp_rsync_is_enabled(void);

/**
 * Set reverseSyncDomain. It must differ from the measured domain.
 *
 * @param domain domainNumber of the reverse Sync/Follow_Up
 * @return false (and no change) if it is the measured domain
 */
bool ptp_rsync_set_domain(uint8_t domain);

/**
 * @return reverseSyncDomain
 */
uint8_t ptp_rsync_get_domain(void);

/**
 * Set reverseSyncRate: the interval as a percentage of the incoming Sync
 * interval, and drop any fixed interval.
 *
 * @param pct percentage, 10 to 1000
 */
void ptp_rsync_set_rate_pct(uint16_t pct);

/**
 * @return reverseSyncRate as a percentage
 */
uint16_t ptp_rsync_get_rate_pct(void);

/**
 * Set a fixed interval instead of reverseSyncRate.
 *
 * @param ms interval in milliseconds, 0 to use reverseSyncRate again
 */
void ptp_rsync_set_interval_ms(uint32_t ms);

/**
 * @return the fixed interval in milliseconds, 0 if reverseSyncRate applies
 */
uint32_t ptp_rsync_get_interval_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* FLEXPTP_GPTP_SETTINGS_H_ */
