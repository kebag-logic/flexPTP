/**
 ******************************************************************************
 * @file    ptp_types.h
 * @copyright András Wiesner, 2019-\showdate "%Y"
 * @brief   This module defines the fundamental PTP message and state machine
 * type, flags, bitfields and the PTP engine's internal state types.
 ******************************************************************************
 */

#ifndef FLEXPTP_PTP_TYPES_H_
#define FLEXPTP_PTP_TYPES_H_

#include <stdbool.h>
#include <stdint.h>

#include "event.h"
#include "ptp_defs.h"
#include "timeutils.h"

#include "ptp_sync_cycle_data.h"

#include <flexptp_options.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef FLEXPTP_FREERTOS
typedef TimerHandle_t TimerType;
#elif defined(FLEXPTP_CMSIS_OS2)
typedef osTimerId_t TimerType;
#endif

/**
 * @brief PTP packet type enumeration.
 */
typedef enum PTPMessageType {
    PTP_MT_Sync = 0,                   ///< Sync
    PTP_MT_Delay_Req = 1,              ///< Delay Request
    PTP_MT_PDelay_Req = 2,             ///< Peer Delay Request
    PTP_MT_PDelay_Resp = 3,            ///< Peer Delay Response
    PTP_MT_Follow_Up = 8,              ///< Follow Up
    PTP_MT_Delay_Resp = 9,             ///< Delay Response
    PTP_MT_PDelay_Resp_Follow_Up = 10, ///< Peer Delay Response Follow Up
    PTP_MT_Announce = 11,              ///< Announce
    PTP_MT_Signaling = 12              ///< Signaling
} PtpMessageType;

/**
 * @brief PTP header control field values.
 */
typedef enum PTPControl {
    PTP_CON_Sync = 0,       ///< Sync
    PTP_CON_Delay_Req = 1,  ///< Delay Request
    PTP_CON_Follow_Up = 2,  ///< Follow Up
    PTP_CON_Delay_Resp = 3, ///< Delay Response
    PTP_CON_Other = 5       ///< Other
} PtpControl;

/**
 *  @brief PTP flags structure
 */
typedef struct {
    bool PTP_SECURITY;          ///< Security
    bool PTP_ProfileSpecific_2; ///< Profile Specific 2
    bool PTP_ProfileSpecific_1; ///< Profile Specific 1
    bool PTP_UNICAST;           ///< Unicast
    bool PTP_TWO_STEP;          ///< Two Step
    bool PTP_ALTERNATE_MASTER;  ///< Alternate Master
    bool FREQUENCY_TRACEABLE;   ///< Frequency Traceable
    bool TIME_TRACEABLE;        ///< Time Traceable
    bool PTP_TIMESCALE;         ///< Timescale
    bool PTP_UTC_REASONABLE;    ///< UTC Reasonable
    bool PTP_LI_59;             ///< Leap Second (59)
    bool PTP_LI_61;             ///< Leap Second (61)
} PtpFlags;

/**
 * @brief PTP message header structure.
 */
typedef struct
{
    // 0.
    uint8_t messageType;       ///< ID
    uint8_t transportSpecific; ///< Transport Specific

    // 1.
    uint8_t versionPTP; ///< PTP version
    uint8_t minorVersionPTP;

    // 2-3.
    uint16_t messageLength; ///< Length

    // 4.
    uint8_t domainNumber; ///< Domain

    // 5.
    uint8_t _r2;

    // 6-7.
    PtpFlags flags; ///< Flags

    // 8-15.
    uint64_t correction_ns;    ///< Correction nanoseconds
    uint32_t correction_subns; ///< Correction subnanoseconds

    // 16-19.
    uint32_t _r3;

    // 20-27.
    uint64_t clockIdentity; ///< Clock Identity

    // 28-29
    uint16_t sourcePortID; ///< Source Port ID

    // 30-31.
    uint16_t sequenceID; ///< Sequence ID

    // 32.
    uint8_t control; ///< Control

    // 33.
    int8_t logMessagePeriod; // Logarithmic Message Period
} PtpHeader;

/**
 * @brief Identification carrying Delay_Resp message.
 */
typedef struct {
    uint64_t requestingSourceClockIdentity; ///< Requesting Source Clock Identity
    uint16_t requestingSourcePortIdentity;  ///< Requesting Source Port Identity
} PtpDelay_RespIdentification;

/**
 * @brief PTP transport type enumeration.
 */
typedef enum {
    PTP_TP_IPv4 = 0, ///< IPv4 Transport Type
    PTP_TP_802_3 = 1 ///< Ethernet Transport Type
} PtpTransportType;

/**
 * @brief PTP Delay mechanism enumeration.
 */
typedef enum {
    PTP_DM_E2E = 0, ///< End-to-End Delay Mechanism
    PTP_DM_P2P = 1  ///< Peer-to-Peer Delay Mechanism
} PtpDelayMechanism;

/**
 * @brief PTP transport specific enumeration.
 */
typedef enum {
    PTP_TSPEC_UNKNOWN_DEF = 0, ///< Unkown Transport Specific Flag (default)
    PTP_TSPEC_GPTP_8021AS = 1, ///< 802.1AS Transport Specific Flag
} PtpTransportSpecific;

/**
 * @brief Enumeration for different PTP message classes.
 */
typedef enum {
    PTP_MC_EVENT = 0,  ///< Event Message Class
    PTP_MC_GENERAL = 1 ///< General Message Class
} PtpMessageClass;

#ifndef MAX_PTP_MSG_SIZE
#define MAX_PTP_MSG_SIZE (128) ///< Maximum PTP message size; a port's flexptp_options.h may raise it
#endif

/**
 * @brief Raw PTP message structure.
 */
struct RawPtpMessage_;

/**
 * @brief * Transmit callback function prototype.
 */
typedef void(TxCb)(const struct RawPtpMessage_ *pMsg);

/**
 * Tagging of transmitted PTP messages.
 */
typedef enum {
    RPMT_RANDOM = 0, ///< Create a random, unique tag
    RPMT_SYNC,       ///< Sync tag
    RPMT_DELAY_REQ,  ///< (P)Delay_Req tag
} RawPtpMsgTag;

typedef struct RawPtpMessage_ {
    TimestampI ts; ///< Timestamp
    uint32_t size; ///< Packet size
    uint32_t clockSteps; ///< the clock's steps (clock_steps.h) a received message's timestamp belongs to; a Pdelay_Resp: its t2

    // --- transmit related ---
    uint32_t tag;            ///< unique transmit tag
    uint32_t ttl;            ///< transmit Time-to-Live in ticks
    TxCb *pTxCb;             ///< transmit callback function
    PtpDelayMechanism tx_dm; ///< transmit transport type
    PtpMessageClass tx_mc;   ///< transmit message class
    PtpMessageType tx_mt;    ///< transmit message type

    // --- data ---
    uint8_t data[MAX_PTP_MSG_SIZE]; ///< raw packet data
} RawPtpMessage;

/**
 * @brief Standard PTP clock classes.
 */
typedef enum {
    PTP_CC_PRIMARY_REFERENCE = 6,               ///< Primary reference clock, cannot be a slave
    PTP_CC_PRIMARY_REFERENCE_HOLDOVER = 7,      ///< Normally a Primary reference clock, but now working in holdover mode
    PTP_CC_APPLICATION_SPECIFIC = 13,           ///< Application specific reference clock, ARB timescale, cannot be a slave
    PTP_CC_APPLICAION_SPECIFIC_HOLDOVER = 14,   ///< An Application specific class clock that operates in holdover
    PTP_CC_PRIMARY_REFERENCE_DEGRAD_A = 52,     ///< A Primary reference operating off the holdover specification
    PTP_CC_APPLICATION_SPECIFIC_DEGRAD_A = 58,  ///< An Application specific class clock operating off the holdover specification
    PTP_CC_PRIMARY_REFERENCE_DEGRAD_B = 187,    ///< A Primary reference operating off the holdover specification, can be a slave
    PTP_CC_APPLICATION_SPECIFIC_DEGRAD_B = 193, ///< An Application specific class clock operating off the holdover specification, can be a slave
    PTP_CC_DEFAULT = 248,                       ///< Default clock class
    PTP_CC_SLAVE_ONLY = 255                     ///< The clock is slave ony
} PtpClockClass;

/**
 * @brief Standard clock accuracy definitions.
 */
typedef enum {
    PTP_CA_25NS = 0x20,    ///< Accurate to within 25ns
    PTP_CA_100NS,          ///< Accurate to within 100ns
    PTP_CA_250NS,          ///< Accurate to within 250ns
    PTP_CA_1US,            ///< Accurate to within 1us
    PTP_CA_2_5US,          ///< Accurate to within 2.5us
    PTP_CA_10US,           ///< Accurate to within 10us
    PTP_CA_25US,           ///< Accurate to within 25us
    PTP_CA_100US,          ///< Accurate to within 100us
    PTP_CA_250US,          ///< Accurate to within 250us
    PTP_CA_1MS,            ///< Accurate to within 1ms
    PTP_CA_2_5MS,          ///< Accurate to within 2.5ms
    PTP_CA_10MS,           ///< Accurate to within 10ms
    PTP_CA_25MS,           ///< Accurate to within 25ms
    PTP_CA_100MS,          ///< Accurate to within 100ms
    PTP_CA_250MS,          ///< Accurate to within 250ms
    PTP_CA_1S,             ///< Accurate to within 1s
    PTP_CA_10S,            ///< Accurate to within 10s
    PTP_CA_GT10S,          ///< Accurate to > 10s
    PTP_CA_UNKNOWN = 0xFE, ///< Accuracy is unknown
} PtpClockAccuracy;

/**
 * @brief Standard PTP time source definitions.
 */
typedef enum {
    PTP_TSRC_ATOMIC_CLOCK = 0x10,       ///< The clock is directly connected to such a device and using the PTP timescale
    PTP_TSRC_GPS = 0x20,                ///< The clock is synchronized to a satellite system that distribtues time and frequency tied to international standards
    PTP_TSRC_TERRESTRIAL_RADIO = 0x30,  ///< The clock is synchronized via any type of radio distribution system that is tied to international standards
    PTP_TSRC_PTP = 0x40,                ///< The clock is synchronized to a different PTP domain
    PTP_TSRC_NTP = 0x50,                ///< The clock is synchronized via NTP or SNTP
    PTP_TSRC_HAND_SET = 0x60,           ///< The clock has been set by means of a human interface based on observation of an international standard source of time within the claimed clock accuracy.
    PTP_TSRC_OTHER = 0x90,              ///< Any of source not covered by other values
    PTP_TSRC_INTERNAL_OSCILLATOR = 0xA0 ///< Undisciplined, free running oscillator
} PtpTimeSource;

#define PTP_VARIANCE_HAS_NOT_BEEN_COMPUTED (0xFFFF)

/**
 * @brief Contents of a PTP Announce message without the common PTP header.
 */
typedef struct {
    uint16_t currentUTCOffset;         ///< Current UTC Offset
    uint8_t priority1;                 ///< Priority 1
    uint8_t grandmasterClockClass;     ///< Grandmaster Clock Class
    uint8_t grandmasterClockAccuracy;  ///< Grandmaster Clock Accuracy
    uint16_t grandmasterClockVariance; ///< Grandmaster Clock Variance
    uint8_t priority2;                 ///< Priority 2
    uint64_t grandmasterClockIdentity; ///< Grandmaster Clock Identity
    uint16_t localStepsRemoved;        ///< Local Steps Removed
    uint8_t timeSource;                ///< Time Source
} PtpAnnounceBody;

typedef PtpAnnounceBody PtpMasterProperties;

/**
 * @brief Core state machine states.
 */
typedef enum PtpM2SState {
    SIdle,        ///< Idle
    SWaitFollowUp ///< Waiting for a Follow_Up message
} PtpM2SState;

/**
 * @brief BMCA master states.
 */
typedef enum {
    BMCA_NO_MASTER = 0, ///< No master
    BMCA_MASTER_REMOTE, ///< A remote master is found to be the best
    BMCA_MASTER_ME,     ///< I am the best master, yeey!
} BmcaMasterState;

/**
 * @brief BMCA candidate states.
 */
typedef enum {
    BMCA_NO_CANDIDATE = 0,    ///< No candidate on the network
    BMCA_CANDIDATE_COLLECTION ///< Collecting candidates, we are in the candidate collection time window
} BmcaCandidateState;

/**
 * @brief Enumeration for logarithmic message period boundaries.
 */
typedef enum {
    PTP_LOGPER_MIN = -3,         ///< Minimal logarithmic messaging period
    PTP_LOGPER_MAX = 4,          ///< Maximal logarithmic messaging period
    PTP_LOGPER_SYNCMATCHED = 127 ///< Messaging occurs whenever a Sync arrives
} PtpLogMsgPeriods;

typedef enum {
    PTP_BMCA_INITIALIZING = 0x00,
    PTP_BMCA_LISTENING,
    PTP_BMCA_PRE_MASTER,
    PTP_BMCA_MASTER,
    PTP_BMCA_SLAVE,
    PTP_BMCA_PASSIVE,
    PTP_BMCA_UNCALIBRATED,
    PTP_BMCA_FAULTY,
    PTP_BMCA_DISABLED
} PtpBmcaFsmState;

/**
 * @brief BMCA state.
 */
typedef struct {
    PtpBmcaFsmState state;           ///< BMCA state
    PtpMasterProperties masterProps; ///< Master clock properties
    uint16_t masterAnnPer_ms;        ///< Message period of current master
    uint16_t masterTOCntr;           ///< Current master announce dropout counter
    uint32_t stateDuration;          ///< Heartbeat cycles since last state transition
    bool preventMasterSwitchOver;    ///< Set if master switchover is prohibited
} PtpBmcaState;

/**
 * @brief PTP profile additional data list element.
 */
typedef struct _PtpProfileAdditionalData {
    const void *data;                       ///< Pointer to the data block
    uint16_t size;                          ///< Size of the data block
    PtpMessageType msgType;                 ///< Message type into which this extension should be inserted
    struct _PtpProfileAdditionalData *next; ///< Pointer to the next element of the list
} PtpProfileTlvElement;

/**
 * @brief PTP profile flags
 */
typedef enum {
    PTP_PF_NO_FLAGS = 0x00,                                   ///< Empty profile flags
    PTP_PF_ISSUE_SYNC_FOR_COMPLIANT_SLAVE_ONLY_IN_P2P = 0x01, ///< Send Sync messages only for a compliant peer in P2P mode
    PTP_PF_SLAVE_ONLY = 0x02,                                 ///< Operating only in SLAVE mode
    PTP_PF_N                                                  ///< Number of available PTP profile flags
} PtpProfileFlags;

/**
 * @brief PTP profile structure.
 */
typedef struct {
    PtpTransportType transportType;                  ///< transport layer
    PtpTransportSpecific transportSpecific;          ///< majorSdoId ('transportSpecific')
    PtpDelayMechanism delayMechanism;                ///< delay mechanism
    int8_t logDelayReqPeriod;                        ///< logarithm of (P)DelayReq period (SLAVE and MASTER)
    int8_t logSyncPeriod;                            ///< logarithm of the Sync transmission period (MASTER only)
    int8_t logAnnouncePeriod;                        ///< logarithm of the Announce period (MASTER only)
    uint8_t domainNumber;                            ///< PTP domain number
    uint8_t flags;                                   ///< Flags associated with this profile
    char tlvSet[PTP_MAX_TLV_PRESET_NAME_LENGTH + 1]; ///< Name of the corresponding TLV set
    uint8_t primary_p2p_8023_destination[6];         ///< Primary custom destination address for P2P over Ethernet
    uint8_t pdelay_p2p_8023_destination[6];          ///< PDel* custom destination address for P2P over Ethernet
} PtpProfile;

/**
 * @brief PTP TLV types.
 */
typedef enum {
    /* Standard TLVs */
    PTP_TLV_MANAGEMENT = 0x01,       ///< Management extension
    PTP_TLV_MANAGEMENT_ERROR_STATUS, ///< Management error status
    PTP_TLV_ORGANIZATION_EXTENSION,  ///< Organization extension

    /* Optional unicast message negotitation TLVs */
    PTP_TLV_REQUEST_UNICAST_TRANSMISSION = 0x04,
    PTP_TLV_GRANT_UNICAST_TRANSMISSION,
    PTP_TLV_CANCEL_UNICAST_TRANSMISSION,
    PTP_TLV_ACKNOWLEDGE_CANCEL_UNICAST_TRANSMISSION,

    /* Optional path trace mechanism TLV */
    PTP_TLV_PATH_TRACE = 0x08,

    /* Optional alternate timescale TLV */
    PTP_TLV_ALTERNATE_TIME_OFFSET_INDICATOR = 0x09,

    /* Security TLVs */
    PTP_TLV_AUTHENTICATION = 0x2000,
    PTP_TLV_AUTHENTICATION_CHALLENGE = 0x2001,
    PTP_TLV_SECURITY_ASSOCIATION_UPDATE = 0x2002,

    /* Cumulative frequency scale factor offset */
    PTP_TLV_CUM_FREQ_SCALE_FACTOR_OFFSET = 0x2003
} PtpTlvType;

#define PTP_TLV_HEADER                       \
    uint16_t type;   /**< Type of the TLV */ \
    uint16_t length; /**< Length of this TLV*/

/**
 * @brief PTP TLV
 */
typedef struct {
    PTP_TLV_HEADER
} PtpTlvHeader;

/**
 * @brief PTP slave messaging state structure.
 */
typedef struct {
    uint16_t sequenceID, delay_reqSequenceID; ///< last sequence IDs
    uint16_t lastRespondedDelReqId;           ///< ID of the last (P)Delay_Req got responded
    PtpM2SState m2sState;                     ///< Sync-FollowUp state
    int8_t logSyncPeriod;                     ///< logarithm of Sync interval
    uint16_t syncPeriodMs;                    ///< Sync interval in milliseconds
} PtpSlaveMessagingState;

/**
 * @brief PTP master messaging state structure.
 */
typedef struct {
    uint16_t syncSequenceID;     ///< Sequence ID of the coming Sync
    uint16_t announceSequenceID; ///< Sequence ID of the next Announce message
} PtpMasterMessagingState;

/**
 * @brief PTP P2P slave state viewed from the MASTER.
 */
typedef enum {
    PTP_P2PSS_NONE = 0,   ///< No slave is detected
    PTP_P2PSS_CANDIDATE,  ///< A slave has reported in at least once, now being checked on
    PTP_P2PSS_ESTABLISHED ///< The slave is considered stable and ready
} PtpP2PSlaveState;

/**
 * @brief PTP P2P slave info structure;
 */
typedef struct {
    PtpP2PSlaveState state; ///< Indicates that a slave is responding to our PDELAY_REQ messages
    uint64_t identity;      ///< The clock identity of the connected, operating P2P slave
    uint16_t reportCount;   ///< Number of times the slave had reported in
    uint16_t dropoutCntr;   ///< Dropout watchdog counter for resetting the state machine if the slave went silent
} PtpP2PSlaveInfo;

/**
 * @brief Hardware clock state.
 */
typedef struct {
#ifdef PTP_ADDEND_INTERFACE
    uint32_t addend; ///< hardware clock addend value
#elif defined(PTP_HLT_INTERFACE)
    float tuning_ppb; ///< normalized hardware tuning
#endif
} PtpHWClockState;

/**
 * @brief Network state.
 */
typedef struct {
    TimestampI meanPathDelay; ///< mean path delay
} PtpNetworkState;

/**
 * @brief Structure for statistics.
 */
typedef struct {
    double filtTimeErr; ///< 0.1Hz lowpass-filtered time error
    double filtAbsTimeErr; ///< 0.1 Hz lowpass-filtered absolute time error for lock detection
    bool locked;        ///< is the PTP locked to defined limit?
    struct {
        uint32_t rx;    ///< number of incoming messages dropped
        uint32_t tx;    ///< number of outgoing messages dropped
        uint32_t txts;  ///< number of transmit timestamps dropped
    } drop_cntrs;       ///< drop counters
} PtpStats;

/**
 * Sync callback type prototype.
 */
typedef void (*PtpSyncCallback)(int64_t time_error, const PtpSyncCycleData *pSCD,
#ifdef PTP_ADDEND_INTERFACE
                                uint32_t freqCodeWord
#elif defined(PTP_HLT_INTERFACE)
                                float tuning_ppb
#endif
);

/**
 * User event callback prototype.
 */
typedef void (*PtpUserEventCallback)(PtpUserEventCode uev);

/**
 * Fast compensation states.
 */
typedef enum { PTP_FC_IDLE = 0,                    ///< Fast correction algorithm is IDLE
               PTP_FC_SKEW_CORRECTION,             ///< Skew correction is running
               PTP_FC_TIME_CORRECTION,             ///< Time correction is running
               PTP_FC_TIME_CORRECTION_PROPAGATION, ///< Waiting for the effects of time correction to propagate
} PtpFastCompState;

#define PTP_GPTP_NRR_WINDOW (8)        ///< Pdelay exchanges spanned by a neighborRateRatio measurement
#define PTP_GPTP_TAKEOVER_WINDOW (20)  ///< Pdelay exchanges spanned by the rate measured for taking over as grandmaster
#define PTP_GPTP_DELAY_FILTER_LEN (7)  ///< samples in the meanLinkDelay median filter
/// Path trace entries an Announce of MAX_PTP_MSG_SIZE carries (its 4-octet TLV header, 8 octets each).
#define PTP_GPTP_PATH_TRACE_ROOM ((MAX_PTP_MSG_SIZE - PTP_PCKT_SIZE_ANNOUNCE - 4) / 8)
/// Path trace entries kept from an Announce: what a message holds, at most 62. IEEE 802.1AS-2020
/// 10.3.9.23 allows up to 179 on 802.3; 62, and this system after them, make 63, the most one IEEE
/// 1722.1-2021 GET_AS_PATH response carries (control_data_length 524). A longer trace keeps none.
#define PTP_GPTP_PATH_TRACE_MAX (PTP_GPTP_PATH_TRACE_ROOM < 62 ? PTP_GPTP_PATH_TRACE_ROOM : 62)

/**
 * @brief A (t3, t4) pair of a completed Pdelay exchange: the responder's
 * Pdelay_Resp egress and our Pdelay_Resp ingress.
 */
typedef struct {
    TimestampI t3; ///< responseOriginTimestamp (the neighbour's clock)
    TimestampI t4; ///< Pdelay_Resp ingress (our clock)
} PtpGptpRatePoint;

/**
 * @brief A completed Pdelay exchange kept for the frequency change we report on taking over as grandmaster: its
 * (t3, t4) pair, and what our clock's tuning had added to our time at t4 (PtpGptpTuningRecord).
 */
typedef struct {
    TimestampI t3;  ///< responseOriginTimestamp (the neighbour's clock)
    double cf3Ns;   ///< the Pdelay_Resp_Follow_Up's correctionField, signed, fractional ns included [ns]
    TimestampI t4;  ///< Pdelay_Resp ingress (our clock)
    double tunedNs; ///< what the tuning had added to our time at t4, counted from the start of its record [ns]
} PtpGptpTakeoverPoint;

/**
 * @brief The peer delay mechanism of the port (IEEE 802.1AS-2020 11.2.19).
 */
typedef struct {
    // ---- the request in flight ----
    bool requested;        ///< a Pdelay_Req has been sent since the reset: before one, no answer is ours to take
    bool inFlight;         ///< a Pdelay_Req awaits its response
    uint16_t seq;          ///< its sequenceId
    bool haveT1;           ///< its egress timestamp has arrived
    bool haveResp;         ///< its Pdelay_Resp has arrived
    bool haveRespFollowUp; ///< its Pdelay_Resp_Follow_Up has arrived
    uint8_t responses;     ///< Pdelay_Resp received for it (more than one: multiple responders)
    bool oneStep;          ///< its responder is one-step: no t3 in the responder's clock
    uint64_t responder;    ///< clockIdentity of its responder (wire order)
    uint16_t responderPort; ///< port number of its responder
    TimestampI t1;         ///< Pdelay_Req egress (our clock)
    TimestampI t2;         ///< Pdelay_Req ingress at the responder (its clock)
    TimestampI t3;         ///< Pdelay_Resp egress at the responder (its clock)
    TimestampI t4;         ///< Pdelay_Resp ingress (our clock)
    int64_t cf2;           ///< correctionField of the Pdelay_Resp (ns)
    int64_t cf3;           ///< correctionField of the Pdelay_Resp_Follow_Up (ns)
    double cf3Ns;          ///< the same, fractional ns included (ns), for the rate reported on taking over
    int64_t responseLimit; ///< how long after t1 its Pdelay_Resp may come (ns), as the interval was when it was sent

    // ---- scheduling ----
    uint32_t tmr;          ///< ticks since the last request
    int64_t sentNs;        ///< when the last request was sent (ns, ptp_monotonic_ns()): its egress report, else the
                           ///< report of its timestamp lost, else the expiry of its message, else its enqueue
    bool left;             ///< the egress of the last request has been reported
    uint8_t queuedTicks;   ///< ticks the last request's message has been in the transmit buffer unreported;
                           ///< UINT8_MAX once reported
    bool sentAny;          ///< a request has been sent in this run (sentNs holds, also after a reset)
    bool held;             ///< the next request is due on the ticks, but its interval has not passed yet
    bool unsent;           ///< the next request did not go (the transmit queue or the network stack refused it): its
                           ///< window before is closed
    int64_t unsentNs;      ///< since when no request has gone: the first try of one that did not go, moved on by each
                           ///< interval counted as lost; 0: none tried yet
    int64_t sentBeforeNs;  ///< sentNs of the request before the last, should the last turn out not to have gone
    bool leftBefore;       ///< left, of the request before the last
    bool sentAnyBefore;    ///< sentAny, before the last request

    // ---- neighborRateRatio ----
    PtpGptpRatePoint ratePts[PTP_GPTP_NRR_WINDOW + 1]; ///< ring of the latest (t3, t4) pairs
    uint8_t ratePtsN;      ///< pairs in the ring
    uint8_t ratePtsHead;   ///< where the next pair goes
    double nrr;            ///< neighborRateRatio
    bool nrrValid;         ///< nrr has been measured

    // ---- the neighbour's rate against our untuned oscillator, for taking over as grandmaster (gptp.c) ----
    PtpGptpTakeoverPoint takeoverPts[PTP_GPTP_TAKEOVER_WINDOW + 1]; ///< ring of the latest exchanges
    uint8_t takeoverPtsN;      ///< exchanges in the ring
    uint8_t takeoverPtsHead;   ///< where the next goes
    uint8_t takeoverGmPts;     ///< the latest of them taken while we were grandmaster
    uint32_t takeoverEpoch;    ///< the tuning record their tunedNs count from
    uint64_t takeoverPeer;     ///< clockIdentity of the responder they come from (wire order)
    uint16_t takeoverPeerPort; ///< its port number
    bool takeoverHaveRatio;    ///< takeoverRatio holds
    double takeoverRatio;      ///< the neighbour's rate over our oscillator's between the last two of them
    bool completed;            ///< an exchange has completed since the reset
    uint32_t reqClockSteps;    ///< the clock's steps (clock_steps.h) as the request in flight was made, before its t1
    bool clockStepped;         ///< the clock was, or may have been, stepped between its t1 and t4
    int64_t respNs;            ///< when its Pdelay_Resp was processed [ptp_monotonic_ns()]
    bool lastGaveRate;         ///< the last one completed gave a rate (two-step, neighbour rate ratio computed)
    bool ingressValid;         ///< ingressTunedNs holds for the Pdelay_Resp of the open exchange
    uint32_t ingressEpoch;     ///< the tuning record ingressTunedNs counts from
    double ingressTunedNs;     ///< what the tuning had added to our time at its t4, taken as it came [ns]

    // ---- neighborPropDelay ----
    int64_t delaySamples[PTP_GPTP_DELAY_FILTER_LEN]; ///< ring of the latest link delays (ns)
    uint8_t delayN;        ///< samples in the ring
    uint8_t delayHead;     ///< where the next sample goes
    int64_t meanLinkDelay; ///< the median of the ring (ns)
    bool delayValid;       ///< meanLinkDelay has been measured

    // ---- asCapable ----
    uint16_t lostBeforeExchange; ///< loss count before this request completed
    uint16_t lostResponses;  ///< consecutive requests without a complete response
    bool multipleResponders; ///< the last request was answered by more than one port
    bool selfResponder;      ///< the last response came from our own clockIdentity
    bool isMeasuringDelay;   ///< 802.1AS isMeasuringDelay
    bool belowFloor;         ///< meanLinkDelay was below neighborPropDelayFloor when last judged

    // ---- the multiple-responder cease (Milan v1.2 4.2.6.2.5) ----
    uint64_t firstClock;     ///< clockIdentity of the first Pdelay_Resp to the request in flight (wire order)
    bool otherClock;         ///< another clockIdentity answered that request too
    uint8_t otherRun;        ///< successive requests answered by more than one clockIdentity
    bool ceased;             ///< no Pdelay_Req is sent until the cease ends
    uint32_t ceaseTmr;       ///< ticks since the cease began
    bool asCapable;          ///< 802.1AS asCapable

    // ---- counters ----
    uint32_t lostTotal;       ///< requests without a complete response
    uint32_t multipleTotal;   ///< requests answered by more than one port
    uint32_t ceaseTotal;      ///< multiple-responder ceases
    uint32_t belowFloorTotal; ///< exchanges completed with meanLinkDelay below neighborPropDelayFloor
} PtpGptpPdelayState;

/**
 * @brief An 802.1AS priority vector (IEEE 802.1AS-2020 10.3.4): the
 * grandmaster's systemIdentity, then stepsRemoved, then the port identity of
 * the Announce's sender. Identities in wire order.
 */
typedef struct {
    uint8_t priority1;       ///< grandmaster priority1
    uint8_t clockClass;      ///< grandmaster clockClass
    uint8_t clockAccuracy;   ///< grandmaster clockAccuracy
    uint16_t variance;       ///< grandmaster offsetScaledLogVariance
    uint8_t priority2;       ///< grandmaster priority2
    uint64_t gmIdentity;     ///< grandmaster clockIdentity
    uint16_t stepsRemoved;   ///< stepsRemoved of the Announce
    uint64_t senderIdentity; ///< clockIdentity of the Announce's sender
    uint16_t senderPort;     ///< port number of the Announce's sender
} PtpGptpPriorityVector;

/**
 * @brief The 802.1AS BMCA of a one-port end station (IEEE 802.1AS-2020 10.3).
 */
typedef struct {
    bool infoValid;                ///< the master information below is current
    PtpGptpPriorityVector master;  ///< the best master information received
    uint16_t utcOffset;            ///< its currentUtcOffset
    uint8_t timeSource;            ///< its timeSource
    uint16_t pathTraceN;           ///< entries in pathTrace
    uint64_t pathTrace[PTP_GPTP_PATH_TRACE_MAX]; ///< its path trace (wire order)
    bool pathTlv;                  ///< its last Announce carried a path trace TLV
    int8_t masterLogAnnounce;      ///< the master's logMessageInterval for Announce
    int8_t masterLogSync;          ///< the master's logMessageInterval for Sync
    uint32_t announceTmr;          ///< ticks since its last Announce
    int64_t announceRxNs;          ///< its last Announce's receipt time on our clock [ns], 0: none
    uint32_t syncTmr;              ///< ticks since its last sync information (a Sync and its Follow_Up)
    uint16_t syncSeq;              ///< the sequenceId of the last Sync, while its Follow_Up is awaited
    int8_t syncLog;                ///< its logMessageInterval
    uint32_t syncTick;             ///< the tick it was received at
    bool syncPending;              ///< a Sync awaits its Follow_Up
    uint32_t syncGmChanges;        ///< gmChanges when that Sync came
    uint32_t listenTmr;            ///< ticks spent in LISTENING
    uint64_t gmIdentity;           ///< the current grandmaster (wire order), 0: none
    uint32_t gmChanges;            ///< grandmaster changes since start
    uint32_t announceRx;           ///< Announce messages accepted
    uint32_t announceTimeouts;     ///< announce receipt timeouts
    uint32_t syncRx;               ///< Sync/Follow_Up pairs from the master
    uint32_t syncTimeouts;         ///< sync receipt timeouts
} PtpGptpBmcaState;

/**
 * @brief The Follow_Up information TLV (IEEE 802.1AS-2020 11.4.4.3) of the
 * last Follow_Up accepted from the master.
 */
typedef struct {
    bool valid;                         ///< a TLV has been received
    int32_t cumulativeScaledRateOffset; ///< (rateRatio - 1) * 2^41
    uint16_t gmTimeBaseIndicator;       ///< changes when the grandmaster's time base does
    uint8_t lastGmPhaseChange[12];      ///< ScaledNs, as on the wire
    int32_t scaledLastGmFreqChange;     ///< as on the wire
} PtpGptpFollowUpInfo;

/**
 * @brief Reverse sync: the recovered clock sent back to a tester, the egress
 * method of testing the quality of a recovered clock.
 */
typedef struct {
    bool enabled;         ///< reverseSyncEnabled
    uint8_t domain;       ///< reverseSyncDomain
    uint16_t ratePct;     ///< reverseSyncRate: interval as a percentage of the incoming Sync interval
    uint32_t interval_ms; ///< a fixed interval instead, 0: use ratePct
    uint32_t period_us;   ///< the period the timer runs at, 0: stopped
    uint16_t seq;         ///< sequenceId of the next reverse Sync
    uint32_t sent;        ///< reverse Sync/Follow_Up pairs sent
} PtpGptpRsyncState;

#ifndef PTP_GPTP_SYNC_HISTORY
#define PTP_GPTP_SYNC_HISTORY (256) ///< Syncs kept: the 6 s the grandmaster's rate is fitted over, at intervals down to 31.25 ms
#endif

/**
 * @brief One Sync followed as a slave: when it came, our clock's time error at it, and the tuning applied after it.
 */
typedef struct {
    int64_t localNs;   ///< its receipt time on our clock [ns]
    int64_t errorNs;   ///< our time minus the grandmaster's at it [ns]
    double tuningPpb;  ///< our clock's tuning from appliedNs on [ppb]
    int64_t appliedNs; ///< local time just before applying this tuning [ns]
    double previousTuningPpb; ///< tuning between Sync reception and appliedNs [ppb]
} PtpGptpSyncSample;

/**
 * @brief The last Syncs followed as a slave, in a ring.
 */
typedef struct {
    PtpGptpSyncSample s[PTP_GPTP_SYNC_HISTORY]; ///< the samples
    uint16_t n;                                 ///< how many are kept
    uint16_t next;                              ///< where the next goes
} PtpGptpSyncHistory;

/**
 * @brief What our clock's tuning has added to our time: our time runs at the oscillator's x (1 + tuning), so from
 * sinceNs on each ns of our time holds tuning / (1 + tuning) ns of tuning. Kept from the tunings the servo applies
 * and when they take effect; it starts anew on any tuning it did not see.
 */
typedef struct {
    bool valid;       ///< the record holds
    uint32_t epoch;   ///< counts its starts: tunedNs from two of them do not compare
    int64_t sinceNs;  ///< our time the present tuning took effect at [ns]
    double tuningPpb; ///< the present tuning [ppb]
    double tunedNs;   ///< what the tuning had added to our time by sinceNs, since the record started [ns]
    bool havePrevious;        ///< the tuning before the present one is kept too
    int64_t previousSinceNs;  ///< our time it took effect at [ns]
    double previousTuningPpb; ///< that tuning [ppb]
    double previousTunedNs;   ///< what the tuning had added to our time by previousSinceNs [ns]
} PtpGptpTuningRecord;

/**
 * @brief Our time base's rate against the neighbour's clock, measured from the Pdelay exchanges of our latest period
 * as grandmaster and kept as it was when that period ended: the neighbour's rate over our time as it ran then, the
 * tuning included. It holds for that neighbour (port), our time base (timeBaseEpoch) and that period (gmPeriod) only,
 * and is used once, when we next take over.
 */
typedef struct {
    bool valid;             ///< measured
    uint64_t peer;          ///< clockIdentity of the neighbour it was measured against (wire order)
    uint16_t peerPort;      ///< its port number
    uint32_t timeBaseEpoch; ///< S.gptp.timeBaseEpoch when measured
    uint32_t gmPeriod;      ///< S.gptp.gmPeriod when measured
    double nrrPpb;          ///< the neighbour's rate over our time as it ran, less 1 [ppb]
    double tuningPpb;       ///< our clock's tuning then [ppb] (logged only: it is in nrrPpb)
    uint8_t exchanges;      ///< Pdelay exchanges it was fitted over
} PtpGptpGmRate;

/**
 * @brief The grandmaster's rate against the sending port's clock (IEEE 802.1AS-2020 11.4.4.3.6), from the
 * information TLV of a Follow_Up matched to its Sync, for the rate reported on taking over only (the servo does not
 * read it).
 */
typedef struct {
    bool valid;                         ///< taken
    int32_t cumulativeScaledRateOffset; ///< as on the wire
    uint64_t gmIdentity;                ///< the grandmaster followed then (wire order)
    uint32_t gmChanges;                 ///< the BMCA's grandmaster change count when its Sync came
    uint64_t sender;                    ///< clockIdentity of the port that sent it (wire order)
    uint16_t senderPort;                ///< its port number
} PtpGptpSourceRate;

/**
 * @brief IEEE 802.1AS (gPTP) time-aware end station state of the port.
 */
typedef struct {
    bool enabled; ///< the profile is an 802.1AS one (majorSdoId 1, P2P, 802.3)
    bool linkUp;  ///< the link (carrier) is up; true unless the NSD reports otherwise

    // ---- configuration (kept across resets) ----
    int64_t neighborPropDelayThresh_ns; ///< asCapable needs a link delay at most this
    int64_t neighborPropDelayFloor_ns;  ///< asCapable needs a link delay at least this (gptp_settings.h)
    uint16_t allowedLostResponses;      ///< consecutive unanswered Pdelay_Req tolerated
    bool gmCapable;                     ///< this end station may become grandmaster
    uint8_t minorVersion;               ///< minorVersionPTP of the messages sent: 1 or 0 (gptp_settings.h)
    bool pathRetain;                    ///< a master's Announce without a path trace TLV leaves the path as it was
    bool pdelay2011; ///< use the Milan requester policy based on 802.1AS-2011
    uint16_t ceaseS;                    ///< the multiple-responder cease (s), 0: none (gptp_settings.h)

    // ---- current intervals: the profile's, unless a message interval request moved them ----
    int8_t logPdelay;     ///< currentLogPdelayReqInterval
    int8_t logSync;       ///< currentLogSyncInterval (as master)
    int8_t logAnnounce;   ///< currentLogAnnounceInterval (as master)
    bool pdelayStopped;   ///< a request said 127 for linkDelayInterval
    bool syncStopped;     ///< a request said 127 for timeSyncInterval
    bool announceStopped; ///< a request said 127 for announceInterval
    bool announceAtOnce;  ///< the port turned MasterPort from SlavePort: its Announce goes at once (newInfo)
    bool computeNrr;      ///< computeNeighborRateRatio
    bool computeDelay;    ///< computeNeighborPropDelay
    uint32_t signalingRx; ///< message interval requests applied

    PtpGptpPdelayState pdelay;  ///< the peer delay mechanism
    PtpGptpBmcaState bmca;      ///< the BMCA
    PtpGptpFollowUpInfo fuInfo; ///< the master's last Follow_Up information
    double rateRatio;           ///< the grandmaster's clock / ours
    PtpGptpRsyncState rsync;    ///< reverse sync

    // ---- our time base as grandmaster (IEEE 802.1AS-2011 10.2.8.2.1 j)-l), 11.4.4.3.7-11.4.4.3.9) ----
    PtpGptpFollowUpInfo ownInfo; ///< the Follow_Up information TLV we send as grandmaster
    PtpGptpSyncHistory syncHist; ///< the last sync information followed as a slave, for the change on taking over
    uint16_t syncRateN;          ///< the latest of them that may tell the rate reported on taking over
    PtpGptpTuningRecord tuningRec; ///< what the tuning added to our time, for the change on taking over
    double ownTuningPpb;           ///< our clock's tuning while we were last grandmaster: our time base's rate [ppb]
    uint32_t timeBaseEpoch;        ///< counts the resets that start our time base over (its tuning back to 0)
    uint32_t gmPeriod;             ///< counts the times we took over as grandmaster
    PtpGptpGmRate gmRate;          ///< our time base's rate as grandmaster against the neighbour, kept
    PtpGptpSourceRate sourceRate;  ///< the grandmaster's rate against the neighbour, from matched sync information
} PtpGptpState;

#define PTP_LINK_SPEED_LATENCIES (4) ///< link speeds that may have latencies of their own

/**
 * @brief The latencies between the timestamp measurement plane and the reference plane (IEEE 802.1AS-2011 8.4.3),
 * for one link speed or for any.
 */
typedef struct {
    uint32_t speed_mbps; ///< the link speed in Mb/s they hold at, 0: any
    int32_t ingress_ns;  ///< reference plane to the ingress timestamp point
    int32_t egress_ns;   ///< egress timestamp point to the reference plane
} PtpLinkLatency;

/**
 * @brief Giant PTP core state object.
 */
typedef struct {
    PtpProfile profile;               ///< PTP profile
    PtpMasterProperties capabilities; ///< The capabilities of this device

    PtpHWClockState hwclock; ///< Hardware clock state

    struct {
        TimestampI offset;      ///< PPS signal offset
        int32_t ingressLatency_ns; ///< in use: reference plane to the ingress timestamp point (IEEE 802.1AS-2011 8.4.3)
        int32_t egressLatency_ns;  ///< in use: egress timestamp point to the reference plane (IEEE 802.1AS-2011 8.4.3)
        PtpLinkLatency latency;    ///< set for any link speed without its own
        PtpLinkLatency speedLatency[PTP_LINK_SPEED_LATENCIES]; ///< set for one link speed each; speed_mbps 0: unused
        uint32_t linkSpeed_mbps;   ///< the link's speed when it last came up, 0: not known
        uint64_t clockIdentity; ///< clockIdentity calculated from MAC address
    } hwoptions;                ///< Hardware options

    PtpBmcaState bmca;       ///< BMCA state
    PtpNetworkState network; ///< Network state
    PtpGptpState gptp;       ///< 802.1AS state

    uint32_t ticks; ///< ticks counting form the initialization

    // Logging
    struct {
        bool def;          ///< default
        bool corr;         ///< correction fields
        bool timestamps;   ///< timestamps
        bool info;         ///< informative messages
        bool locked;       ///< clock lock state change
        bool bmca;         ///< BMCA state change
        bool transmission; ///< Transmission logging
        bool logid;        ///< Print logging ID in front of each logline
    } logging;             ///< Logging

    PtpStats stats;                   ///< Statistics
    PtpUserEventCallback userEventCb; ///< User event callback pointer

    /* ---- SLAVE ----- */

    struct {
        bool enabled; ///< Slave module is enabled

        PtpSlaveMessagingState messaging; ///< Messaging state
        PtpSyncCycleData scd;             ///< Sync cycle data
        bool expectPDelRespFollowUp;      ///< Expect a PDelay_Resp_Follow_Up message
        PtpFastCompState fastCompState;   ///< State of fast compensation
        uint8_t fastCompCntr;             ///< Cycle counter for fast compensation
        TimestampI prevSyncMa;            ///< T1 from the previous cycle
        TimestampI prevSyncSl;            ///< T2 from the previous cycle
        TimestampI prevTimeError;         ///< Time error in the previous cycle
        uint64_t coarseLimit;             ///< time error limit above coarse correction is engaged

        uint32_t delReqTickPeriod; ///< ticks between Delay_Req transmissions
        uint32_t delReqTmr;        ///< Timer counting ticks for Delay_Req transmissions

        PtpSyncCallback syncCb; ///< Sync callback invoked in every synchronization cycle
    } slave;

    /* ---- MASTER ----- */

    struct {
        bool enabled; ///< Master module is enabled

        PtpP2PSlaveInfo p2pSlave;      ///< Information on the connected P2P slave (only used in P2P modes)
        uint32_t pdelay_reqSequenceID; ///< Sequence number of the last PDelay_Request sent
        PtpSyncCycleData scd;          ///< Sync cycle data
        bool expectPDelRespFollowUp;   ///< Expect a PDelay_Resp_Follow_Up message

        PtpMasterMessagingState messaging; ///< Messaging state

        uint32_t syncTickPeriod;      ///< Sync transmission period in ticks
        uint32_t syncTmr;             ///< Counter for scheduling Sync transmission
        uint32_t announceTickPeriod;  ///< Announce transmission in ticks
        uint32_t announceTmr;         ///< Counter to schedule Announce transmission
        uint32_t pdelayReqTickPeriod; ///< PDelayReq transmission period in ticks
        uint32_t pdelayReqTmr;        ///< Counter for PDelayReq transmission scheduling
    } master;
} PtpCoreState;

#ifdef __cplusplus
}
#endif

#endif /* FLEXPTP_PTP_TYPES_H_ */
