/* (C) Kebag-Logic, 2026 */

// The BMCA of a one-port IEEE 802.1AS time-aware end station (IEEE
// 802.1AS-2020 clause 10). The port is:
//
//   DISABLED   without a link, or while it is not asCapable;
//   SLAVE      when the best master information received beats our own
//              systemIdentity;
//   MASTER     when it does not and we may be grandmaster: we are the
//              grandmaster;
//   LISTENING  otherwise, and for announceReceiptTimeout after the port comes
//              up, before it takes the grandmaster role.
//
// A disabled physical port does not remove a grandmaster-capable local
// clock from system GM selection (IEEE 802.1AS-2011 10.3.12.1.4 b), g), i)).
//
// The master information ages out on announceReceiptTimeout or
// syncReceiptTimeout. Sync and Follow_Up count only from the port that sent
// the selected Announce.

#include "gptp.h"

#include <string.h>

#include <flexptp_options.h>

#include "event.h"
#include "format_utils.h"
#include "master.h"
#include "minmax.h"
#include "msg_utils.h"
#include "ptp_core.h"
#include "ptp_defs.h"
#include "slave.h"
#include "stats.h"
#include "timeutils.h"

///\cond 0
#define S (gPtpCoreState)
#define B (gPtpCoreState.gptp.bmca)
///\endcond

#define STEPS_REMOVED_MAX (255) ///< an Announce with stepsRemoved this high is discarded

// ---- priority vectors ----

/**
 * Compare two clockIdentities kept in wire order, as the numbers they are.
 */
static int compare_identities(uint64_t a, uint64_t b) {
    uint64_t ha = FLEXPTP_ntohll(a);
    uint64_t hb = FLEXPTP_ntohll(b);

    if (ha == hb) {
        return 0;
    }

    return (ha < hb) ? -1 : 1;
}

#define COMPARE_FIELD(a, b)                \
    if ((a) != (b)) {                      \
        return ((a) < (b)) ? -1 : 1;       \
    }

/**
 * IEEE 802.1AS-2020 10.3.5: the lower vector is the better one.
 *
 * @return <0 if a is better than b, >0 if worse, 0 if equal
 */
static int compare_vectors(const PtpGptpPriorityVector *a, const PtpGptpPriorityVector *b) {
    // the grandmaster's systemIdentity
    COMPARE_FIELD(a->priority1, b->priority1);
    COMPARE_FIELD(a->clockClass, b->clockClass);
    COMPARE_FIELD(a->clockAccuracy, b->clockAccuracy);
    COMPARE_FIELD(a->variance, b->variance);
    COMPARE_FIELD(a->priority2, b->priority2);

    int c = compare_identities(a->gmIdentity, b->gmIdentity);
    if (c != 0) {
        return c;
    }

    // then the path to it
    COMPARE_FIELD(a->stepsRemoved, b->stepsRemoved);

    c = compare_identities(a->senderIdentity, b->senderIdentity);
    if (c != 0) {
        return c;
    }

    COMPARE_FIELD(a->senderPort, b->senderPort);

    return 0;
}

/**
 * Our own systemIdentity, as the vector we would announce as grandmaster.
 */
static void own_vector(PtpGptpPriorityVector *v) {
    const PtpMasterProperties *c = &S.capabilities;

    v->priority1 = c->priority1;
    v->clockClass = c->grandmasterClockClass;
    v->clockAccuracy = c->grandmasterClockAccuracy;
    v->variance = c->grandmasterClockVariance;
    v->priority2 = c->priority2;
    v->gmIdentity = S.hwoptions.clockIdentity;
    v->stepsRemoved = 0;
    v->senderIdentity = S.hwoptions.clockIdentity;
    v->senderPort = PTP_PORT_ID;
}

/**
 * May we be grandmaster: allowed by the settings, the build and the profile,
 * and priority1 not 255 (IEEE 802.1AS-2020 8.6.2.1).
 */
static bool gm_capable(void) {
    return S.gptp.gmCapable &&
           PTP_ENABLE_MASTER_OPERATION &&
           !(S.profile.flags & PTP_PF_SLAVE_ONLY) &&
           (S.capabilities.priority1 != 255);
}

/**
 * announceReceiptTimeout of our own announce interval: how long a port that
 * just came up listens before it takes the grandmaster role.
 */
static uint32_t listen_ticks(void) {
    return PTP_GPTP_ANNOUNCE_RECEIPT_TIMEOUT * ptp_gptp_log_to_ticks(S.gptp.logAnnounce);
}

// ---- the grandmaster ----

static void set_grandmaster(uint64_t gm, const PtpGptpPriorityVector *v) {
    if (gm != B.gmIdentity) {
        // Taking over a received time base also happens with a disabled port.
        // Update once here, not again when that physical port becomes MASTER.
        if (B.gmIdentity != 0 && gm == S.hwoptions.clockIdentity) {
            ptp_gptp_new_time_base();
        } else if (gm == S.hwoptions.clockIdentity) {
            ptp_gptp_gm_period_start();
        }
        B.gmIdentity = gm;
        B.gmChanges++;

        // The lock held was to the previous grandmaster. An end station's one
        // port leaves or takes the slave role only with a grandmaster change
        // (to or from this system itself, or none), so this covers both.
        ptp_stats_master_changed();

        CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
        CLILOG(S.logging.bmca, "grandmaster %02x%02x%02x.%02x%02x.%02x%02x%02x\n",
               ((uint8_t *)&gm)[0], ((uint8_t *)&gm)[1], ((uint8_t *)&gm)[2], ((uint8_t *)&gm)[3],
               ((uint8_t *)&gm)[4], ((uint8_t *)&gm)[5], ((uint8_t *)&gm)[6], ((uint8_t *)&gm)[7]);
    }

    // the core's own view of the master: the servo's lock statistics and the CLI use it
    PtpMasterProperties *mp = &S.bmca.masterProps;

    if (gm == 0) {
        memset(mp, 0, sizeof(PtpMasterProperties));
        return;
    }

    mp->priority1 = v->priority1;
    mp->grandmasterClockClass = v->clockClass;
    mp->grandmasterClockAccuracy = v->clockAccuracy;
    mp->grandmasterClockVariance = v->variance;
    mp->priority2 = v->priority2;
    mp->grandmasterClockIdentity = gm;
    mp->localStepsRemoved = v->stepsRemoved;
    mp->currentUTCOffset = B.infoValid ? B.utcOffset : S.capabilities.currentUTCOffset;
    mp->timeSource = B.infoValid ? B.timeSource : S.capabilities.timeSource;
}

// ---- role selection ----

#ifdef FLEXPTP_PORTS

static int8_t sSlavePort = -1; ///< the port in the slave role, -1: none
static int8_t sClockPort = -1; ///< the port that steered the clock last

int ptp_gptp_bridge_slave_port(void) {
    return sSlavePort;
}

const uint64_t *ptp_gptp_bridge_path(uint16_t *pN) {
    if (sSlavePort < 0) {
        *pN = 0;
        return NULL;
    }

    const PtpGptpBmcaState *b = &gPtpPorts[sSlavePort].gptp.bmca;
    *pN = b->pathTraceN;

    return b->pathTrace;
}

static bool port_usable(void) {
    return S.gptp.linkUp && S.gptp.pdelay.asCapable;
}

/**
 * The current port takes over the clock. In a handover, from the port that followed the same grandmaster until now,
 * it goes on where that port was: the grandmaster's time is one time whichever port it comes in by, so the servo keeps
 * its state and takes the next Sync after that port's last one, and the lock earned against this grandmaster stays
 * (IEEE 802.1AS-2020 10.2.7, 10.2.13: SiteSyncSync passes on the SlavePort's information, and ClockSlaveSync does not
 * tell the ports apart). Otherwise it continues at the tuning the clock has, with a fresh servo.
 */
static void take_clock(bool handover) {
    if (sClockPort == gPtpPort) {
        return;
    }

    const PtpCoreState *from = (sClockPort >= 0) ? &gPtpPorts[sClockPort] : NULL;

    if (from != NULL) {
        S.hwclock = from->hwclock;
    }
    sClockPort = (int8_t)gPtpPort;

    S.slave.messaging.m2sState = SIdle;

    if (handover && (from != NULL)) {
        S.slave.prevSyncMa = from->slave.prevSyncMa;
        S.slave.prevSyncSl = from->slave.prevSyncSl;
        S.slave.prevTimeError = from->slave.prevTimeError;
        S.slave.fastCompState = from->slave.fastCompState;
        S.slave.fastCompCntr = from->slave.fastCompCntr;

        S.stats.filtTimeErr = from->stats.filtTimeErr;
        S.stats.filtAbsTimeErr = from->stats.filtAbsTimeErr;
        S.stats.locked = from->stats.locked;
        return;
    }

    S.slave.prevSyncMa = zeroTs;
    S.slave.prevSyncSl = zeroTs;
    S.slave.fastCompState = PTP_FC_IDLE;
    PTP_SERVO_RESET();
}

/**
 * One grandmaster for the bridge, then a role for every port (IEEE 802.1AS-2020 10.3.5, 10.3.13.1).
 */
void ptp_gptp_bmca_reselect(void) {
    uint8_t caller = gPtpPort;
    int8_t previous = sSlavePort;
    uint64_t previousGm = B.gmIdentity;
    int8_t slave = -1;

    PtpGptpPriorityVector best;
    own_vector(&best);
    bool haveGm = gm_capable();

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        if (!port_usable()) {
            // the information received went with the link
            B.infoValid = false;
        }
        if (!B.infoValid) {
            continue;
        }

        // the gmPathPriorityVector: one step more than the Announce says
        PtpGptpPriorityVector v = B.master;
        v.stepsRemoved++;

        if (!haveGm || (compare_vectors(&v, &best) < 0)) {
            best = v;
            haveGm = true;
            slave = (int8_t)gPtpPort;
        }
    }

    // the port that followed goes first: it knows the rate and phase of the grandmaster it leaves
    if (previous >= 0) {
        gPtpPort = (uint8_t)previous;
        set_grandmaster(haveGm ? best.gmIdentity : 0, &best);
    }

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        set_grandmaster(haveGm ? best.gmIdentity : 0, &best);

        if (slave >= 0) {
            const PtpGptpBmcaState *b = &gPtpPorts[slave].gptp.bmca;
            S.bmca.masterProps.currentUTCOffset = b->utcOffset;
            S.bmca.masterProps.timeSource = b->timeSource;
        }
        if (previous >= 0) {
            S.gptp.ownInfo = gPtpPorts[previous].gptp.ownInfo;
        }
    }

    if (slave != previous) {
        ptp_gptp_bridge_forget();
    }
    sSlavePort = slave;

    if (slave >= 0) {
        gPtpPort = (uint8_t)slave;
        take_clock((previous >= 0) && (best.gmIdentity == previousGm));
    }

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        PtpBmcaFsmState state = PTP_BMCA_MASTER;

        if (!port_usable()) {
            state = PTP_BMCA_DISABLED;
        } else if (!haveGm) {
            state = PTP_BMCA_LISTENING;
        } else if (slave == (int8_t)gPtpPort) {
            state = PTP_BMCA_SLAVE;
        } else {
            PtpGptpPriorityVector sent = best;
            sent.senderIdentity = S.hwoptions.clockIdentity;
            sent.senderPort = PTP_PORT_ID;

            // another way to the same grandmaster, at least as good as through us
            if (B.infoValid && (compare_vectors(&B.master, &sent) < 0)) {
                state = PTP_BMCA_PASSIVE;
            } else {
                B.infoValid = false;
            }
        }

        // A port that takes the slave role awaits its master's Syncs from now. Sync receipt timeout is a slave port
        // going without them for syncReceiptTimeout intervals (IEEE 802.1AS-2020 10.7.3.1); as a passive port it took
        // none, so the ticks counted since the last one it took are not that, and would age the master at once.
        if ((state == PTP_BMCA_SLAVE) && (S.bmca.state != PTP_BMCA_SLAVE)) {
            B.syncTmr = 0;
            B.syncPending = false;
        }

        bool wasMaster = (S.bmca.state == PTP_BMCA_MASTER);
        ptp_gptp_set_port_state(state);

        // a port that stays master tells about a new grandmaster at once
        if (wasMaster && (state == PTP_BMCA_MASTER) && (best.gmIdentity != previousGm)) {
            ptp_master_announce_now();
        }
    }

    gPtpPort = caller;
}

#else

void ptp_gptp_bmca_reselect(void) {
    PtpBmcaFsmState current = S.bmca.state;
    PtpBmcaFsmState state;

    PtpGptpPriorityVector own;
    own_vector(&own);

    if (!S.gptp.linkUp || !S.gptp.pdelay.asCapable) {
        // the information received went with the link
        B.infoValid = false;
        state = PTP_BMCA_DISABLED;
    } else if (B.infoValid && (compare_vectors(&B.master, &own) < 0)) {
        state = PTP_BMCA_SLAVE;
    } else if (gm_capable()) {
        state = PTP_BMCA_MASTER;
    } else {
        state = PTP_BMCA_LISTENING;
    }

    // a port that just came up listens before it takes the grandmaster role
    bool comingUp = (current != PTP_BMCA_MASTER) && (current != PTP_BMCA_SLAVE);
    if ((state == PTP_BMCA_MASTER) && comingUp && (B.listenTmr < listen_ticks())) {
        state = PTP_BMCA_LISTENING;
    }

    if ((state == PTP_BMCA_LISTENING) && (current != PTP_BMCA_LISTENING)) {
        B.listenTmr = 0;
    }

    // System GM selection is independent of the physical port role.
    // Without usable received information, the local vector remains eligible.
    switch (state) {
    case PTP_BMCA_SLAVE:
        set_grandmaster(B.master.gmIdentity, &B.master);
        break;
    case PTP_BMCA_MASTER:
        set_grandmaster(own.gmIdentity, &own);
        break;
    default:
        if (gm_capable()) {
            set_grandmaster(own.gmIdentity, &own);
        } else {
            set_grandmaster(0, NULL);
        }
        break;
    }

    ptp_gptp_set_port_state(state);
}

#endif

bool ptp_gptp_bmca_is_gm(void) {
    return (S.bmca.state == PTP_BMCA_MASTER) && (B.gmIdentity == S.hwoptions.clockIdentity);
}

// ---- timing ----

void ptp_gptp_bmca_reset(void) {
    memset(&B, 0, sizeof(B));

    B.masterLogAnnounce = S.gptp.logAnnounce;
    B.masterLogSync = S.gptp.logSync;

    set_grandmaster(0, NULL);
}

void ptp_gptp_bmca_tick(void) {
    PtpBmcaFsmState state = S.bmca.state;

    if (state == PTP_BMCA_LISTENING) {
        B.listenTmr++;

        // nothing better heard in time: the grandmaster role, if we may take it
        if (B.listenTmr == listen_ticks()) {
            ptp_gptp_bmca_reselect();
        }

        return;
    }

    // a passive port keeps the information of its master too, but takes no Syncs
    if (((state != PTP_BMCA_SLAVE) && (state != PTP_BMCA_PASSIVE)) || !B.infoValid) {
        return;
    }

    B.announceTmr++;
    B.syncTmr++;

    uint32_t announceLimit = PTP_GPTP_ANNOUNCE_RECEIPT_TIMEOUT * ptp_gptp_log_to_ticks(B.masterLogAnnounce);
    uint32_t syncLimit = PTP_GPTP_SYNC_RECEIPT_TIMEOUT * ptp_gptp_log_to_ticks(B.masterLogSync);

    bool announceLost = B.announceTmr > announceLimit;
    bool syncLost = (state == PTP_BMCA_SLAVE) && (B.syncTmr > syncLimit);

    if (!announceLost && !syncLost) {
        return;
    }

    if (announceLost) {
        B.announceTimeouts++;
    } else {
        B.syncTimeouts++;
    }

    CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
    CLILOG(S.logging.bmca, "%s receipt timeout: the master information is aged\n", announceLost ? "announce" : "sync");

    B.infoValid = false;
    ptp_gptp_bmca_reselect();
}

// ---- reception ----

/**
 * A received message's receipt time on our clock, in ns: its timestamp, or our clock now for a message the port gave
 * none.
 */
static int64_t receipt_ns(const RawPtpMessage *pRawMsg) {
    if ((pRawMsg->ts.sec != 0) || (pRawMsg->ts.nanosec != 0)) {
        return nsI(&pRawMsg->ts);
    }

    TimestampU now;
    PTP_HW_GET_TIME(&now);

    return (int64_t)nsU(&now);
}

/**
 * Has the announce receipt timeout instant of the master's last Announce passed at rxNs? The instant is
 * announceReceiptTimeout intervals of the master's Announce after that Announce's receipt (IEEE 802.1AS-2011 10.3.11
 * Figure 10-13, 10.6.3.2), and an Announce received at the instant does not refresh the port: the timeout wins the tie
 * (owner ruling 2026-11-05; Figure 10-13 ages at currentTime >= announceReceiptTimeoutTime). The heartbeat's
 * count ages the information when no Announce comes; this ages it when one comes at or past the instant, before the
 * heartbeat's next tick.
 *
 * At the instant is within PTP_GPTP_ANNOUNCE_TIE_NS before it: where the port stamps no general message, both receipt
 * times are software timestamps, and the kernel's receive latency is not the same for the two, so an Announce at the
 * instant could read just before it. Milan v1.2 4.2.6.2.3 Table 4.2 allows the timeout from 2.7 s at a 1 s interval.
 */
static bool announce_aged_at(int64_t rxNs) {
    if (B.announceRxNs == 0) {
        return false;
    }

    int64_t intervalNs = (B.masterLogAnnounce >= 0) ? (1000000000LL << B.masterLogAnnounce)
                                                     : (1000000000LL >> -B.masterLogAnnounce);

    return (rxNs - B.announceRxNs) >= (PTP_GPTP_ANNOUNCE_RECEIPT_TIMEOUT * intervalNs) - PTP_GPTP_ANNOUNCE_TIE_NS;
}

void ptp_gptp_bmca_announce_rx(const RawPtpMessage *pRawMsg, const PtpHeader *pHeader) {
    // a port that is not asCapable takes no Announce
    if (!S.gptp.linkUp || !S.gptp.pdelay.asCapable) {
        return;
    }

    const uint8_t *data = pRawMsg->data;
    uint32_t size = pHeader->messageLength;

    if (size < PTP_PCKT_SIZE_ANNOUNCE || size > pRawMsg->size || size > MAX_PTP_MSG_SIZE) {
        return;
    }

    // our own Announce, come back
    if (pHeader->clockIdentity == S.hwoptions.clockIdentity) {
        return;
    }

    PtpAnnounceBody ann;
    ptp_extract_announce_message(&ann, (void *)data);

    if (ann.localStepsRemoved >= STEPS_REMOVED_MAX) {
        CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
        CLILOG(S.logging.info, "Announce discarded: stepsRemoved %u\n", (unsigned)ann.localStepsRemoved);
        return;
    }

    // an Announce that has already passed through us is a loop
    uint16_t pathN = 0;
    uint16_t tlvLen = 0;
    const uint8_t *tlv = NULL;
    uint32_t offset = PTP_PCKT_SIZE_ANNOUNCE;

    while (offset < size) {
        if (size - offset < 4) {
            return;
        }
        uint16_t type = ptp_gptp_be16(data + offset);
        uint16_t length = ptp_gptp_be16(data + offset + 2);
        if (length > size - offset - 4) {
            return;
        }
        if (type == PTP_TLV_PATH_TRACE) {
            if (tlv != NULL || length % 8 != 0) {
                return;
            }
            tlv = data + offset;
            tlvLen = length;
        }
        offset += 4 + length;
    }

    if (tlv != NULL) {
        uint16_t n = tlvLen / 8;

        for (uint16_t i = 0; i < n; i++) {
            uint64_t id;
            memcpy(&id, tlv + 4 + 8 * i, 8);

            if (id == S.hwoptions.clockIdentity) {
                CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
                CLILOG(S.logging.info, "Announce discarded: our clockIdentity is in its path trace\n");
                return;
            }
        }
        pathN = n <= PTP_GPTP_PATH_TRACE_MAX ? n : 0;
    }

    // naming us grandmaster without a path through us: stale or looped too
    if (ann.grandmasterClockIdentity == S.hwoptions.clockIdentity) {
        return;
    }

    PtpGptpPriorityVector v = {
        .priority1 = ann.priority1,
        .clockClass = ann.grandmasterClockClass,
        .clockAccuracy = ann.grandmasterClockAccuracy,
        .variance = ann.grandmasterClockVariance,
        .priority2 = ann.priority2,
        .gmIdentity = ann.grandmasterClockIdentity,
        .stepsRemoved = ann.localStepsRemoved,
        .senderIdentity = pHeader->clockIdentity,
        .senderPort = pHeader->sourcePortID,
    };

    B.announceRx++;
    PTP_IUEV(PTP_UEV_ANNOUNCE_RECVED);

    int64_t rxNs = receipt_ns(pRawMsg);

    bool fromMaster = B.infoValid &&
                      (v.senderIdentity == B.master.senderIdentity) &&
                      (v.senderPort == B.master.senderPort);

    // the selected master's Announce at or past its timeout instant: the information aged first, and this Announce
    // is new information, as from any port (the port is grandmaster in between, and announces at once)
    if (fromMaster && announce_aged_at(rxNs)) {
        B.announceTimeouts++;

        CLILOG(S.logging.logid && S.logging.bmca, "[LOG-BMCA] ");
        CLILOG(S.logging.bmca, "announce receipt timeout at the Announce's receipt: the master information is aged\n");

        B.infoValid = false;
        ptp_gptp_bmca_reselect();
        fromMaster = false;
    }

    // the selected master's port updates its information, whatever it says;
    // another port replaces it only with better information
    if (!fromMaster && B.infoValid && (compare_vectors(&v, &B.master) >= 0)) {
        return;
    }

    B.master = v;
    B.infoValid = true;
    B.utcOffset = ann.currentUTCOffset;
    B.timeSource = ann.timeSource;
    B.flags = pHeader->flags;
    B.pathTraceN = pathN;
    if (pathN > 0) {
        memcpy(B.pathTrace, tlv + 4, pathN * sizeof(uint64_t));
    }
    B.pathTlv = (tlv != NULL);
    B.pathFull = (tlvLen / 8 > PTP_GPTP_PATH_TRACE_MAX);

    B.masterLogAnnounce = pHeader->logMessagePeriod;
    B.announceTmr = 0;
    B.announceRxNs = rxNs;

    if (!fromMaster) {
        // a new master: its Syncs are awaited from now
        B.syncTmr = 0;
        B.syncPending = false;
        B.masterLogSync = S.gptp.logSync;
    }

    ptp_gptp_bmca_reselect();
}

void ptp_gptp_bmca_sync_rx(RawPtpMessage *pRawMsg, PtpHeader *pHeader) {
    if ((S.bmca.state != PTP_BMCA_SLAVE) || !B.infoValid) {
        return;
    }

    // only from the port that sent the selected Announce
    if ((pHeader->clockIdentity != B.master.senderIdentity) ||
        (pHeader->sourcePortID != B.master.senderPort)) {
        return;
    }

    // sync information is a Sync and the Follow_Up of its sequenceId, before the next Sync and within the Sync's
    // interval, its followUpReceiptTimeoutTime (IEEE 802.1AS-2011 with Cor1, 11.2.13 Figure 11-6; an end station
    // measures it to the heartbeat): only that restarts syncReceiptTimeout; a Sync alone, a late Follow_Up or another
    // one's does not, and a bridge discards them
    if (pHeader->messageType == PTP_MT_Sync) {
        B.syncSeq = pHeader->sequenceID;
        B.syncLog = pHeader->logMessagePeriod;
        B.syncTick = S.ticks;
        B.syncRxNs = nsI(&pRawMsg->ts);
        B.syncPending = true;
        B.syncGmChanges = B.gmChanges;

        // the master's Sync interval paces the reverse sync
        if (B.masterLogSync != pHeader->logMessagePeriod) {
            B.masterLogSync = pHeader->logMessagePeriod;
            ptp_gptp_rsync_update();
        }

#ifdef FLEXPTP_PORTS
        // the servo takes every Sync taken here, also after a Follow_Up that was lost or discarded
        S.slave.messaging.m2sState = SIdle;
        ptp_gptp_bridge_sync(pRawMsg, pHeader);
#endif
    } else {
        bool matched = B.syncPending && (pHeader->sequenceID == B.syncSeq);

#ifdef FLEXPTP_PORTS
        // another Sync's Follow_Up leaves this Sync waiting for its own
        if (!matched) {
            return;
        }
        B.syncPending = false;
        if (nsI(&pRawMsg->ts) - B.syncRxNs >= (int64_t)ptp_gptp_log_to_us(B.syncLog) * 1000) {
            return;
        }
#else
        B.syncPending = false;
        matched = matched && ((S.ticks - B.syncTick) <= ptp_gptp_log_to_ticks(B.syncLog));
#endif
        if (matched) {
            B.syncTmr = 0;
        }

        // the Follow_Up information TLV: the grandmaster's rate and time base
        uint32_t size = MIN(pHeader->messageLength, pRawMsg->size);

        PtpGptpFollowUpInfo info;
        memset(&info, 0, sizeof(info));

        if (ptp_gptp_read_follow_up_info(pRawMsg->data, size, &info)) {
            if (S.gptp.fuInfo.valid && (info.gmTimeBaseIndicator != S.gptp.fuInfo.gmTimeBaseIndicator)) {
                CLILOG(S.logging.logid && S.logging.info, "[LOG-INFO] ");
                CLILOG(S.logging.info, "gmTimeBaseIndicator %u -> %u\n",
                       (unsigned)S.gptp.fuInfo.gmTimeBaseIndicator,
                       (unsigned)info.gmTimeBaseIndicator);
            }

            S.gptp.fuInfo = info;

            // the rate reported on taking over trusts sync information only
            if (matched) {
                ptp_gptp_source_rate(&info, pHeader->clockIdentity, pHeader->sourcePortID, B.syncGmChanges);
            }

            // rateRatio = (1 + cumulativeScaledRateOffset / 2^41) * neighborRateRatio
            double cumulative = 1.0 + (double)info.cumulativeScaledRateOffset / 2199023255552.0;
            double nrr = S.gptp.pdelay.nrrValid ? S.gptp.pdelay.nrr : 1.0;

            S.gptp.rateRatio = cumulative * nrr;
        }

        B.syncRx++;

#ifdef FLEXPTP_PORTS
        // before the servo, which may step the clock the residence time is measured on
        ptp_gptp_bridge_follow_up(pRawMsg, pHeader);
#endif
    }

    ptp_slave_process_message(pRawMsg, pHeader);
}
