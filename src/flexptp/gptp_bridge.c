/* (C) Kebag-Logic, 2026 */

// The Sync relay of an IEEE 802.1AS time-aware bridge (IEEE 802.1AS-2020
// 10.3.1, 11.2.14, 11.2.15), between ports on one clock. A Sync received on
// the slave port goes out on every master port at its receipt, and each
// Follow_Up after the grandmaster's. The Follow_Up carries the
// grandmaster's preciseOriginTimestamp unchanged; its correctionField
// grows by the delay of the link the Sync came over and the time from its
// receipt to its departure, both in the grandmaster's time. When the next
// Sync does not come, a master port sends the last information again about
// every Sync interval until the slave port gives its grandmaster up (IEEE
// 802.1AS-2011 10.2.11 Figure 10-8).
//
// The roles of the ports are selected in gptp_bmca.c.

#include "gptp.h"

#ifdef FLEXPTP_PORTS

#include <math.h>
#include <string.h>

#include "msg_utils.h"
#include "ptp_core.h"
#include "ptp_defs.h"
#include "task_ptp.h"
#include "timeutils.h"

///\cond 0
#define S (gPtpCoreState)
///\endcond

#define TWO_POW_41 (2199023255552.0) ///< scale of cumulativeScaledRateOffset

typedef struct {
    bool sent;    ///< the Sync has gone out, its Follow_Up has not
    bool repeat;  ///< the Sync repeats the last information: its Follow_Up goes at once
    uint16_t seq; ///< its sequenceId on this port
    int64_t tx;   ///< its departure [ns]
} RelayPort;

static struct {
    bool pending; ///< a Sync awaits its Follow_Up
    uint16_t seq; ///< its sequenceId, the grandmaster side's
    int64_t rx;   ///< its receipt [ns]
    int64_t cf;   ///< its correctionField, scaled ns
    RelayPort port[FLEXPTP_PORTS];
} sRelay;

/** The last Sync and Follow_Up of the grandmaster. */
static struct {
    bool valid;
    uint8_t origin[PTP_TIMESTAMP_LENGTH]; ///< the preciseOriginTimestamp, as it came
    int64_t rx;                           ///< the receipt of the Sync [ns]
    int64_t cf;                           ///< both correctionFields, scaled ns
    double linkDelay;                     ///< of the link it came over, in our time [ns]
    double rateRatio;                     ///< the grandmaster's clock over ours
    PtpGptpFollowUpInfo info;
} sLast;

static int64_t scaled_correction(const PtpHeader *pHeader) {
    return (int64_t)((pHeader->correction_ns << 16) | (pHeader->correction_subns & 0xFFFF));
}

static void relay_send_follow_up(void) {
    const RelayPort *p = &sRelay.port[gPtpPort];
    int64_t correction = sLast.cf + (int64_t)llround(sLast.rateRatio * ((double)(p->tx - sLast.rx) + sLast.linkDelay) * 65536.0);

    PtpHeader h;
    ptp_gptp_fill_header(&h,
                         PTP_MT_Follow_Up,
                         PTP_PCKT_SIZE_FOLLOW_UP + PTP_GPTP_FOLLOW_UP_INFO_TLV_LEN,
                         S.profile.domainNumber,
                         p->seq,
                         S.gptp.logSync);
    h.correction_ns = (uint64_t)(correction >> 16);
    h.correction_subns = (uint32_t)(correction & 0xFFFF);

    RawPtpMessage msg;
    memset(&msg, 0, sizeof(msg));
    ptp_construct_binary_header(msg.data, &h);
    memcpy(msg.data + PTP_HEADER_LENGTH, sLast.origin, PTP_TIMESTAMP_LENGTH);
    ptp_gptp_write_follow_up_info(msg.data + PTP_PCKT_SIZE_FOLLOW_UP, &sLast.info);

    msg.size = h.messageLength;
    msg.tag = RPMT_RANDOM;
    msg.tx_dm = PTP_DM_P2P;
    msg.tx_mc = PTP_MC_GENERAL;
    msg.tx_mt = PTP_MT_Follow_Up;
    msg.ttl = FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS;

    ptp_transmit_enqueue(&msg);
}

static void relay_sent(const RawPtpMessage *pMsg) {
    RelayPort *p = &sRelay.port[gPtpPort];

    p->tx = nsI(&pMsg->ts);
    if (p->repeat) {
        relay_send_follow_up();
    } else {
        p->sent = true;
    }
}

static void relay_send_sync(bool repeat) {
    RelayPort *p = &sRelay.port[gPtpPort];

    p->sent = false;
    p->repeat = repeat;
    p->seq = S.master.messaging.syncSequenceID++;
    S.master.syncTmr = 0;

    PtpHeader h;
    ptp_gptp_fill_header(&h, PTP_MT_Sync, PTP_PCKT_SIZE_SYNC, S.profile.domainNumber, p->seq, S.gptp.logSync);
    h.flags.PTP_TWO_STEP = true;

    RawPtpMessage msg;
    memset(&msg, 0, sizeof(msg));
    ptp_construct_binary_header(msg.data, &h);

    msg.size = PTP_PCKT_SIZE_SYNC;
    msg.tag = RPMT_RANDOM;
    msg.pTxCb = relay_sent;
    msg.tx_dm = PTP_DM_P2P;
    msg.tx_mc = PTP_MC_EVENT;
    msg.tx_mt = PTP_MT_Sync;
    msg.ttl = FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS;

    ptp_transmit_enqueue(&msg);
}

void ptp_gptp_bridge_sync(const RawPtpMessage *pRawMsg, const PtpHeader *pHeader) {
    uint8_t slave = gPtpPort;

    sRelay.pending = pHeader->flags.PTP_TWO_STEP;
    sRelay.seq = pHeader->sequenceID;
    sRelay.rx = nsI(&pRawMsg->ts);
    sRelay.cf = scaled_correction(pHeader);

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        sRelay.port[gPtpPort].sent = false;

        if (!sRelay.pending || (gPtpPort == slave) || !S.master.enabled || S.gptp.syncStopped) {
            continue;
        }

        // not faster than this port's Sync interval
        if (S.master.syncTmr < (S.master.syncTickPeriod + 1) / 2) {
            continue;
        }

        relay_send_sync(false);
    }

    gPtpPort = slave;
}

void ptp_gptp_bridge_follow_up(const RawPtpMessage *pRawMsg, const PtpHeader *pHeader) {
    if (!sRelay.pending || (pHeader->sequenceID != sRelay.seq)) {
        return;
    }
    sRelay.pending = false;

    uint8_t slave = gPtpPort;
    double nrr = S.gptp.pdelay.nrrValid ? S.gptp.pdelay.nrr : 1.0;
    double rate = S.gptp.rateRatio;

    if (!isfinite(rate) || rate <= 0.0) {
        sLast.valid = false;
        return;
    }
    double scaled = (rate - 1.0) * TWO_POW_41;

    memcpy(sLast.origin, pRawMsg->data + PTP_HEADER_LENGTH, PTP_TIMESTAMP_LENGTH);
    sLast.rx = sRelay.rx;
    sLast.cf = sRelay.cf + scaled_correction(pHeader);
    sLast.linkDelay = (double)S.gptp.pdelay.meanLinkDelay / nrr;
    sLast.rateRatio = rate;
    sLast.info = S.gptp.fuInfo;
    sLast.info.cumulativeScaledRateOffset = scaled >= INT32_MAX ? INT32_MAX
                                          : scaled <= INT32_MIN ? INT32_MIN
                                                                : (int32_t)floor(scaled);
    sLast.valid = true;

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        if (sRelay.port[gPtpPort].sent) {
            sRelay.port[gPtpPort].sent = false;
            relay_send_follow_up();
        }
    }

    gPtpPort = slave;
}

void ptp_gptp_bridge_repeat(void) {
    // The first tick may come right after the last Sync, so one tick more than the interval is no margin for a next
    // Sync with jitter: a repeat just before it would keep it back. Between repeats one tick more is right: the
    // grandmaster's Syncs, when they come again, then meet a port that is ready for one.
    uint32_t wait = S.master.syncTickPeriod + (sRelay.port[gPtpPort].repeat ? 1 : 2);

    if (sLast.valid && (S.master.syncTmr >= wait)) {
        relay_send_sync(true);
    }
}

void ptp_gptp_bridge_forget(void) {
    sLast.valid = false;
}

/**
 * Give up what spans a step of the clock, on every port.
 *
 * @param step how far the clock went [ns], NULL: not known exactly
 */
static void bridge_clock_changed(const int64_t *step) {
    uint8_t caller = gPtpPort;

    sRelay.pending = false;
    sLast.valid = false;

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        PtpGptpPdelayState *pd = &S.gptp.pdelay;

        pd->inFlight = false;
        S.gptp.bmca.announceRxNs = 0;

        if (step != NULL && !pd->nrrValid) {
            // t4 is on our clock, t3 on the neighbour's. Only for a port still without a rate: the servo corrects our
            // rate just before a step, and the pairs from before give the old one.
            for (uint8_t i = 0; i < PTP_GPTP_NRR_WINDOW + 1; i++) {
                nsToTsI(&pd->ratePts[i].t4, nsI(&pd->ratePts[i].t4) + *step);
            }
        } else {
            pd->ratePtsN = 0;
            pd->ratePtsHead = 0;
        }
    }

    gPtpPort = caller;
}

void ptp_gptp_bridge_clock_stepped(void) {
    bridge_clock_changed(NULL);
}

void ptp_gptp_bridge_clock_stepped_by(int64_t ns) {
    bridge_clock_changed(&ns);
}

#endif
