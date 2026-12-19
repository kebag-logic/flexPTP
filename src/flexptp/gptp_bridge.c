/* (C) Kebag-Logic, 2026 */

// The Sync relay of an IEEE 802.1AS time-aware bridge (IEEE 802.1AS-2020
// 10.3.1, 11.2.14, 11.2.15), between ports on one clock. A Sync received on
// the slave port goes out on every master port at its receipt, and each
// Follow_Up after the grandmaster's. The Follow_Up carries the
// grandmaster's preciseOriginTimestamp unchanged; its correctionField
// grows by the delay of the link the Sync came over and the time from its
// receipt to its departure, both in the grandmaster's time.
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
    bool sent;     ///< the Sync has gone out, its Follow_Up has not
    uint16_t seq;  ///< its sequenceId on this port
    TimestampI tx; ///< its departure
    uint32_t tick; ///< the tick it went out at
} RelayPort;

static struct {
    bool pending;  ///< a Sync awaits its Follow_Up
    uint16_t seq;  ///< its sequenceId, the grandmaster side's
    TimestampI rx; ///< its receipt
    int64_t cf;    ///< its correctionField, scaled ns
    RelayPort port[FLEXPTP_PORTS];
} sRelay;

static int64_t scaled_correction(const PtpHeader *pHeader) {
    return (int64_t)((pHeader->correction_ns << 16) | (pHeader->correction_subns & 0xFFFF));
}

static void relay_sent(const RawPtpMessage *pMsg) {
    RelayPort *p = &sRelay.port[gPtpPort];

    p->tx = pMsg->ts;
    p->sent = true;
}

static void relay_send_sync(void) {
    RelayPort *p = &sRelay.port[gPtpPort];

    p->seq = S.master.messaging.syncSequenceID++;
    p->tick = S.ticks;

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
    sRelay.rx = pRawMsg->ts;
    sRelay.cf = scaled_correction(pHeader);

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        RelayPort *p = &sRelay.port[gPtpPort];

        p->sent = false;

        if (!sRelay.pending || (gPtpPort == slave) || !S.master.enabled || S.gptp.syncStopped) {
            continue;
        }

        // not faster than this port's Sync interval
        if ((S.ticks - p->tick) < (S.master.syncTickPeriod + 1) / 2) {
            continue;
        }

        relay_send_sync();
    }

    gPtpPort = slave;
}

static void relay_send_follow_up(const RawPtpMessage *pRawMsg, int64_t correction, const PtpGptpFollowUpInfo *pInfo) {
    PtpHeader h;
    ptp_gptp_fill_header(&h,
                         PTP_MT_Follow_Up,
                         PTP_PCKT_SIZE_FOLLOW_UP + PTP_GPTP_FOLLOW_UP_INFO_TLV_LEN,
                         S.profile.domainNumber,
                         sRelay.port[gPtpPort].seq,
                         S.gptp.logSync);
    h.correction_ns = (uint64_t)(correction >> 16);
    h.correction_subns = (uint32_t)(correction & 0xFFFF);

    RawPtpMessage msg;
    memset(&msg, 0, sizeof(msg));
    ptp_construct_binary_header(msg.data, &h);

    // the preciseOriginTimestamp, as it came
    memcpy(msg.data + PTP_HEADER_LENGTH, pRawMsg->data + PTP_HEADER_LENGTH, PTP_TIMESTAMP_LENGTH);
    ptp_gptp_write_follow_up_info(msg.data + PTP_PCKT_SIZE_FOLLOW_UP, pInfo);

    msg.size = h.messageLength;
    msg.tag = RPMT_RANDOM;
    msg.tx_dm = PTP_DM_P2P;
    msg.tx_mc = PTP_MC_GENERAL;
    msg.tx_mt = PTP_MT_Follow_Up;
    msg.ttl = FLEXPTP_RANDOM_TAGGED_MESSAGE_TTL_TICKS;

    ptp_transmit_enqueue(&msg);
}

void ptp_gptp_bridge_follow_up(const RawPtpMessage *pRawMsg, const PtpHeader *pHeader) {
    if (!sRelay.pending || (pHeader->sequenceID != sRelay.seq)) {
        return;
    }
    sRelay.pending = false;

    uint8_t slave = gPtpPort;
    double rateRatio = S.gptp.rateRatio; // the grandmaster's clock over ours
    double nrr = S.gptp.pdelay.nrrValid ? S.gptp.pdelay.nrr : 1.0;
    double linkDelay = (double)S.gptp.pdelay.meanLinkDelay / nrr; // in our time

    PtpGptpFollowUpInfo info = S.gptp.fuInfo;
    info.cumulativeScaledRateOffset = (int32_t)floor((rateRatio - 1.0) * TWO_POW_41);

    int64_t received = sRelay.cf + scaled_correction(pHeader);

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        RelayPort *p = &sRelay.port[gPtpPort];

        if (!p->sent) {
            continue;
        }
        p->sent = false;

        TimestampI residence;
        subTime(&residence, &p->tx, &sRelay.rx);

        double added = rateRatio * ((double)nsI(&residence) + linkDelay);
        relay_send_follow_up(pRawMsg, received + (int64_t)llround(added * 65536.0), &info);
    }

    gPtpPort = slave;
}

void ptp_gptp_bridge_clock_stepped(void) {
    uint8_t caller = gPtpPort;

    sRelay.pending = false;

    for (gPtpPort = 0; gPtpPort < FLEXPTP_PORTS; gPtpPort++) {
        PtpGptpPdelayState *pd = &S.gptp.pdelay;

        pd->inFlight = false;
        pd->ratePtsN = 0;
        pd->ratePtsHead = 0;
        S.gptp.bmca.announceRxNs = 0;
    }

    gPtpPort = caller;
}

#endif
