// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_header_flags.c - the flagField (octets 6 and 7) of every message an
// 802.1AS port sends, as the bytes handed to the transmit queue. In a profile
// on IEEE 802.1AS-2011 (minorVersionPTP 0) ptpTimescale (0x0008) is set on
// Sync, Follow_Up, Pdelay_Req, Pdelay_Resp and Pdelay_Resp_Follow_Up, and
// nothing else changes; on IEEE 802.1AS-2020 (minorVersionPTP 1) the flags are
// those sent before, ptpTimescale on the Announce alone. The reverse sync's
// Sync and Follow_Up follow the edition too; an IEEE 1588 profile is left as
// it was. A change of edition on a running port reaches the next message sent,
// and a Follow_Up carries the edition of its Sync or Pdelay_Resp.

#include <inttypes.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>

#include "gptp_msg.c"
#include "common.c"
#include "master.c"
#include "gptp_pdelay.c"
#include "gptp_rsync.c"

static int failures = 0;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        char what_[200];                                     \
        snprintf(what_, sizeof(what_), __VA_ARGS__);         \
        if (cond) {                                          \
            printf("[PASS] %s\n", what_);                    \
        } else {                                             \
            printf("[FAIL] %s (%s:%d)\n", what_, __FILE__, __LINE__); \
            failures++;                                      \
        }                                                    \
    } while (0)

// ---- what the senders call outside the units under test ----

PtpCoreState gPtpCoreState;
const TimestampI zeroTs = {0, 0};

#define SENT_MAX (16)
static RawPtpMessage sSent[SENT_MAX]; // the messages handed to the transmit queue, in order
static unsigned sSentN;

bool ptp_transmit_enqueue(const RawPtpMessage *pMsg) {
    if (sSentN < SENT_MAX) {
        sSent[sSentN] = *pMsg;
    }
    sSentN++;
    return true;
}

bool ptp_aux_timer_set(uint32_t period_us) {
    (void)period_us;
    return true;
}

// the monotonic clock: a whole interval and more passes between two readings, so no Pdelay_Req is held
int64_t ptp_monotonic_ns(void) {
    static int64_t ns;
    ns += 2000000000;
    return ns;
}

bool ptp_pdelay_timer_set(int64_t at_ns) {
    (void)at_ns;
    return true;
}

// no TLV in the profile: the headers are what is tested
const PtpProfileTlvElement *ptp_tlv_chain_preset_get(const char *pName) {
    (void)pName;
    return NULL;
}

uint16_t ptp_tlv_insert(void *dst, const PtpProfileTlvElement *pad, PtpMessageType mt, uint16_t maxLen) {
    (void)dst;
    (void)pad;
    (void)mt;
    (void)maxLen;
    return 0;
}

void ptp_gptp_bmca_reselect(void) {
}

void ptp_gptp_publish_status(void) {
}

void ptp_invoke_user_event_cb(PtpUserEventCode uev) {
    (void)uev;
}

int flexptpd_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}

// ---- the messages ----

static const uint64_t OWN_ID = 0x0200000000000001ull;

static uint16_t flags_of(const RawPtpMessage *m) {
    return (uint16_t)((m->data[6] << 8) | m->data[7]);
}

/**
 * The profile: 802.1AS on edition `minor` (0: 2011, 1: 2020), or IEEE 1588 peer to peer.
 */
static void start(bool gptp, uint8_t minor) {
    memset(&S, 0, sizeof(S));
    S.hwoptions.clockIdentity = OWN_ID;
    S.profile.transportSpecific = gptp ? PTP_TSPEC_GPTP_8021AS : 0;
    S.profile.delayMechanism = PTP_DM_P2P;
    S.profile.transportType = PTP_TP_802_3;
    S.gptp.enabled = ptp_gptp_profile_is_gptp();
    S.gptp.linkUp = true;
    S.gptp.minorVersion = minor;
    sSentN = 0;
}

typedef struct {
    RawPtpMessage sync, followUp, pdelayReq, pdelayResp, pdelayRespFollowUp, announce, rsyncSync, rsyncFollowUp;
} Sent;

// the one message sent since `before`
static RawPtpMessage last_sent(unsigned before, const char *what) {
    if (sSentN != before + 1) {
        printf("[FAIL] %s: %u messages sent, not one\n", what, sSentN - before);
        failures++;
    }
    return sSent[(sSentN - 1) % SENT_MAX];
}

/**
 * Every message of a port in the profile: each sender fills its own header, the Follow_Ups from their Sync's egress.
 */
static void send_all(Sent *pS) {
    unsigned n;

    ptp_master_init();

    n = sSentN;
    ptp_send_sync_message();
    pS->sync = last_sent(n, "Sync");

    n = sSentN;
    pS->sync.ts = (TimestampI){1000, 1};
    pS->sync.pTxCb(&pS->sync);
    pS->followUp = last_sent(n, "Follow_Up");

    n = sSentN;
    ptp_send_announce_message();
    pS->announce = last_sent(n, "Announce");

    n = sSentN;
    ptp_gptp_pdelay_reset();
    ptp_gptp_pdelay_tick();
    pS->pdelayReq = last_sent(n, "Pdelay_Req");

    // the neighbour's request, answered with the Pdelay_Resp, and its Follow_Up from the response's egress
    RawPtpMessage req = pS->pdelayReq;
    memcpy(req.data + 20, (const uint8_t[8]){0x02, 0, 0, 0, 0, 0, 0, 0xfe}, 8);
    req.ts = (TimestampI){1000, 2};

    n = sSentN;
    ptp_send_pdelay_resp(&req);
    pS->pdelayResp = last_sent(n, "Pdelay_Resp");

    n = sSentN;
    pS->pdelayResp.ts = (TimestampI){1000, 3};
    ptp_send_pdelay_resp_follow_up(&pS->pdelayResp);
    pS->pdelayRespFollowUp = last_sent(n, "Pdelay_Resp_Follow_Up");

    if (!S.gptp.enabled) {
        return;
    }

    S.gptp.rsync.enabled = true;
    S.gptp.rsync.domain = 1;
    S.gptp.rsync.ratePct = 90;
    ptp_gptp_rsync_update();

    n = sSentN;
    ptp_gptp_rsync_send();
    pS->rsyncSync = last_sent(n, "reverse Sync");

    n = sSentN;
    pS->rsyncSync.ts = (TimestampI){1000, 4};
    pS->rsyncSync.pTxCb(&pS->rsyncSync);
    pS->rsyncFollowUp = last_sent(n, "reverse Follow_Up");
}

// ---- the cases ----

static const struct {
    const char *what;
    size_t at;
    uint16_t flags2011, flags2020;
} MSGS[] = {
    {"Sync", offsetof(Sent, sync), 0x0208, 0x0200},
    {"Follow_Up", offsetof(Sent, followUp), 0x0008, 0x0000},
    {"Pdelay_Req", offsetof(Sent, pdelayReq), 0x0008, 0x0000},
    {"Pdelay_Resp", offsetof(Sent, pdelayResp), 0x0208, 0x0200},
    {"Pdelay_Resp_Follow_Up", offsetof(Sent, pdelayRespFollowUp), 0x0008, 0x0000},
    {"reverse Sync", offsetof(Sent, rsyncSync), 0x0208, 0x0200},
    {"reverse Follow_Up", offsetof(Sent, rsyncFollowUp), 0x0008, 0x0000},
};

static const RawPtpMessage *msg_at(const Sent *pS, size_t at) {
    return (const RawPtpMessage *)((const uint8_t *)pS + at);
}

static void test_editions(void) {
    Sent s2011, s2020;

    start(true, 0);
    send_all(&s2011);
    start(true, 1);
    send_all(&s2020);

    for (size_t i = 0; i < sizeof(MSGS) / sizeof(MSGS[0]); i++) {
        const RawPtpMessage *a = msg_at(&s2011, MSGS[i].at);
        const RawPtpMessage *b = msg_at(&s2020, MSGS[i].at);

        CHECK(flags_of(a) == MSGS[i].flags2011, "802.1AS-2011: %s flags 0x%04x (want 0x%04x)", MSGS[i].what,
              flags_of(a), MSGS[i].flags2011);
        CHECK(flags_of(b) == MSGS[i].flags2020, "802.1AS-2020: %s flags 0x%04x (want 0x%04x)", MSGS[i].what,
              flags_of(b), MSGS[i].flags2020);

        // the same message but for the minorVersionPTP nibble and ptpTimescale
        bool same = (a->size == b->size) && (a->size > 8);
        for (uint32_t k = 0; same && (k < a->size); k++) {
            uint8_t mask = (k == 1) ? 0x0f : (k == 7) ? (uint8_t)~0x08 : 0xff;
            same = ((a->data[k] ^ b->data[k]) & mask) == 0;
        }
        CHECK(same && (a->data[1] == 0x02) && (b->data[1] == 0x12),
              "%s: the 802.1AS-2011 bytes are the 802.1AS-2020 ones but for minorVersionPTP and ptpTimescale",
              MSGS[i].what);
    }

    // the Announce sets ptpTimescale in either edition
    CHECK((flags_of(&s2011.announce) & 0x0008) && (flags_of(&s2011.announce) == flags_of(&s2020.announce)),
          "Announce: flags 0x%04x and 0x%04x, ptpTimescale in either edition", flags_of(&s2011.announce),
          flags_of(&s2020.announce));
}

// an IEEE 1588 profile: the 802.1AS edition set changes none of its bytes
static void test_ieee1588(void) {
    static const char *const what[] = {"Sync", "Follow_Up", "Pdelay_Resp", "Pdelay_Resp_Follow_Up"};
    Sent a, b;

    start(false, 0);
    send_all(&a);
    start(false, 1);
    send_all(&b);

    const RawPtpMessage *ma[] = {&a.sync, &a.followUp, &a.pdelayResp, &a.pdelayRespFollowUp};
    const RawPtpMessage *mb[] = {&b.sync, &b.followUp, &b.pdelayResp, &b.pdelayRespFollowUp};

    for (size_t i = 0; i < sizeof(what) / sizeof(what[0]); i++) {
        CHECK(ma[i]->size == mb[i]->size && !memcmp(ma[i]->data, mb[i]->data, ma[i]->size) && !(flags_of(ma[i]) & 0x0008),
              "IEEE 1588: %s flags 0x%04x, the same bytes with either 802.1AS edition set", what[i], flags_of(ma[i]));
    }
}

static void check_pair(unsigned i, const char *first, const RawPtpMessage *a, const char *second,
                       const RawPtpMessage *b, uint8_t ed, uint16_t twoStep) {
    uint16_t want = (uint16_t)(twoStep | (ed == 0 ? 0x0008 : 0));

    CHECK(a->data[1] == (uint8_t)((ed << 4) | 2) && flags_of(a) == want,
          "live %u: %s minorVersionPTP %u flags 0x%04x (want %u, 0x%04x)", i, first, a->data[1] >> 4,
          flags_of(a), ed, want);
    CHECK(b->data[1] == a->data[1] && flags_of(b) == (flags_of(a) & 0x0008) &&
              b->data[30] == a->data[30] && b->data[31] == a->data[31],
          "live %u: %s minorVersionPTP %u flags 0x%04x, the edition of its %s (sequenceId %u)",
          i, second, b->data[1] >> 4, flags_of(b), first,
          (unsigned)((a->data[30] << 8) | a->data[31]));
}

/**
 * A running port, the edition changed between messages and between each Sync or Pdelay_Resp and its Follow_Up,
 * with no reset: every message carries the edition set when it is sent, and a Follow_Up that of its Sync or
 * Pdelay_Resp.
 */
static void test_live_switch(void) {
    static const uint8_t EDITIONS[] = {0, 1, 1, 0, 1, 0, 0};
    unsigned n;

    start(true, 0);
    ptp_master_init();

    S.gptp.rsync.enabled = true;
    S.gptp.rsync.domain = 1;
    S.gptp.rsync.ratePct = 90;
    ptp_gptp_rsync_update();

    n = sSentN;
    ptp_gptp_pdelay_reset();
    ptp_gptp_pdelay_tick();
    RawPtpMessage req = last_sent(n, "Pdelay_Req");
    memcpy(req.data + 20, (const uint8_t[8]){0x02, 0, 0, 0, 0, 0, 0, 0xfe}, 8);
    req.ts = (TimestampI){1000, 2};

    for (unsigned i = 0; i < sizeof(EDITIONS) / sizeof(EDITIONS[0]); i++) {
        sSentN = 0;
        uint8_t ed = EDITIONS[i];
        uint8_t other = !ed;

        S.gptp.minorVersion = ed;

        n = sSentN;
        ptp_send_announce_message();
        RawPtpMessage an = last_sent(n, "Announce");
        CHECK(an.data[1] == (uint8_t)((ed << 4) | 2) && (flags_of(&an) & 0x0008),
              "live %u: Announce minorVersionPTP %u, flags 0x%04x", i, an.data[1] >> 4, flags_of(&an));

        n = sSentN;
        ptp_send_sync_message();
        RawPtpMessage sy = last_sent(n, "Sync");
        S.gptp.minorVersion = other;  // the setting changes between the Sync and its Follow_Up
        sy.ts = (TimestampI){1000, 1};
        n = sSentN;
        sy.pTxCb(&sy);
        RawPtpMessage fu = last_sent(n, "Follow_Up");
        check_pair(i, "Sync", &sy, "Follow_Up", &fu, ed, 0x0200);
        S.gptp.minorVersion = ed;

        n = sSentN;
        ptp_send_pdelay_resp(&req);
        RawPtpMessage rs = last_sent(n, "Pdelay_Resp");
        S.gptp.minorVersion = other;
        rs.ts = (TimestampI){1000, 3};
        n = sSentN;
        ptp_send_pdelay_resp_follow_up(&rs);
        RawPtpMessage rfu = last_sent(n, "Pdelay_Resp_Follow_Up");
        check_pair(i, "Pdelay_Resp", &rs, "Pdelay_Resp_Follow_Up", &rfu, ed, 0x0200);
        S.gptp.minorVersion = ed;

        n = sSentN;
        ptp_gptp_rsync_send();
        RawPtpMessage rsy = last_sent(n, "reverse Sync");
        S.gptp.minorVersion = other;
        rsy.ts = (TimestampI){1000, 4};
        n = sSentN;
        rsy.pTxCb(&rsy);
        RawPtpMessage rfu2 = last_sent(n, "reverse Follow_Up");
        check_pair(i, "reverse Sync", &rsy, "reverse Follow_Up", &rfu2, ed, 0x0200);
    }
}

int main(void) {
    test_editions();
    test_ieee1588();
    test_live_switch();

    printf("test_header_flags: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
