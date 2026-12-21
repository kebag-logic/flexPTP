/* SPDX-License-Identifier: MIT
 * The lock across grandmaster changes, through the real role selection
 * (gptp_bmca.c) and the real lock statistics (stats.c).
 *
 * The time errors are a board's own 1 s status samples around administrative
 * link flaps against a second board as grandmaster, fed at the Sync rate of
 * 8 per second with straight lines between the samples:
 *   loaded flap  -570 -348 -243 -171 -110 -75 -52 -37 -24 -15 -13 ns
 *   quiet flap   -135  -54   -8   11   10  18  -2 -13 -22 -21   1 ns
 * On the loaded flap that board reported locked with its port DISABLED and
 * itself as grandmaster, still locked on its first SLAVE sample (-570 ns),
 * unlocked a second later and locked again six seconds after that.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gptp_bmca.c"
#include "stats.h"

PtpCoreState gPtpCoreState;
static unsigned locks, losses, failures;

int flexptpd_printf(const char *fmt, ...) { (void)fmt; return 0; }
void ptp_gptp_new_time_base(void) {}
uint32_t ptp_gptp_log_to_ticks(int8_t logInterval) { (void)logInterval; return 32; }
void ptp_gptp_set_port_state(PtpBmcaFsmState state) { S.bmca.state = state; }
uint64_t ptp_get_current_master_clock_identity(void) { return S.bmca.masterProps.grandmasterClockIdentity; }
void ptp_invoke_user_event_cb(PtpUserEventCode event)
{
    if (event == PTP_UEV_LOCKED) ++locks;
    if (event == PTP_UEV_UNLOCKED) ++losses;
}

#define LIMIT_NS PTP_ACCURACY_LIMIT_NS
#define SYNCS_PER_S 8

static void check(bool ok, const char *what)
{
    if (!ok) {
        printf("FAIL %s\n", what);
        ++failures;
    }
}

static bool locked(void) { return ptp_get_stats()->locked; } /* what the status block reports */

static uint64_t identity(uint64_t eui64)
{
    return FLEXPTP_htonll(eui64); /* wire order */
}

/* The sync information the port hands on: to the slave, and to the rate reported on taking over as grandmaster. */
static unsigned sourceRates;
static int32_t sourceCsro;
static uint32_t sourceGmChanges; /* the grandmaster changes counted when the Sync of that Follow_Up came */

void ptp_slave_process_message(RawPtpMessage *pRawMsg, PtpHeader *pHeader) { (void)pRawMsg; (void)pHeader; }
void ptp_gptp_rsync_update(void) {}
static unsigned periods; /* periods as grandmaster started without a time base followed before */
void ptp_gptp_gm_period_start(void) { ++periods; }
void ptp_gptp_source_rate(const PtpGptpFollowUpInfo *pInfo, uint64_t sender, uint16_t senderPort,
                          uint32_t syncGmChanges)
{
    (void)sender;
    (void)senderPort;
    ++sourceRates;
    sourceCsro = pInfo->cumulativeScaledRateOffset;
    sourceGmChanges = syncGmChanges;
}

/* the Follow_Up information TLV, here just its cumulativeScaledRateOffset */
bool ptp_gptp_read_follow_up_info(const uint8_t *pData, uint32_t size, PtpGptpFollowUpInfo *pInfo)
{
    (void)size;
    pInfo->valid = true;
    memcpy(&pInfo->cumulativeScaledRateOffset, pData, sizeof(int32_t));
    return true;
}

/* A Sync or Follow_Up of the master port; a Follow_Up carrying csro. */
static void sync_info(uint8_t type, uint16_t seq, int32_t csro)
{
    RawPtpMessage m;
    PtpHeader h;
    memset(&m, 0, sizeof(m));
    memset(&h, 0, sizeof(h));
    h.messageType = type;
    h.clockIdentity = B.master.senderIdentity;
    h.sourcePortID = B.master.senderPort;
    h.sequenceID = seq;
    h.messageLength = m.size = 76;
    memcpy(m.data, &csro, sizeof(csro));
    ptp_gptp_bmca_sync_rx(&m, &h);
}

/* The other station's Announce, as the port holds it. */
static void announce(uint64_t gm, uint16_t steps)
{
    own_vector(&B.master);
    B.master.gmIdentity = gm;
    B.master.stepsRemoved = steps;
    B.master.senderIdentity = gm;
    B.infoValid = true;
    ptp_gptp_bmca_reselect();
}

static void set_link(bool up)
{
    S.gptp.linkUp = up;
    S.gptp.pdelay.asCapable = up;
    ptp_gptp_bmca_reselect();
}

/* Follow the samples, then hold the last for hold_s. Returns the syncs to the
 * lock, 0 if none. A lock reported before the error had stayed inside the
 * limit for a second, or one that does not hold, is a failure. */
static unsigned follow(const int *ns, unsigned n, unsigned hold_s, const char *name)
{
    unsigned inside = 0, at = 0, count = 0, lost = losses;
    bool was = locked();
    char what[160];

    for (unsigned i = 0; i + 1 < n + hold_s; ++i) {
        int a = ns[i < n ? i : n - 1], b = ns[i + 1 < n ? i + 1 : n - 1];
        for (unsigned k = 0; k < SYNCS_PER_S; ++k) {
            int d = a + (b - a) * (int)k / SYNCS_PER_S;
            ptp_collect_stats(d);
            ++count;
            inside = abs(d) < LIMIT_NS ? inside + 1 : 0;
            if (locked() && !was && !at) {
                at = count;
                snprintf(what, sizeof(what), "%s: locked at %d ns, %u syncs inside the limit", name, d, inside);
                check(inside >= SYNCS_PER_S, what);
            }
        }
    }
    snprintf(what, sizeof(what), "%s: unlocked %u times after the grandmaster was taken", name, losses - lost);
    check(losses == lost, what);
    return at;
}

int main(void)
{
    static const int loaded[] = {-570, -348, -243, -171, -110, -75, -52, -37, -24, -15, -13};
    static const int quiet[] = {-135, -54, -8, 11, 10, 18, -2, -13, -22, -21, 1};
    static const int settled[] = {7, -9, 12, -4};
    const uint64_t own = identity(0xdcbe04fffeb10ee4ULL), other = identity(0x044707fffe2dbffcULL),
                   third = identity(0x001122fffe334455ULL);
    unsigned at;

    S.hwoptions.clockIdentity = own;
    S.capabilities.priority1 = 248;
    S.capabilities.grandmasterClockClass = 248;
    S.capabilities.grandmasterClockAccuracy = 0xfe;
    S.capabilities.grandmasterClockVariance = 0x436a;
    S.capabilities.priority2 = 248;
    S.gptp.gmCapable = true;
    S.slave.messaging.syncPeriodMs = 1000 / SYNCS_PER_S;
    ptp_clear_stats();
    ptp_gptp_bmca_reset();

    /* its own grandmaster from the start: nothing to be locked to */
    set_link(true);
    check(B.gmIdentity == own && !locked() && !locks, "start: locked as its own grandmaster");
    check(periods == 1, "start: no new period as grandmaster");

    /* SLAVE to the other station, and settled */
    announce(other, 0);
    check(S.bmca.state == PTP_BMCA_SLAVE && B.gmIdentity == other, "start: not SLAVE to the other station");
    check(!locked(), "start: locked before any measurement");
    at = follow(settled, 4, 60, "start");
    check(at && locks == 1 && losses == 0, "start: no single lock");

    /* the same grandmaster, announced again and over a longer path: nothing happens to the lock */
    for (unsigned i = 0; i < 100; ++i) {
        uint32_t changes = B.gmChanges;
        announce(other, i % 2);
        follow(settled, 4, 0, "same grandmaster");
        check(locked() && B.gmChanges == changes, "same grandmaster: lock or change count moved");
    }
    check(locks == 1 && losses == 0, "same grandmaster: LOCKED or UNLOCKED counted");

    /* the loaded flap */
    set_link(false);
    check(S.bmca.state == PTP_BMCA_DISABLED && B.gmIdentity == own, "loaded flap: not DISABLED as its own grandmaster");
    check(!locked(), "loaded flap: locked with the port DISABLED, as its own grandmaster");
    check(losses == 1, "loaded flap: the lost grandmaster is not one UNLOCKED");
    set_link(true);
    check(!locked(), "loaded flap: locked with no grandmaster to follow");
    announce(other, 0);
    check(S.bmca.state == PTP_BMCA_SLAVE && B.gmIdentity == other, "loaded flap: not SLAVE again");
    check(!locked(), "loaded flap: locked on entering SLAVE, before any measurement");
    ptp_collect_stats(loaded[0]);
    check(!locked(), "loaded flap: locked at -570 ns");
    at = follow(loaded, 11, 30, "loaded flap");
    check(at && locks == 2 && losses == 1, "loaded flap: not one UNLOCKED and one LOCKED");
    check(at <= 10 * SYNCS_PER_S, "loaded flap: lock later than 10 s after entering SLAVE");
    printf("loaded flap: locked %.1f s after entering SLAVE\n", (double)at / SYNCS_PER_S);

    /* the quiet flap */
    set_link(false);
    check(!locked() && losses == 2, "quiet flap: the lost grandmaster is not one UNLOCKED");
    set_link(true);
    announce(other, 0);
    check(!locked(), "quiet flap: locked on entering SLAVE, before any measurement");
    at = follow(quiet, 11, 30, "quiet flap");
    check(at && locks == 3 && losses == 2, "quiet flap: not one UNLOCKED and one LOCKED");
    check(at <= 10 * SYNCS_PER_S, "quiet flap: lock later than 10 s after entering SLAVE");
    printf("quiet flap: locked %.1f s after entering SLAVE\n", (double)at / SYNCS_PER_S);

    /* another grandmaster through the same SlavePort */
    announce(third, 1);
    check(S.bmca.state == PTP_BMCA_SLAVE && B.gmIdentity == third, "new grandmaster: not followed");
    check(!locked() && losses == 3, "new grandmaster: the lock to the previous one was kept");
    at = follow(settled, 4, 30, "new grandmaster");
    check(at && locks == 4 && losses == 3, "new grandmaster: not one UNLOCKED and one LOCKED");

    /* only a Follow_Up matched to its Sync gives the grandmaster's rate reported on taking over; one with another
       sequenceId still reaches the slave as before */
    sync_info(PTP_MT_Sync, 7, 0);
    sync_info(PTP_MT_Follow_Up, 7, 1000);
    check(sourceRates == 1 && sourceCsro == 1000 && S.gptp.fuInfo.cumulativeScaledRateOffset == 1000,
          "sync information: a matched Follow_Up's rate not taken");
    check(sourceGmChanges == B.gmChanges, "sync information: not of the grandmaster followed when its Sync came");
    sync_info(PTP_MT_Follow_Up, 1007, -21990232);
    check(sourceRates == 1 && sourceCsro == 1000 && S.gptp.fuInfo.cumulativeScaledRateOffset == -21990232,
          "sync information: an unmatched Follow_Up's rate taken, or no longer handed to the slave");

    /* a Sync under one grandmaster, another announced through the same port before its Follow_Up: the Follow_Up's
       rate is handed on as of the grandmaster its Sync came under, not the one followed now */
    uint32_t syncChanges = B.gmChanges;
    sync_info(PTP_MT_Sync, 8, 0);
    announce(other, 1);
    check(B.gmIdentity == other && B.gmChanges == syncChanges + 1, "crossed grandmaster: not followed");
    sync_info(PTP_MT_Follow_Up, 8, -21990233);
    check(sourceRates == 2 && sourceCsro == -21990233 && sourceGmChanges == syncChanges,
          "crossed grandmaster: the Follow_Up's rate taken as of the grandmaster announced after its Sync");
    sync_info(PTP_MT_Sync, 9, 0);
    sync_info(PTP_MT_Follow_Up, 9, 999);
    check(sourceRates == 3 && sourceCsro == 999 && sourceGmChanges == B.gmChanges,
          "crossed grandmaster: the next Sync's rate not taken as of the grandmaster followed");
    at = follow(settled, 4, 30, "crossed grandmaster");
    check(at && locks == 5 && losses == 4, "crossed grandmaster: not one UNLOCKED and one LOCKED");

    /* the neighbor stops answering the peer delay mechanism: not asCapable, link up */
    S.gptp.pdelay.asCapable = false;
    ptp_gptp_bmca_reselect();
    check(!locked() && losses == 5, "not asCapable: still locked");

    if (failures) {
        printf("FAIL %u checks\n", failures);
        return 1;
    }
    puts("PASS the lock ends with its grandmaster and is earned again: no lock carried over, none before the error settles");
    return 0;
}
