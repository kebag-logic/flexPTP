/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include <stdio.h>
#include <flexptp/ptp_core.h>
#include <flexptp/event.h>
#include <flexptp/stats.h>
#include <flexptp/settings_interface.h>

PtpCoreState gPtpCoreState;
static uint64_t master = 1;
static unsigned locks, losses;

uint64_t ptp_get_current_master_clock_identity(void) { return master; }
void ptp_invoke_user_event_cb(PtpUserEventCode event)
{
    if (event == PTP_UEV_LOCKED) ++locks;
    if (event == PTP_UEV_UNLOCKED) ++losses;
}

static void samples(int phase_ns, unsigned count)
{
    while (count--) ptp_collect_stats(phase_ns);
}

int main(void)
{
    gPtpCoreState.slave.messaging.syncPeriodMs = 125;
    ptp_clear_stats();

    /* Phase crosses zero during acquisition. Every sample remains outside
     * the accuracy limit even as the signed average cancels. */
    samples(-3000, 40);
    samples(3000, 9);
    assert(!locks && !ptp_get_stats()->locked);
    for (unsigned i = 0; i < 80; ++i) {
        ptp_collect_stats(i % 2 ? 750 : -750);
        assert(!ptp_get_stats()->locked);
    }
    samples(-20, 100);
    assert(locks == 1 && losses == 0 && ptp_get_stats()->locked);
    samples(-300, 30);
    assert(losses == 1 && !ptp_get_stats()->locked);
    samples(20, 100);
    assert(locks == 2 && ptp_get_stats()->locked);
    master = 0;
    ptp_collect_stats(0);
    assert(losses == 2 && !ptp_get_stats()->locked);
    puts("PASS lock acquisition, sign reversal, phase loss and master loss");
}
