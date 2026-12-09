#include "stats.h"

#include <memory.h>
#include <math.h>

#include "event.h"
#include "ptp_core.h"
#include "ptp_defs.h"
#include "settings_interface.h"


///\cond 0
#define S (gPtpCoreState)
///\endcond

// Nothing is known yet about the time error against the master: the lock is
// earned from here, by measurements alone.
static void lock_unknown(void) {
	S.stats.filtTimeErr = 100 * PTP_ACCURACY_LIMIT_NS; // prevent strange LOCKED-UNLOCKED-LOCKED series when starting up
	S.stats.filtAbsTimeErr = S.stats.filtTimeErr;
}

// set the locked state, and tell of a change once
static void set_locked(bool locked) {
	// print "[LOG-LCKD]" only once
	bool lockStateChanged = (locked != S.stats.locked);
	CLILOG(S.logging.logid && S.logging.locked && lockStateChanged, "[LOG-LCKD] ");
	CLILOG(S.logging.locked && lockStateChanged, "PTP %s!\n", locked ? "LOCKED" : "DIVERGED");

	// invoke LOCKED/UNLOCKED event
	if (locked != S.stats.locked) {
		PTP_IUEV(locked ? PTP_UEV_LOCKED : PTP_UEV_UNLOCKED);
	}

	S.stats.locked = locked;
}

// clear statistics
void ptp_clear_stats() {
	memset(&S.stats, 0, sizeof(PtpStats));
	lock_unknown();
}

// The lock is a statement about one master: that the measured time error
// against it has settled under the accuracy limit. IEEE 802.1AS defines no
// such state; it gives the measurements a lock can stand on, and only while
// following a grandmaster: the SlavePort's synchronization information
// reaches ClockSlaveSync (IEEE 802.1AS-2011 10.2.6, 10.2.12), and a system
// that is the grandmaster itself, or whose port is not asCapable (10.2.4.1),
// has no SlavePort and measures nothing. A new grandmaster is a new time
// base, which may differ in phase and frequency (10.2.3 lastGmPhaseChange,
// lastGmFreqChange; a discontinuity to IEEE 1722-2016 4.4.4.7 as well), so
// what was measured against the previous one says nothing about it.
//
// So with the grandmaster the lock ends at once (one UNLOCKED if it was
// held), and it is earned again as it is after a start: never carried from
// one grandmaster to the next, never held without a grandmaster to follow.
// The CLOCK_DOMAIN counters LOCKED and UNLOCKED of Milan v1.2 5.4.2.25
// (IEEE 1722.1-2021 Table 7-154) count these transitions on a board whose
// media clock follows gPTP, so a lock carried over and then corrected would
// show there as an unlock that never happened.
void ptp_stats_master_changed() {
	lock_unknown();
	set_locked(false);
}

// get statistics
const PtpStats* ptp_get_stats() {
	return &S.stats;
}
// filter parameters for statistics calculation
// WARNING: Data calculation won't be totally accurate due to unvertain sampling time!

#define PTP_TE_FILT_Fc_HZ (0.1) ///< Cutoff frequency (Hz)

// collect statistics
void ptp_collect_stats(int64_t d) {
	double a = exp(-PTP_TE_FILT_Fc_HZ * 2 * M_PI * (S.slave.messaging.syncPeriodMs / 1000.0));

	// performing time error filtering
	double y_prev = S.stats.filtTimeErr, y;
	y = a * y_prev + (1 - a) * d; // filtering equation
	S.stats.filtTimeErr = y;

	// A phase sign reversal can cancel the signed mean before the clock settles.
	S.stats.filtAbsTimeErr = a * S.stats.filtAbsTimeErr + (1 - a) * fabs((double)d);

	// set locked state
	set_locked((S.stats.filtAbsTimeErr < PTP_ACCURACY_LIMIT_NS) && (ptp_get_current_master_clock_identity() != 0));
}
