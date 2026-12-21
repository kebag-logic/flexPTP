# SPDX-License-Identifier: MIT
# Copyright Kebag-Logic, 2026
"""checks.py - the conformance checks of tickets G1 to G5 (#20 to #24),
against flexptpd on the DUT end of a veth pair, the tester on the other end.

Every check function takes the run context and returns a list of
(check id, ok, detail). Tolerances are the constants below: software
timestamps in a network namespace jitter by tens of microseconds, so the
time checks are loose here and tight on the bench (G3.5, G5.4).
"""

import ctypes
import fcntl
import json
import os
import socket
import statistics
import struct
import subprocess
import threading
import time
from typing import Callable, Optional

import gptp
from dut import Dut
from status import MASTER, SLAVE, LISTENING, DISABLED
from tester import (Endpoint, GrandMaster, PdelayInitiator, PdelayResponder,
                    ReverseSyncReceiver, intervals, median, now_ns, send_signaling, slope)

# ---- tolerances and timings -------------------------------------------------

# veth with software timestamps measures microseconds of link delay, above
# 802.1AS's 800 ns: the suite raises neighborPropDelayThresh to this
VETH_NBTHRESH_NS = 100_000

INTERVAL_TOL = 0.10              # message intervals: +/-10 %
RSYNC_INTERVAL_TOL = 0.05        # reverse sync intervals: +/-5 %
NRR_TOL_PPM = 1.0                # neighborRateRatio against the known rates
MLD_MAX_NS = 100_000             # a sane link delay on veth, software timestamps
MLD_AGREE_NS = 50_000            # DUT's meanLinkDelay against the tester's own
TE_AGREE_NS = 50_000             # time errors seen three ways must agree within this
RESP_TURNAROUND_MAX_S = 0.010    # Pdelay_Req in to Pdelay_Resp out (Avnu)

MASTER_WITHIN_S = 15.0           # alone, the DUT becomes grandmaster within
SLAVE_WITHIN_S = 15.0            # with a better grandmaster, SLAVE within
RESELECT_WITHIN_S = 6.0          # a better/worse Announce changes the role within
ASCAP_DROP_WITHIN_S = 4.0        # asCapable drops within (except lost responses)
ASCAP_BACK_WITHIN_S = 6.0        # and comes back within
FLOOR_DROP_WITHIN_S = 5.0        # below the floor from a full filter: the 4th exchange (1 s apart) and up to 1 s more
LINK_BACK_WITHIN_S = 10.0        # SLAVE again after link-up within (G1.1)

ANNOUNCE_TIMEOUT_S = (2.5, 5.0)  # 3 announce intervals of 1 s
SYNC_TIMEOUT_S = (0.25, 1.2)     # 3 sync intervals of 125 ms

RSYNC_DEFAULT_S = 0.9 * 0.125    # 90 % of the incoming Sync interval
RSYNC_FU_GRACE_S = 0.3           # a Follow_Up follows its Sync within this, on a loaded host too
IDLE_CPU_MAX = 0.02              # flexptpd idle CPU share (G1.3)
TERM_WITHIN_S = 1.0

# the suite's DUT configuration on top of the daemon's gPTP preset
VETH_CONFIG = [
    "ptp gptp nbthresh %d" % VETH_NBTHRESH_NS,
]

# "ptp rsync rate PCT" is read as PCT of the incoming Sync *interval*
# (ticket G5: "the default is 90 % of the incoming Sync interval")
RSYNC_RATE_IS_INTERVAL_PCT = True


# ---- helpers ----------------------------------------------------------------

def within(x: float, nominal: float, tol: float) -> bool:
    return abs(x - nominal) <= tol * nominal


def fmt_s(xs: list) -> str:
    if not xs:
        return "none"

    return "median %.4f s, min %.4f, max %.4f, n %d" % (median(xs), min(xs), max(xs), len(xs))


class StateTracker:
    """Samples the DUT's status every 20 ms: (realtime ns, Status)."""

    def __init__(self, dut: Dut):
        self.dut = dut
        self.samples = []

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.is_set():
            st = self.dut.status()

            if st is not None:
                self.samples.append((now_ns(), st))

            self._stop.wait(0.02)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def first(self, pred: Callable, since: int = 0) -> Optional[int]:
        for t, st in list(self.samples):
            if t >= since and pred(st):
                return t

        return None

    def spans(self, state: int) -> list:
        """(start, end) realtime spans the port spent in `state`."""
        out = []
        start = None

        for t, st in list(self.samples):
            if st.portState == state and start is None:
                start = t
            elif st.portState != state and start is not None:
                out.append((start, t))
                start = None

        if start is not None:
            out.append((start, now_ns()))

        return out


class Context:
    def __init__(self, binary: str, dut_if: str, tester_if: str, outdir: str):
        self.binary = binary
        self.dut_if = dut_if
        self.tester_if = tester_if
        self.outdir = outdir

        self._duts = []
        self._roles = []
        self.ep: Optional[Endpoint] = None

    # one tester endpoint, one pcap per check
    def begin(self, check_name: str) -> None:
        self.ep = Endpoint(self.tester_if, pcap_path="%s/%s.pcap" % (self.outdir, check_name))
        self.check_name = check_name

    def end(self) -> None:
        for r in self._roles:
            try:
                r.stop()
            except Exception:
                pass

        for d in self._duts:
            d.stop()

        self._roles.clear()
        self._duts.clear()

        if self.ep:
            self.ep.close()
            self.ep = None

    def role(self, r):
        self._roles.append(r)
        return r

    def dut(self, config: Optional[list] = None, **kw) -> Dut:
        name = "%s-%d" % (self.check_name, len(self._duts))

        d = Dut(self.binary, self.dut_if, self.outdir, name=name, config=VETH_CONFIG + (config or []), **kw)
        d.start()

        self._duts.append(d)
        return d

    def responder(self, **kw) -> PdelayResponder:
        return self.role(PdelayResponder(self.ep, **kw))

    def gm(self, **kw) -> GrandMaster:
        return self.role(GrandMaster(self.ep, **kw))

    def tracker(self, dut: Dut) -> StateTracker:
        return self.role(StateTracker(dut))

    def tester_link(self, up: bool) -> None:
        subprocess.run(["ip", "link", "set", self.tester_if, "up" if up else "down"], check=True)

    def dut_frames(self, dut_id: bytes, **kw) -> list:
        return self.ep.frames(source=dut_id, **kw)


def is_state(s):
    return lambda st: st.portState == s


def wait_master(dut: Dut, timeout: float = MASTER_WITHIN_S):
    return dut.wait_status(is_state(MASTER), timeout)


def wait_slave_to(dut: Dut, gm_id: bytes, timeout: float = SLAVE_WITHIN_S):
    return dut.wait_status(lambda st: st.portState == SLAVE and st.gm_identity == gm_id, timeout)


# ---- G1: the Linux platform ---------------------------------------------------

def g1_link(ctx: Context) -> list:
    """G1.1 a link drop does not stall the stack; SLAVE again within 10 s."""
    ctx.responder()
    gm = ctx.gm()
    dut = ctx.dut()

    if wait_slave_to(dut, gm.identity) is None:
        return [("G1.1", False, "never SLAVE to the tester: %r" % dut.status())]

    before = dut.status()
    ctx.tester_link(False)
    t_down = time.monotonic()

    down = dut.wait_status(lambda st: not st.linkUp, 2.0)
    time.sleep(max(0.0, 2.0 - (time.monotonic() - t_down)))

    during = dut.status()
    ctx.tester_link(True)
    t_up = time.monotonic()

    back = wait_slave_to(dut, gm.identity, LINK_BACK_WITHIN_S)
    took = time.monotonic() - t_up

    alive_heartbeat = during is not None and during.updates > before.updates

    ok = dut.alive() and down is not None and alive_heartbeat and back is not None

    detail = "link down seen %s, status still updating during the drop %s, SLAVE again after %.1f s (limit %.0f)" % (
        down is not None,
        alive_heartbeat,
        took if back else float("inf"),
        LINK_BACK_WITHIN_S,
    )

    return [("G1.1", ok, detail)]


def g1_daemon(ctx: Context) -> list:
    """G1.3 idle CPU and SIGTERM; G1.4 no IPv4 address on the interface."""
    out = []

    addr = subprocess.run(["ip", "-4", "-o", "addr", "show", "dev", ctx.dut_if], capture_output=True, text=True).stdout
    ctx.responder()
    dut = ctx.dut()

    st = dut.wait_status(lambda s: s.linkUp, 5.0)
    out.append(("G1.4", addr.strip() == "" and st is not None, "no IPv4 on %s: %s, running: %r" % (ctx.dut_if, addr.strip() == "", st)))

    # idle: settled, no grandmaster but ourselves
    time.sleep(3.0)
    c0 = dut.cpu_seconds()
    time.sleep(5.0)
    share = (dut.cpu_seconds() - c0) / 5.0

    out.append(("G1.3a", share <= IDLE_CPU_MAX, "CPU %.2f %% over 5 s with stdin at EOF (limit %.0f %%)" % (share * 100, IDLE_CPU_MAX * 100)))

    took = dut.stop()
    out.append(("G1.3b", took is not None and took <= TERM_WITHIN_S, "SIGTERM: exited after %s s (limit %.1f)" % (
        "%.2f" % took if took is not None else "never", TERM_WITHIN_S)))

    out.append(("G1.3c", True, "SCHED_FIFO not checked here: a user namespace cannot grant it (run -P on the board)"))
    return out


# ---- G2: peer delay ------------------------------------------------------------

def g2_cadence(ctx: Context) -> list:
    """G2.1 Pdelay_Req every 1 s +/-10 % in LISTENING, MASTER and SLAVE."""
    ctx.responder()
    dut = ctx.dut()
    track = ctx.tracker(dut)
    dut_id = dut.identity()

    if wait_master(dut) is None:
        return [("G2.1", False, "never MASTER alone: %r" % dut.status())]

    time.sleep(5.0)

    gm = ctx.gm()

    if wait_slave_to(dut, gm.identity) is None:
        return [("G2.1", False, "never SLAVE to the tester: %r" % dut.status())]

    time.sleep(6.0)

    out = []

    for name, state in (("LISTENING", LISTENING), ("MASTER", MASTER), ("SLAVE", SLAVE)):
        reqs = []

        for a, b in track.spans(state):
            reqs += [ctx.dut_frames(dut_id, types=gptp.PDELAY_REQ, since=a, until=b)]

        ivs = []
        for span in reqs:
            ivs += intervals(span)

        n = sum(len(s) for s in reqs)

        if name == "LISTENING" and n < 2:
            out.append(("G2.1-" + name, n >= 1, "%d request(s) while LISTENING (too short a state to time)" % n))
            continue

        ok = bool(ivs) and all(within(x, 1.0, INTERVAL_TOL) for x in ivs)
        out.append(("G2.1-" + name, ok, fmt_s(ivs)))

    return out


def g2_rate_delay(ctx: Context) -> list:
    """G2.2 neighborRateRatio within 1 ppm of the known rates; meanLinkDelay sane."""
    responder_ppm = 50.0
    dut_drift_ppb = 20_000

    ctx.responder(rate_ppm=responder_ppm)
    dut = ctx.dut(drift_ppb=dut_drift_ppb)

    if dut.wait_status(lambda st: st.asCapable, 10.0) is None:
        return [("G2.2", False, "never asCapable: %r" % dut.status())]

    # a window for the ratio: the DUT is grandmaster of itself, its clock free-running
    time.sleep(15.0)
    st = dut.status()

    expected = (1 + responder_ppm * 1e-6) / (1 + dut_drift_ppb * 1e-9)
    err_ppm = (st.neighborRateRatio - expected) * 1e6

    out = [("G2.2a", abs(err_ppm) <= NRR_TOL_PPM, "neighborRateRatio %.9f, expected %.9f: %+.3f ppm (limit %.1f)" % (
        st.neighborRateRatio, expected, err_ppm, NRR_TOL_PPM))]

    # the tester measures the same link through the DUT's responder
    init = PdelayInitiator(ctx.ep)
    mine = [m["link_delay_ns"] for m in (init.measure() for _ in range(5)) if m and "link_delay_ns" in m]

    tester_mld = statistics.median(mine) if mine else float("nan")
    ok = 0 <= st.meanLinkDelay_ns <= MLD_MAX_NS and mine and abs(st.meanLinkDelay_ns - tester_mld) <= MLD_AGREE_NS

    out.append(("G2.2b", bool(ok), "meanLinkDelay %d ns (sane: 0..%d), tester's own %.0f ns (agree within %d)" % (
        st.meanLinkDelay_ns, MLD_MAX_NS, tester_mld, MLD_AGREE_NS)))

    return out


LATENCY_NS = 40_000                     # large against veth's jitter, so a shift of half of it stands out
LATENCY_TOL_NS = 5_000
# a 40 us latency puts the veth's link delay of a few us about 20 us below zero, below the floor of -150 ns: the
# latency checks lower it for every DUT they compare, as the suite raises the threshold
LATENCY_FLOOR = "ptp gptp nbfloor %d" % -LATENCY_NS


def _settled(dut: Dut, gm_id: bytes) -> Optional[tuple]:
    """(median meanLinkDelay, median clock error) of a DUT once it is a settled slave of the tester, or None."""
    if wait_slave_to(dut, gm_id) is None:
        return None

    time.sleep(12.0)
    since = time.monotonic()
    mlds = []

    while time.monotonic() < since + 4.0:
        mlds.append(dut.status().meanLinkDelay_ns)
        time.sleep(0.2)

    errs = dut.vclock_errors(since)
    return (median(mlds), median(errs)) if errs else None


def g2_latency(ctx: Context) -> list:
    """G2.5 the timestamps at the reference plane (IEEE 802.1AS-2011 8.4.3, its NOTE 2): with "ptp latency INGRESS
    EGRESS" the egress timestamps are taken that much later and the ingress ones that much earlier. Against the same
    DUT without them, its meanLinkDelay is (ingress + egress) / 2 less, and as a slave its clock settles
    (ingress - egress) / 2 from the grandmaster's:
    a: ingress 40 us: meanLinkDelay 20 us less, the clock 20 us ahead;
    b: egress 40 us: meanLinkDelay 20 us less, the clock 20 us behind."""
    ctx.responder()
    gm = ctx.gm()
    seen = {}

    for name, config in (("base", []), ("G2.5a", ["ptp latency %d 0" % LATENCY_NS]),
                         ("G2.5b", ["ptp latency 0 %d" % LATENCY_NS])):
        dut = ctx.dut([LATENCY_FLOOR] + config, offset_ns=0, drift_ppb=0)
        seen[name] = _settled(dut, gm.identity)
        dut.stop()

    if seen["base"] is None:
        return [("G2.5", False, "never a settled slave without latencies")]

    mld0, err0 = seen["base"]
    out = []

    for name, sign in (("G2.5a", 1), ("G2.5b", -1)):
        if seen[name] is None:
            out.append((name, False, "never a settled slave"))
            continue

        d_mld = seen[name][0] - mld0
        d_err = seen[name][1] - err0
        ok = abs(d_mld + LATENCY_NS / 2) <= LATENCY_TOL_NS and abs(d_err - sign * LATENCY_NS / 2) <= LATENCY_TOL_NS
        out.append((name, ok, "meanLinkDelay %+d ns (expected %+d), clock error %+d ns (expected %+d), against %d ns and %d ns" % (
            d_mld, -LATENCY_NS // 2, d_err, sign * LATENCY_NS // 2, mld0, err0)))

    return out


SIOCETHTOOL = 0x8946
ETHTOOL_GSET = 0x00000001


def link_speed_mbps(iface: str) -> int:
    """The link speed in Mb/s an interface's driver reports (ETHTOOL_GSET: speed and speed_hi of struct
    ethtool_cmd), 0 for none."""
    cmd = ctypes.create_string_buffer(struct.pack("I", ETHTOOL_GSET), 44)
    ifr = struct.pack("16sP", iface.encode(), ctypes.addressof(cmd))

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        fcntl.ioctl(s.fileno(), SIOCETHTOOL, ifr)

    speed = struct.unpack_from("H", cmd.raw, 12)[0] | (struct.unpack_from("H", cmd.raw, 28)[0] << 16)
    return 0 if speed == 0xFFFFFFFF else speed


def g2_latency_speed(ctx: Context) -> list:
    """G2.5c-e the reference-plane latencies of one link speed (IEEE 802.1AS-2011 8.4.3: a PHY's latencies differ
    from one speed to another), "ptp latency INGRESS EGRESS MBPS", used while the link is up at that speed, as the
    DUT's driver reports it; against the same DUT without latencies (G2.5):
    c: ingress 40 us at the link's own speed: meanLinkDelay 20 us less, the clock 20 us ahead, as G2.5a;
    d: ingress 40 us at another speed: as without;
    e: ingress 40 us at any speed and 0 at the link's own: as without."""
    speed = link_speed_mbps(ctx.dut_if)
    if speed == 0:
        return [("G2.5c-e", False, "%s reports no link speed" % ctx.dut_if)]

    other = 100 if speed != 100 else 1000
    ctx.responder()
    gm = ctx.gm()
    seen = {}

    for name, config in (("base", []),
                         ("G2.5c", ["ptp latency 0 0", "ptp latency %d 0 %d" % (LATENCY_NS, speed)]),
                         ("G2.5d", ["ptp latency %d 0 %d" % (LATENCY_NS, other)]),
                         ("G2.5e", ["ptp latency %d 0" % LATENCY_NS, "ptp latency 0 0 %d" % speed])):
        dut = ctx.dut([LATENCY_FLOOR] + config, offset_ns=0, drift_ppb=0)
        seen[name] = _settled(dut, gm.identity)
        dut.stop()

    if seen["base"] is None:
        return [("G2.5c-e", False, "never a settled slave without latencies")]

    mld0, err0 = seen["base"]
    out = []

    for name, what, shift in (("G2.5c", "ingress 40 us at %d Mb/s, the link's" % speed, LATENCY_NS // 2),
                              ("G2.5d", "ingress 40 us at %d Mb/s, the link at %d" % (other, speed), 0),
                              ("G2.5e", "ingress 40 us at any speed, 0 at %d Mb/s, the link's" % speed, 0)):
        if seen[name] is None:
            out.append((name, False, "%s: never a settled slave" % what))
            continue

        d_mld = seen[name][0] - mld0
        d_err = seen[name][1] - err0
        ok = abs(d_mld + shift) <= LATENCY_TOL_NS and abs(d_err - shift) <= LATENCY_TOL_NS
        out.append((name, ok, "%s: meanLinkDelay %+d ns (expected %+d), clock error %+d ns (expected %+d), against %d ns and %d ns" % (
            what, d_mld, -shift, d_err, shift, mld0, err0)))

    return out


def _ascap_cycle(dut: Dut, cause: Callable, cure: Callable, drop_within: float) -> tuple:
    """(dropped after s, back after s): asCapable goes away with cause(), returns with cure()."""
    t0 = time.monotonic()
    cause()

    dropped = dut.wait_status(lambda st: not st.asCapable, drop_within)
    t_drop = time.monotonic() - t0

    t1 = time.monotonic()
    cure()

    back = dut.wait_status(lambda st: st.asCapable, ASCAP_BACK_WITHIN_S)
    t_back = time.monotonic() - t1

    return (t_drop if dropped else None, t_back if back else None)


def _fmt_cycle(r: tuple) -> str:
    d, b = r
    return "dropped after %s, back after %s" % (
        "%.1f s" % d if d is not None else "never",
        "%.1f s" % b if b is not None else "never",
    )


# read as 0 or as INT64_MAX by a lenient parse, each would keep the veth link from asCapable
MALFORMED_BOUNDS = [
    "ptp gptp nbthresh bogus",
    "ptp gptp nbthresh 12abc",
    "ptp gptp nbfloor 99999999999999999999",
]


def g2_ascapable(ctx: Context) -> list:
    """G2.3 asCapable drops on each cause and comes back once it goes."""
    resp = ctx.responder()
    dut = ctx.dut()

    if dut.wait_status(lambda st: st.asCapable, 10.0) is None:
        return [("G2.3", False, "never asCapable: %r" % dut.status())]

    dut_id = dut.identity()
    out = []

    # a: neighborPropDelay above the threshold
    def slow():
        resp.extra_delay_ns = 2 * VETH_NBTHRESH_NS

    def fast():
        resp.extra_delay_ns = 0

    r = _ascap_cycle(dut, slow, fast, ASCAP_DROP_WITHIN_S)
    out.append(("G2.3a", None not in r, "link delay above neighborPropDelayThresh: " + _fmt_cycle(r)))

    # b: lost responses: still asCapable after 9 lost in a row, not after 10
    time.sleep(2.0)
    resp.drop_next = 9

    deadline = time.monotonic() + 12.0
    dropped_early = False

    while resp.drop_next > 0 and time.monotonic() < deadline:
        st = dut.status()

        if st is not None and not st.asCapable:
            dropped_early = True

        time.sleep(0.05)

    still = not dropped_early and resp.drop_next == 0

    # the 10th in a row, before the next request comes in
    def lose_one():
        resp.drop_next = 1

    def answer():
        resp.drop_next = 0

    r = _ascap_cycle(dut, lose_one, answer, 2.5)
    out.append(("G2.3b", still and None not in r, "after 9 lost still asCapable: %s; the 10th: %s" % (still, _fmt_cycle(r))))

    # c: two responders to one request
    time.sleep(2.0)

    def twin():
        resp.twin = bytes.fromhex("020000fffe0000ee")

    def single():
        resp.twin = None

    r = _ascap_cycle(dut, twin, single, ASCAP_DROP_WITHIN_S)
    out.append(("G2.3c", None not in r, "two responders: " + _fmt_cycle(r)))

    # d: our own identity answering
    time.sleep(2.0)
    mine = resp.identity

    def loop():
        resp.identity = dut_id

    def unloop():
        resp.identity = mine

    r = _ascap_cycle(dut, loop, unloop, ASCAP_DROP_WITHIN_S)
    out.append(("G2.3d", None not in r, "the DUT's own identity answering: " + _fmt_cycle(r)))

    # e: neighborPropDelay below the floor (-150 ns by default; Milan v1.2 4.2.6.2.7 keeps asCapable down to -80 ns):
    # the responder's t2 early and t3 late, by enough that the delay reads about -200 us whatever the veth's own. The
    # delay stays published, signed, while asCapable is cleared.
    time.sleep(2.0)
    published = []

    def skewed():
        resp.extra_delay_ns = -2 * VETH_NBTHRESH_NS

    def unskewed():
        st = dut.status()
        published.append(st.meanLinkDelay_ns if st is not None else None)
        resp.extra_delay_ns = 0

    r = _ascap_cycle(dut, skewed, unskewed, FLOOR_DROP_WITHIN_S)
    mld = published[0] if published else None
    signed = mld is not None and mld < -VETH_NBTHRESH_NS
    out.append(("G2.3e", None not in r and signed, "link delay below the floor: %s; meanLinkDelay %s ns once cleared" % (
        _fmt_cycle(r), mld)))

    # f: a bound that is not a whole number is refused, the one set before kept (not read as 0 or clamped)
    dut.stop()
    dut = ctx.dut(MALFORMED_BOUNDS)
    st = dut.wait_status(lambda st: st.asCapable, 10.0)
    out.append(("G2.3f", st is not None, "after %s: asCapable %s" % (
        ", ".join('"%s"' % c for c in MALFORMED_BOUNDS), st is not None)))

    return out


CEASE_RUN = 3                    # Milan v1.2 4.2.6.2.5: answers from two clocks to three successive requests


def _reqs(ctx: Context, dut_id: bytes, t0: int, t1: int) -> list:
    """The DUT's Pdelay_Req captured between two now_ns() instants."""
    return [c for c in ctx.dut_frames(dut_id, types=gptp.PDELAY_REQ, since=t0) if c.ts <= t1]


def g2_cease(ctx: Context) -> list:
    """G2.6 answers from two clock identities to each of three successive Pdelay_Req (Milan v1.2 4.2.6.2.5):
    a: by default the DUT keeps requesting (IEEE 802.1AS-2020 has no such cease);
    b: with "ptp gptp cease 300" it stops after the third and sends none for 10 s; a link toggle ends the cease,
       a request comes within 3 s of the link's return and the port is asCapable again;
    c: with "ptp gptp cease 8" the cease ends by itself after its 8 s."""
    resp = ctx.responder()
    out = []

    for name, config in (("G2.6a", []), ("G2.6b", ["ptp gptp cease 300"]), ("G2.6c", ["ptp gptp cease 8"])):
        resp.twin = None
        dut = ctx.dut(config)

        if dut.wait_status(lambda st: st.asCapable, 10.0) is None:
            out.append((name, False, "never asCapable: %r" % dut.status()))
            dut.stop()
            continue

        dut_id = dut.identity()
        resp.twin = bytes.fromhex("020000fffe0000ee")
        t0 = now_ns()
        time.sleep(CEASE_RUN + 2.5)                  # the three answered twice, and the window of the third
        t_quiet = now_ns()
        time.sleep(10.0)
        t_end = now_ns()
        resp.twin = None
        quiet = _reqs(ctx, dut_id, t_quiet, t_end)
        early = _reqs(ctx, dut_id, t0, t_quiet)

        if name == "G2.6a":
            ok = len(quiet) >= 9
            detail = "%d Pdelay_Req in the 10 s after three answered twice" % len(quiet)

        elif name == "G2.6b":
            ok = len(early) >= CEASE_RUN and len(quiet) == 0
            detail = "%d before the cease, %d in the 10 s after" % (len(early), len(quiet))

            if ok:
                ctx.tester_link(False)
                time.sleep(2.0)
                ctx.tester_link(True)
                t_up = now_ns()
                st = dut.wait_status(lambda s: s.asCapable, 12.0)
                back = _reqs(ctx, dut_id, t_up, now_ns())
                first = (back[0].ts - t_up) / 1e9 if back else float("inf")
                ok = first <= 3.0 and st is not None
                detail += "; after the link toggle the first at %.1f s, asCapable %s" % (first, st is not None)

        else:
            # the 10 s quiet window began some 2 s into the cease: it ends inside that window
            ok = len(early) >= CEASE_RUN and 0 < len(quiet) <= 6
            detail = "%d before the cease, %d in the 10 s after (resumed after 8 s)" % (len(early), len(quiet))

        out.append((name, ok, detail))
        dut.stop()

    return out


def g2_responder(ctx: Context) -> list:
    """G2.4 the DUT's Pdelay_Resp: within 10 ms, the right fields."""
    ctx.responder()
    dut = ctx.dut()

    # measured once the DUT is up and running its port: a request that lands
    # while it is still starting up is not a responder fault
    dut.wait_status(lambda st: st.asCapable, 10.0)
    dut_id = dut.identity()

    init = PdelayInitiator(ctx.ep)
    errors = []
    turns = []

    for _ in range(8):
        m = init.measure()
        time.sleep(0.2)

        if m is None:
            errors.append("no Pdelay_Resp")
            continue

        if m.get("fu") is None:
            errors.append("no Pdelay_Resp_Follow_Up")
            continue

        r = m["resp"].msg
        f = m["fu"].msg
        turns.append(m["turnaround_ns"] / 1e9)

        checks = {
            "majorSdoId 1": r.hdr.major_sdo_id == 1 and f.hdr.major_sdo_id == 1,
            "two-step flag": r.hdr.two_step,
            "logMessageInterval 0x7F": (r.hdr.log_interval & 0xFF) == 0x7F and (f.hdr.log_interval & 0xFF) == 0x7F,
            "requestingPortIdentity": r.requesting == init.src and f.requesting == init.src,
            "sequenceId echoed": r.hdr.seq == f.hdr.seq == init.seq,
            "domain 0": r.hdr.domain == 0 and f.hdr.domain == 0,
            "controlField 5": r.hdr.control == 5 and f.hdr.control == 5,
            "source is the DUT": r.hdr.source.clock == dut_id and f.hdr.source.clock == dut_id,
            "t3 >= t2": m["t3"] >= m["t2"],
        }

        errors += [k for k, ok in checks.items() if not ok]

    late = [t for t in turns if t > RESP_TURNAROUND_MAX_S]

    ok_fields = not errors
    ok_time = bool(turns) and not late

    return [
        ("G2.4a", ok_time, "Pdelay_Req out to Pdelay_Resp in: %s (limit %.0f ms)" % (fmt_s(turns), RESP_TURNAROUND_MAX_S * 1e3)),
        ("G2.4b", ok_fields, "fields: " + ("all as expected over %d exchanges" % len(turns) if ok_fields else ", ".join(sorted(set(errors))))),
    ]


# ---- G3: BMCA, path trace, sync, grandmaster -----------------------------------

FIELDS = ("priority1", "clock_class", "clock_accuracy", "variance", "priority2", "identity")


def _dut_announce(ctx: Context, dut_id: bytes, timeout: float = 3.0):
    since = now_ns()
    return ctx.ep.wait_frame(lambda c: c.type == gptp.ANNOUNCE and c.msg.hdr.source.clock == dut_id, timeout, since)


def g3_bmca(ctx: Context) -> list:
    """G3.1 the role follows each field of the priority vector; loops and
    stepsRemoved 255 are discarded."""
    ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G3.1", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    ann = _dut_announce(ctx, dut_id)

    if ann is None:
        return [("G3.1", False, "no Announce from the DUT as MASTER")]

    v = ann.msg
    tester_gm = bytes.fromhex("020000fffe0000a1")
    out = []

    gm = ctx.gm(
        identity=tester_gm,
        priority1=v.priority1,
        clock_class=v.clock_class,
        clock_accuracy=v.clock_accuracy,
        variance=v.variance,
        priority2=v.priority2,
    )
    gm.send_announce = False
    gm.send_sync = False

    dut_n = gptp.clock_id_int(dut_id)

    def set_vector(field: str, delta: int) -> bytes:
        gm.priority1 = v.priority1
        gm.clock_class = v.clock_class
        gm.clock_accuracy = v.clock_accuracy
        gm.variance = v.variance
        gm.priority2 = v.priority2
        gm.gm_identity = tester_gm
        gm.path_trace = None

        if field == "identity":
            # the same systemIdentity but for the identity: decided by it
            gm.gm_identity = (dut_n + delta).to_bytes(8, "big")
        else:
            setattr(gm, field, getattr(v, field) + delta)

        return gm.gm_identity

    for field in FIELDS:
        for delta, want in ((-1, SLAVE), (+1, MASTER)):
            if field != "identity" and not (0 <= getattr(v, field) + delta <= (0xFFFF if field == "variance" else 0xFF)):
                out.append(("G3.1-%s%+d" % (field, delta), True, "skipped: %s is %d, no room" % (field, getattr(v, field))))
                continue

            gm_id = set_vector(field, delta)
            gm.send_announce = True
            gm.send_sync = True

            if want == SLAVE:
                st = dut.wait_status(lambda s: s.portState == SLAVE and s.gm_identity == gm_id, RESELECT_WITHIN_S)
            else:
                st = dut.wait_status(lambda s: s.portState == MASTER and s.gm_identity == dut_id, RESELECT_WITHIN_S)

            out.append((
                "G3.1-%s%+d" % (field, delta),
                st is not None,
                "%s %s by one: expected %s, got %r" % (field, "better" if delta < 0 else "worse", "SLAVE" if want == SLAVE else "MASTER", dut.status()),
            ))

            # back to MASTER before the next field
            gm.send_announce = False
            gm.send_sync = False
            wait_master(dut, 6.0)

    # discards: a much better vector, but looped through us, or 255 steps away
    for name, kw in (("path trace holds the DUT", {"path_trace": [tester_gm, dut_id]}),
                     ("stepsRemoved 255", {"steps_removed": 255})):
        set_vector("priority1", -100)
        gm.path_trace = kw.get("path_trace")
        gm.steps_removed = kw.get("steps_removed", 0)
        gm.send_announce = True
        gm.send_sync = True

        moved = dut.wait_status(lambda s: s.portState != MASTER or s.gm_identity != dut_id, 4.0)
        out.append(("G3.1-discard", moved is None, "%s: %s" % (name, "ignored, still MASTER" if moved is None else "taken: %r" % moved)))

        gm.send_announce = False
        gm.send_sync = False
        gm.steps_removed = 0
        wait_master(dut, 6.0)

    return out


def g3_slave_silent(ctx: Context) -> list:
    """G3.10 a SLAVE port sends no Announce (IEEE 802.1AS-2011 10.3.13, Announce only on a MasterPort) and no Sync
    or Follow_Up (10.2.11, PortSyncSyncSend on a MasterPort): the DUT, grandmaster alone, then a slave of a better
    grandmaster, sends none of them in 5 s."""
    ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G3.10", False, "never MASTER alone: %r" % dut.status())]

    gm = ctx.gm()

    if wait_slave_to(dut, gm.identity) is None:
        return [("G3.10", False, "never SLAVE to the tester: %r" % dut.status())]

    time.sleep(1.0)
    dut_id = dut.identity()
    t0 = now_ns()
    time.sleep(5.0)
    sent = ctx.dut_frames(dut_id, types=(gptp.ANNOUNCE, gptp.SYNC, gptp.FOLLOW_UP), since=t0, domain=0)
    kinds = sorted({gptp.MSG_NAMES.get(c.msg.hdr.msg_type, hex(c.msg.hdr.msg_type)) for c in sent})
    return [("G3.10", not sent, "as SLAVE, after being MASTER: %d sent in 5 s %s" % (len(sent), kinds))]


def g3_timeouts(ctx: Context) -> list:
    """G3.2 announce receipt timeout and sync receipt timeout: reselection
    after 3 intervals."""
    ctx.responder()
    gm = ctx.gm()
    dut = ctx.dut()
    out = []

    if wait_slave_to(dut, gm.identity) is None:
        return [("G3.2", False, "never SLAVE to the tester: %r" % dut.status())]

    time.sleep(2.0)

    # announce receipt timeout: Announce stops, Sync goes on
    before = dut.status().announceTimeouts
    t0 = time.monotonic()
    gm.send_announce = False

    st = dut.wait_status(lambda s: s.announceTimeouts > before or s.portState != SLAVE, ANNOUNCE_TIMEOUT_S[1] + 1)
    took = time.monotonic() - t0

    ok = st is not None and ANNOUNCE_TIMEOUT_S[0] <= took <= ANNOUNCE_TIMEOUT_S[1]
    out.append(("G3.2a", ok, "Announce stopped: reselected after %.2f s (expected %.1f..%.1f), %r" % (
        took, ANNOUNCE_TIMEOUT_S[0], ANNOUNCE_TIMEOUT_S[1], st)))

    gm.send_announce = True

    if wait_slave_to(dut, gm.identity) is None:
        out.append(("G3.2b", False, "never SLAVE again: %r" % dut.status()))
        return out

    time.sleep(2.0)

    # sync receipt timeout: Sync stops, Announce goes on
    before = dut.status().syncTimeouts
    t0 = time.monotonic()
    gm.send_sync = False

    st = dut.wait_status(lambda s: s.syncTimeouts > before or s.portState != SLAVE, SYNC_TIMEOUT_S[1] + 1, poll=0.01)
    took = time.monotonic() - t0

    ok = st is not None and SYNC_TIMEOUT_S[0] <= took <= SYNC_TIMEOUT_S[1]
    out.append(("G3.2b", ok, "Sync stopped: reselected after %.3f s (expected %.2f..%.2f), %r" % (
        took, SYNC_TIMEOUT_S[0], SYNC_TIMEOUT_S[1], st)))

    gm.send_sync = True
    return out


# G3.14: an Announce at the announce receipt timeout instant (owner ruling 2026-11-05, FPGA-gPTP #100
# item 3): it does not refresh the port, the timeout wins the tie. With Announce 3 x 1 s apart the DUT ages the
# master information at every instant, takes the grandmaster role and announces at once (IEEE 802.1AS-2011 Figure
# 10-13: aged when currentTime >= announceReceiptTimeoutTime; Figure 10-15: a MasterPort with newInfo sends its
# Announce), then follows the late Announce again. The window per gap (a, b) is the bench's (Milan v1.2 4.2.6.2.3
# Table 4.2's shortest timeout, 2.7 s, after a, to one announce interval of the DUT, 1 s, after b).
AGING_EARLIEST_S = 2.7
AGING_BOUND_S = 1.0
AGING_PAST_INSTANT_S = 3.002     # 2 ms past the instant: past the tester's own send jitter
AGING_TIE_S = 2.9995             # 0.5 ms before it: within the tie (1 ms), read as at the instant
AGING_BEFORE_INSTANT_S = 2.990   # 10 ms before it: the information is fresh, nothing ages
AGING_WINDOW_S = 20.0


def _aging_gaps(ctx: Context, dut_id: bytes, t0: int, t1: int) -> list:
    """(gap s, acted) for each gap between the tester's consecutive Announces sent in [t0, t1]: acted when the DUT
    sent an Announce, Sync or Follow_Up of its own on domain 0 from AGING_EARLIEST_S after the first to
    AGING_BOUND_S after the second."""
    ann = [c.ts for c in ctx.ep.frames(direction="tx", types=gptp.ANNOUNCE, since=t0, until=t1, domain=0)]
    own = [c.ts for c in ctx.dut_frames(dut_id, types=(gptp.ANNOUNCE, gptp.SYNC, gptp.FOLLOW_UP), since=t0,
                                        domain=0)]
    out = []

    for a, b in zip(ann, ann[1:]):
        lo, hi = a + int(AGING_EARLIEST_S * 1e9), b + int(AGING_BOUND_S * 1e9)
        out.append(((b - a) / 1e9, any(lo <= t <= hi for t in own)))

    return out


def g3_aging_instant(ctx: Context) -> list:
    """G3.14a Announce 3.002 s apart (logMessageInterval 0, announceReceiptTimeout 3): the DUT acts as grandmaster
    in every gap, as the timeout instant passes before each Announce; G3.14b Announce 2.990 s apart: in none (owner
    ruling 2026-11-05; IEEE 802.1AS-2011 Figure 10-13, Figure 10-15); G3.14c Announce 2.9995 s apart: in
    every gap, an Announce within the receipt times' error of the instant is at it (Milan v1.2 4.2.6.2.3 Table 4.2
    allows the timeout from 2.7 s)."""
    out = []
    base = ctx.check_name
    runs = (("G3.14a", AGING_PAST_INSTANT_S, True), ("G3.14b", AGING_BEFORE_INSTANT_S, False),
            ("G3.14c", AGING_TIE_S, True))

    for i, (name, gap, want) in enumerate(runs):
        if i:
            # a fresh DUT, tester and pcap for each spacing
            ctx.end()
            ctx.begin("%s-%s" % (base, name))

        ctx.responder()
        gm = ctx.gm(announce_interval_s=gap)
        dut = ctx.dut()

        if wait_slave_to(dut, gm.identity) is None:
            out.append((name, False, "never SLAVE to the tester: %r" % dut.status()))
            continue

        # graded from a few seconds after the adoption, the servo settled
        time.sleep(4.0)
        dut_id = dut.identity()
        t0 = now_ns()
        time.sleep(AGING_WINDOW_S)
        gaps = _aging_gaps(ctx, dut_id, t0, now_ns() - int(AGING_BOUND_S * 1e9))
        acted = [g for g, a in gaps if a]
        ok = len(gaps) >= 4 and (len(acted) == len(gaps) if want else not acted)
        out.append((name, ok, "Announce every %.4f s: the DUT acted as grandmaster in %d of %d gaps (%s)" % (
            gap, len(acted), len(gaps), fmt_s([g for g, _ in gaps]))))

    return out


# G3.15: a grandmaster-capable DUT that followed another grandmaster provides its own time base once that one goes:
# in its Follow_Up information TLV as grandmaster again, a gmTimeBaseIndicator it did not carry before and the
# frequency of its time base against the grandmaster's it followed, scaledLastGmFreqChange = 2^41 x (rate ratio - 1),
# truncated to the next smaller integer (IEEE 802.1AS-2020 10.2.2.1.11, 11.4.4.3.9; 802.1AS-2011 10.2.8.2.1 j)-l)).
# Its time base is the one it ran as grandmaster before, which following does not tune: the rate a peer measured from
# its Pdelay responses then (the reference grading's RR). The DUT's clock itself keeps the tuning it followed with. The
# rate ratio is exact here: the DUT's virtual clock runs at its drift plus its tuning from CLOCK_REALTIME (its status
# block holds the tuning it ran at as grandmaster alone), the tester's grandmaster at rate_ppb, moving by drift_ppb_s
# every second, so its rate at the moment it stops is the one to count from.
GM_CHANGE_DRIFT_PPB = 20000      # the DUT's own oscillator, 20 ppm fast
GM_CHANGE_RATE_PPB = 10000       # the tester's grandmaster time, 10 ppm fast
GM_CHANGE_TOL = 0.5              # the bench's tolerance on the frequency change
GM_CHANGE_HOST_PPB = 100.0       # below it, an absolute 100 ppb: this host's software timestamps put the DUT's time
                                 # errors 0.4 to 0.8 us rms about the curve it fits, and the slope at the curve's
                                 # end carries 27 ppb rms of that (30 runs, the largest 64 ppb), so 100 ppb is
                                 # about 3.7 times that spread (the Sync fallback's; the Pdelay rate does better)
GM_CHANGE_ALONE_S = 12.0         # grandmaster alone that long: about 11 Pdelay exchanges measure its time base then
GM_CHANGE_SLAVE_S = 33.0         # SLAVE as long as on the bench (3 s, then 30 s silent): the DUT's 32 s of Syncs
GM_CHANGE_DRIFTING_PPB_S = 100.0 # G3.15e/f: the grandmaster's rate moves 100 ppb a second, 3.3 ppm over the 33 s
GM_CHANGE_DRIFTING_GAP_PPB = 1000  # G3.15e/f: and stops 1 ppm under the DUT's oscillator
GM_CHANGE_REF_FUS = 20           # the reference grading's Follow_Ups, before and after
GM_CHANGE_REF_FU_WAIT_S = GM_CHANGE_REF_FUS * 0.125 * 3  # and its wait for them, 7.5 s
GM_CHANGE_REF_FOLLOW_S = 60.0    # its time following the other grandmaster
GM_CHANGE_REF_SILENT_S = 3.0     # its check that the DUT has stopped announcing
GM_CHANGE_REF_ASK_S = 5.0        # its timeline: the DUT's first Pdelay_Req after its daemon starts, within
GM_CHANGE_REF_ANNOUNCE_S = 12.8  # and the DUT's first Announce after the Pdelay exchanges start, within (asCapable,
                                 # then announceReceiptTimeout)


def _fu_infos(ctx: Context, dut_id: bytes, t0: int, t1: int) -> list:
    caps = ctx.dut_frames(dut_id, types=gptp.FOLLOW_UP, since=t0, until=t1, domain=0)
    return [c.msg.info for c in caps if getattr(c.msg, "info", None) is not None]


def _rate_source(dut, n0: int) -> str:
    """Where the DUT's last frequency change came from, as its log names it (after the first n0 log bytes)."""
    with open(dut.log_path, errors="replace") as f:
        text = f.read()[n0:]
    found = [line.split("(rate from ", 1)[1].split(")", 1)[0] for line in text.splitlines()
             if "as grandmaster: scaledLastGmFreqChange" in line and "(rate from " in line]
    return found[-1] if found else "none logged"


def _log_size(dut) -> int:
    with open(dut.log_path, errors="replace") as f:
        return len(f.read())


def g3_gm_change(ctx: Context, gm_rate_ppb: int = GM_CHANGE_RATE_PPB, fu_delay_s: float = 0.0,
                 drift_ppb_s: float = 0.0, rel_tol: float = GM_CHANGE_TOL, nrr_off: bool = False,
                 source: str = "Pdelay as grandmaster", ids: tuple = ("G3.15", "G3.15a", "G3.15b")) -> list:
    """G3.15a/b grandmaster alone for 12 s, then SLAVE of the tester's grandmaster (its time 10 ppm fast) for 33 s,
    then that grandmaster stops: as grandmaster again the DUT's Follow_Up TLV carries one gmTimeBaseIndicator, none it
    carried before (a), and scaledLastGmFreqChange within 50 % (or 100 ppb) of 2^41 x (its time base's rate, as it
    ran while grandmaster alone / the grandmaster's - 1), from the rate measured while it was grandmaster (b) (IEEE
    802.1AS-2020 10.2.2.1.11, 11.4.4.3.9). The 100 ppb is this host's (GM_CHANGE_HOST_PPB); the board's hardware
    timestamps, tens of ns, leave the bench's 50 %. nrr_off: once SLAVE, a message interval request turns the
    neighbour rate ratio off (802.1AS-2020 10.6.4.3.9), so the rate must come from the Syncs followed instead."""
    ctx.responder()
    dut = ctx.dut(drift_ppb=GM_CHANGE_DRIFT_PPB)

    if wait_master(dut) is None:
        return [(ids[0], False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    t0 = now_ns()
    time.sleep(GM_CHANGE_ALONE_S)
    before = _fu_infos(ctx, dut_id, t0, now_ns())
    own_ppb = dut.status().tuning_ppb

    gm = ctx.gm(rate_ppb=gm_rate_ppb, fu_delay_s=fu_delay_s, drift_ppb_s=drift_ppb_s)

    if wait_slave_to(dut, gm.identity) is None:
        return [(ids[0], False, "never SLAVE to the tester: %r" % dut.status())]

    if nrr_off:
        req = gptp.MsgIntervalReqTlv(gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE,
                                     gptp.MIR_FLAG_COMPUTE_MLD)
        send_signaling(ctx.ep, req, seq=1)

    time.sleep(GM_CHANGE_SLAVE_S)
    n0 = _log_size(dut)
    gm.send_announce = False
    gm.send_sync = False
    gm_ppb = gm.rate_at(time.time_ns())

    if dut.wait_status(is_state(MASTER), ANNOUNCE_TIMEOUT_S[1] + 2) is None:
        return [(ids[0], False, "never MASTER again: %r" % dut.status())]

    t1 = now_ns()
    time.sleep(3.0)
    after = _fu_infos(ctx, dut_id, t1, now_ns())
    st = dut.status()
    got_from = _rate_source(dut, n0)

    tb, ta = sorted({i.gm_time_base_indicator for i in before}), sorted({i.gm_time_base_indicator for i in after})
    fa = sorted({i.scaled_last_gm_freq_change for i in after})
    ok_a = bool(before) and len(ta) == 1 and not (set(ta) & set(tb))
    out = [(ids[1], ok_a, "gmTimeBaseIndicator %s before (%d Follow_Ups), %s as grandmaster again (%d)" % (
        tb, len(before), ta, len(after)))]

    ours = 1.0 + (GM_CHANGE_DRIFT_PPB + own_ppb) * 1e-9
    theirs = 1.0 + gm_ppb * 1e-9
    expected = 2.0 ** 41 * (ours / theirs - 1.0)
    tol = max(rel_tol * abs(expected), 2.0 ** 41 * GM_CHANGE_HOST_PPB * 1e-9)
    ok_b = len(fa) == 1 and abs(fa[0] - expected) <= tol and got_from == source
    out.append((ids[2], ok_b, "scaledLastGmFreqChange %s, expected %.0f +/- %.0f, rate from %s (want %s; the DUT's"
                " oscillator %+d ppb, its tuning as grandmaster alone %.3f ppb, kept on taking over %.3f ppb; the"
                " grandmaster %+.1f ppb as it stopped)" % (fa, expected, tol, got_from, source, GM_CHANGE_DRIFT_PPB,
                                                          own_ppb, st.tuning_ppb, gm_ppb)))
    return out


def g3_gm_change_late_follow_up(ctx: Context) -> list:
    """G3.15c/d G3.15 with each Follow_Up 100 ms after its Sync, the grandmaster 30 ppm slow: the tuning the DUT sets
    on a Sync takes effect when its Follow_Up comes, so a rate that takes the tuning out must count each tuning from
    then, not from the Sync's receipt (the board's grandmaster change, 12-02: 2^41 x 5.3 ppb sent where 2^41 x -1.6
    ppb was measured, the error with the sign of the servo's 12 ppm pull-in)."""
    return g3_gm_change(ctx, gm_rate_ppb=-30000, fu_delay_s=0.1, ids=("G3.15c", "G3.15c", "G3.15d"))


def g3_gm_change_drifting(ctx: Context) -> list:
    """G3.15e/f G3.15 with the grandmaster's rate moving 100 ppb a second, from 4.3 ppm under the DUT's oscillator to
    about 1 ppm under it when it stops: the change expected, about 1 ppm, is ten times this host's 100 ppb, and the
    grandmaster's rate is counted as it was when it stopped, from its last cumulativeScaledRateOffset, not averaged
    over the Syncs kept, which would lag it by 300 ppb and more. Within this host's 100 ppb alone (50 % of the change
    would let the lag through)."""
    return g3_gm_change(ctx, gm_rate_ppb=GM_CHANGE_DRIFT_PPB - GM_CHANGE_DRIFTING_GAP_PPB - 3300,
                        drift_ppb_s=GM_CHANGE_DRIFTING_PPB_S, rel_tol=0.0, ids=("G3.15e", "G3.15e", "G3.15f"))


def g3_gm_change_sync_fallback(ctx: Context) -> list:
    """G3.15i/j G3.15 with the neighbour rate ratio turned off while SLAVE: no rate from the Pdelay exchanges, so the
    frequency change comes from the 6 s line through the Syncs followed, the documented fallback."""
    return g3_gm_change(ctx, nrr_off=True, source="Sync", ids=("G3.15i", "G3.15i", "G3.15j"))


def _ref_pairs(ctx: Context, dut_id: bytes, t0: int, t1: int) -> list:
    """The DUT's Pdelay_Resp and the Pdelay_Resp_Follow_Up of the same sequenceId, as the tester received them after
    t0 and before t1: (Pdelay_Resp arrival, Follow_Up arrival, responseOriginTimestamp + correctionField truncated
    to ns)."""
    caps = ctx.dut_frames(dut_id, types=(gptp.PDELAY_RESP, gptp.PDELAY_RESP_FU), since=t0 + 1, until=t1 - 1)
    fus = [c for c in caps if c.type == gptp.PDELAY_RESP_FU]
    pairs = []
    for r in (c for c in caps if c.type == gptp.PDELAY_RESP):
        fu = next((f for f in fus if f.msg.hdr.seq == r.msg.hdr.seq), None)
        if fu is not None:
            pairs.append((r.ts, fu.ts, fu.msg.response_origin + int(fu.msg.hdr.correction / 65536)))
    return pairs


def _ref_rate_ratio(pairs: list, until: int):
    """The reference grading's RR: the 2/21 moving average of the consecutive pairs' rate ratios, each timed at the
    later pair's Follow_Up, the last one before `until`. None without one."""
    avg, rr = None, None
    for (a4, _, a3), (b4, bfu, b3) in zip(pairs, pairs[1:]):
        ratio = (b3 - a3) / (b4 - a4)
        avg = ratio if avg is None else (2.0 / 21.0) * ratio + (19.0 / 21.0) * avg
        if bfu < until:
            rr = avg
    return rr


def _gm_change_reference(ctx: Context, timeline: bool, ids: tuple) -> list:
    """The reference grading's configuration: both directions of Pdelay running, the tester's grandmaster on the clock
    its Pdelay responder answers on (0 ppm, cumulativeScaledRateOffset 0). From the DUT's first Announce as grandmaster
    alone, RR is taken from its Pdelay responses until its 20th Follow_Up after it; right after that Follow_Up a better
    grandmaster, 2 s, 3 s in which the DUT must not announce, 60 s following, the grandmaster stops: the first 20
    Follow_Ups of the DUT within 7.5 s all carry the TLV, a gmTimeBaseIndicator not carried before (ids[0]), and a
    scaledLastGmFreqChange within 2^41 x (RR - 1) x [0.5, 1.5] (for a negative value [1.5, 0.5]) (ids[1]), no floor.
    timeline: the reference's own: the DUT's daemon (re)started, the tester silent until the DUT has asked for a
    Pdelay exchange unanswered and is not asCapable, then its responder and its own requests start together; the DUT
    is grandmaster only for the few exchanges before the better grandmaster. Otherwise both directions run from the
    start and the DUT is grandmaster alone GM_CHANGE_ALONE_S before its Announce is waited for."""
    g, h = ids
    asker = PdelayInitiator(ctx.ep)
    quit_event = threading.Event()
    thread = threading.Thread(target=lambda: None)

    def ask():
        while not quit_event.is_set():
            t = time.monotonic()
            asker.measure()
            quit_event.wait(max(0.0, 1.0 + t - time.monotonic()))

    def start_pdelay():
        nonlocal thread
        ctx.responder()
        thread = threading.Thread(target=ask, daemon=True)
        thread.start()

    if not timeline:
        start_pdelay()
    try:
        started = now_ns()
        dut = ctx.dut(drift_ppb=GM_CHANGE_DRIFT_PPB)
        dut_id = dut.identity()

        if timeline:
            req = ctx.ep.wait_frame(lambda c: c.type == gptp.PDELAY_REQ and c.msg.hdr.source.clock == dut_id,
                                    GM_CHANGE_REF_ASK_S, since=started)
            if req is None or dut.wait_status(lambda st: not st.asCapable, 1.0) is None:
                return [(g, False, "the DUT asked for no Pdelay exchange, or is asCapable alone: %r" % dut.status())]
            a2 = now_ns()
            start_pdelay()
            wait_s = GM_CHANGE_REF_ANNOUNCE_S
        else:
            if wait_master(dut) is None:
                return [(g, False, "never MASTER alone: %r" % dut.status())]
            time.sleep(GM_CHANGE_ALONE_S)
            a2 = now_ns()
            wait_s = 3.0

        ann = ctx.ep.wait_frame(lambda c: c.type == gptp.ANNOUNCE and c.msg.hdr.source.clock == dut_id and
                                c.msg.hdr.domain == 0, wait_s, since=a2)
        if ann is None:
            return [(g, False, "no Announce of the DUT as grandmaster alone within %.1f s" % wait_s)]
        w0 = ann.ts
        deadline = w0 + int(GM_CHANGE_REF_FU_WAIT_S * 1e9)
        while True:
            fus = ctx.dut_frames(dut_id, types=gptp.FOLLOW_UP, domain=0, since=w0 + 1, until=deadline)
            if len(fus) >= GM_CHANGE_REF_FUS or now_ns() > deadline:
                break
            time.sleep(0.005)
        if len(fus) < GM_CHANGE_REF_FUS:
            return [(g, False, "%d Follow_Ups of the DUT within 7.5 s as grandmaster alone" % len(fus))]
        better = now_ns()
        gm = ctx.gm(rate_ppb=0)

        until = fus[GM_CHANGE_REF_FUS - 1].ts
        pairs = _ref_pairs(ctx, dut_id, w0, until)
        rr = _ref_rate_ratio(pairs, until)
        if rr is None:
            return [(h, False, "%d Pdelay response pairs before the 20th Follow_Up: no RR" % len(pairs))]
        before = [c.msg.info for c in fus[:GM_CHANGE_REF_FUS] if getattr(c.msg, "info", None) is not None]
        own_ppb = dut.status().tuning_ppb

        if wait_slave_to(dut, gm.identity) is None:
            return [(g, False, "never SLAVE to the tester: %r" % dut.status())]
        time.sleep(2.0)
        s0 = now_ns()
        time.sleep(GM_CHANGE_REF_SILENT_S)
        if ctx.dut_frames(dut_id, types=gptp.ANNOUNCE, domain=0, since=s0, until=now_ns()):
            return [(g, False, "the DUT kept announcing after the better grandmaster came")]
        time.sleep(GM_CHANGE_REF_FOLLOW_S)

        n0 = _log_size(dut)
        held = dut.status().tuning_ppb
        gm.send_announce = False
        gm.send_sync = False
        stop = now_ns()
        deadline = stop + int(GM_CHANGE_REF_FU_WAIT_S * 1e9)
        while True:
            fus = ctx.dut_frames(dut_id, types=gptp.FOLLOW_UP, domain=0, since=stop + 1, until=deadline - 1)
            if len(fus) >= GM_CHANGE_REF_FUS or now_ns() > deadline:
                break
            time.sleep(0.01)
        fus = fus[:GM_CHANGE_REF_FUS]
        infos = [getattr(c.msg, "info", None) for c in fus]
        got_from = _rate_source(dut, n0)
    finally:
        quit_event.set()
        if thread.is_alive():
            thread.join(timeout=2.0)

    # the attempt's record, for re-grading it from the capture: its instants on the capture's clock, the pairs
    # (t3 + correctionField, t4 the tester's receive time of the Pdelay_Resp, the Follow_Up's arrival)
    run = "%d-%s" % (time.time_ns(), os.urandom(3).hex())
    record = {"key": "%s-%s-1" % (ctx.check_name, run), "run": run, "capture": "%s.pcap" % ctx.check_name,
              "pdelay_start_ns": a2, "better_gm_ns": better, "announce_ns": w0, "window_end_ns": until,
              "stop_ns": stop, "peer_port": asker.src.pack().hex(), "pairs": [[t3, t4, fu] for t4, fu, t3 in pairs],
              "hw_valid": True, "rr_peer": rr, "rate": 0.0, "stage": "ended"}
    with open("%s/%s.record" % (ctx.outdir, ctx.check_name), "w") as f:
        f.write("GM-CHANGE-RECORD %s\n" % json.dumps(record))

    expected = 2.0 ** 41 * (rr - 1.0)
    lo = abs(expected) * (0.5 if expected > 0 else -1.5)
    hi = abs(expected) * (1.5 if expected > 0 else -0.5)
    complete = len(fus) == GM_CHANGE_REF_FUS and all(i is not None for i in infos)
    tb = sorted({i.gm_time_base_indicator for i in before})
    ta = sorted({i.gm_time_base_indicator for i in infos if i is not None})
    fa = [i.scaled_last_gm_freq_change for i in infos if i is not None]
    ok_g = complete and len(ta) == 1 and not (set(ta) & set(tb))
    ok_h = complete and all(lo <= v <= hi for v in fa) and got_from == "Pdelay as grandmaster"
    truth = 2.0 ** 41 * ((1.0 + GM_CHANGE_DRIFT_PPB * 1e-9) * (1.0 + own_ppb * 1e-9) - 1.0)
    return [
        (g, ok_g, "%d of 20 Follow_Ups with the TLV within 7.5 s of the stop; gmTimeBaseIndicator %s before, "
                  "%s after" % (sum(i is not None for i in infos), tb, ta)),
        (h, ok_h, "scaledLastGmFreqChange %s, RR %.10f from %d pairs: expected %.0f in [%.0f, %.0f] (the virtual "
                  "clocks: %.0f); rate from %s; tuning %.3f ppb held, %.3f ppb as grandmaster alone; Pdelay start "
                  "-> first Announce %.2f s -> better grandmaster %.2f s"
                  % (sorted(set(fa)), rr, len(pairs), expected, lo, hi, truth, got_from, held, own_ppb,
                     (w0 - a2) / 1e9, (better - a2) / 1e9)),
    ]


def g3_gm_change_reference(ctx: Context) -> list:
    """G3.15g/h the reference grading's configuration and timeline: the DUT grandmaster for a few Pdelay exchanges
    only, from the first it answers, before the better grandmaster comes (_gm_change_reference)."""
    return _gm_change_reference(ctx, True, ("G3.15g", "G3.15h"))


def g3_gm_change_reference_warmed(ctx: Context) -> list:
    """G3.15k/l the reference grading's configuration with both directions of Pdelay running from the start and the
    DUT grandmaster alone GM_CHANGE_ALONE_S first (_gm_change_reference)."""
    return _gm_change_reference(ctx, False, ("G3.15k", "G3.15l"))


def g3_sync_info(ctx: Context) -> list:
    """G3.11 only a Sync with its own Follow_Up is sync information (IEEE 802.1AS-2011 11.2.13: a Follow_Up of the
    Sync's sequenceId, before the next Sync); the master information ages on syncReceiptTimeout without it (10.3.10,
    3 Sync intervals), as when the Sync stops (G3.2b):
    a: Sync with no Follow_Up;
    b: every Follow_Up with a sequenceId not its Sync's."""
    ctx.responder()
    gm = ctx.gm()
    dut = ctx.dut()
    out = []

    for name, mode in (("G3.11a", "none"), ("G3.11b", "wrong_seq")):
        gm.fu_mode = "paired"

        if wait_slave_to(dut, gm.identity) is None:
            out.append((name, False, "never SLAVE to the tester: %r" % dut.status()))
            continue

        time.sleep(2.0)
        before = dut.status().syncTimeouts
        t0 = time.monotonic()
        gm.fu_mode = mode
        st = dut.wait_status(lambda s: s.syncTimeouts > before or s.portState != SLAVE, SYNC_TIMEOUT_S[1] + 1,
                             poll=0.01)
        took = time.monotonic() - t0
        ok = st is not None and SYNC_TIMEOUT_S[0] <= took <= SYNC_TIMEOUT_S[1]
        out.append((name, ok, "Sync on, Follow_Up %s: reselected after %.3f s (expected %.2f..%.2f), %r" % (
            mode, took, SYNC_TIMEOUT_S[0], SYNC_TIMEOUT_S[1], st)))

    gm.fu_mode = "paired"
    return out


def g3_follow_up_timing(ctx: Context) -> list:
    """G3.13 a Follow_Up is sync information only within its Sync's interval and before the next Sync (IEEE
    802.1AS-2011 with Cor1, 11.2.13 Figure 11-6: followUpReceiptTimeoutTime, rcvdSyncPtr the latest Sync); the
    master information ages on syncReceiptTimeout without it (10.2.7.2.1 d), 10.3.11 Figure 10-13), as when the
    Sync stops (G3.2b):
    a: each Follow_Up 150 ms after its Sync, after the next one;
    b: Sync every 250 ms at logMessageInterval -3 (125 ms), each Follow_Up 200 ms after it: past its interval,
       with no newer Sync before it;
    c: Sync every 62.5 ms at logMessageInterval -3, each Follow_Up 80 ms after it: after the next Sync, within its
       own interval at any heartbeat phase;
    d, e, f: the same Sync rates with each Follow_Up before the next Sync (60, 60, 30 ms): used, still SLAVE;
    g: the Follow_Up of every other Sync only: the newer Sync replaces the one whose Follow_Up was lost, its own
       pair is used (every 250 ms, within syncReceiptTimeout's 375 ms), still SLAVE."""
    ctx.responder()
    gm = ctx.gm()
    dut = ctx.dut()
    out = []

    cases = (
        ("G3.13a", "Sync every 125 ms, each Follow_Up 150 ms after it", 0.150, None, True),
        ("G3.13b", "Sync every 250 ms at logMessageInterval -3, each Follow_Up 200 ms after it", 0.200, 0.250, True),
        ("G3.13c", "Sync every 62.5 ms at logMessageInterval -3, each Follow_Up 80 ms after it", 0.080, 0.0625, True),
        ("G3.13d", "Sync every 125 ms, each Follow_Up 60 ms after it", 0.060, None, False),
        ("G3.13e", "Sync every 250 ms at logMessageInterval -3, each Follow_Up 60 ms after it", 0.060, 0.250, False),
        ("G3.13f", "Sync every 62.5 ms at logMessageInterval -3, each Follow_Up 30 ms after it", 0.030, 0.0625, False),
        ("G3.13g", "Sync every 125 ms, the Follow_Up of every other Sync only", 0.0, None, False),
    )

    for name, what, delay_s, interval_s, ages in cases:
        gm.fu_mode = "paired"
        gm.fu_delay_s = 0.0
        gm.sync_interval_s = None

        if wait_slave_to(dut, gm.identity) is None:
            out.append((name, False, "never SLAVE to the tester: %r" % dut.status()))
            continue

        time.sleep(2.0)
        before = dut.status().syncTimeouts
        t0 = time.monotonic()
        gm.fu_mode = "alternate" if name == "G3.13g" else "paired"
        gm.fu_delay_s = delay_s
        gm.sync_interval_s = interval_s

        if ages:
            st = dut.wait_status(lambda s: s.syncTimeouts > before or s.portState != SLAVE, SYNC_TIMEOUT_S[1] + 1,
                                 poll=0.01)
            took = time.monotonic() - t0
            ok = st is not None and SYNC_TIMEOUT_S[0] <= took <= SYNC_TIMEOUT_S[1]
            out.append((name, ok, "%s: %s after %.3f s (expected %.2f..%.2f), %r" % (
                what, "reselected" if st is not None else "still SLAVE", took, SYNC_TIMEOUT_S[0],
                SYNC_TIMEOUT_S[1], st if st is not None else dut.status())))
        else:
            moved = dut.wait_status(lambda s: s.syncTimeouts > before or s.portState != SLAVE, 3.0, poll=0.01)
            out.append((name, moved is None, "%s: %s" % (
                what, "SLAVE throughout 3 s" if moved is None else "reselected: %r" % moved)))

    gm.fu_mode = "paired"
    gm.fu_delay_s = 0.0
    gm.sync_interval_s = None
    return out


def g3_foreign_sync(ctx: Context) -> list:
    """G3.3 Sync/Follow_Up from another port identity do not move the clock."""
    ctx.responder()
    gm = ctx.gm(time_offset_ns=5_000_000)
    gm.sync_source = gptp.PortIdentity(bytes.fromhex("020000fffe0000f0"), 3)

    dut = ctx.dut(offset_ns=0, drift_ppb=0)
    since = time.monotonic()

    dut.wait_status(lambda s: s.gm_identity == gm.identity, SLAVE_WITHIN_S)
    time.sleep(6.0)

    errs = dut.vclock_errors(since)
    st = dut.status()

    moved = [e for e in errs if abs(e) > 1_000_000]
    ok = bool(errs) and not moved and st is not None and st.syncRx == 0

    out = [("G3.3", ok, "foreign Sync 5 ms ahead for 6 s: clock error max %s ns, syncRx %s" % (
        max((abs(e) for e in errs), default="n/a"), st.syncRx if st else "n/a"))]

    # positive control: the same Syncs from the announced port are used
    gm.sync_source = None
    taken = dut.wait_status(lambda s: s.syncRx > 0, 3.0)
    out.append(("G3.3-control", taken is not None, "Sync from the announcing port: syncRx %s" % (taken.syncRx if taken else 0)))

    return out


def g3_grandmaster(ctx: Context) -> list:
    """G3.4 as grandmaster: Announce, Sync and Follow_Up fields; nothing
    sent once not asCapable."""
    resp = ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G3.4", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    t0 = now_ns()
    time.sleep(6.0)

    anns = ctx.dut_frames(dut_id, types=gptp.ANNOUNCE, since=t0)
    syncs = ctx.dut_frames(dut_id, types=gptp.SYNC, since=t0, domain=0)
    fus = ctx.dut_frames(dut_id, types=gptp.FOLLOW_UP, since=t0, domain=0)
    out = []

    errors = []

    for c in anns:
        a = c.msg
        checks = {
            "majorSdoId 1": a.hdr.major_sdo_id == 1,
            "priority1 248": a.priority1 == 248,
            "clockClass 248": a.clock_class == 248,
            "grandmasterIdentity = sourcePortIdentity (byte order)": a.gm_identity == dut_id,
            "stepsRemoved 0": a.steps_removed == 0,
            "path trace [DUT]": a.path_trace == [dut_id],
            "ptpTimescale": bool(a.hdr.flags & gptp.FLAG_PTP_TIMESCALE),
            "controlField 5": a.hdr.control == 5,
        }
        errors += [k for k, ok in checks.items() if not ok]

    out.append(("G3.4a", bool(anns) and not errors, "%d Announce: %s; interval %s" % (
        len(anns), "fields as expected" if not errors else ", ".join(sorted(set(errors))), fmt_s(intervals(anns)))))

    ann_ok = len(anns) >= 2 and all(within(x, 1.0, INTERVAL_TOL) for x in intervals(anns))
    out.append(("G3.4b", ann_ok, "Announce interval " + fmt_s(intervals(anns))))

    errors = []
    by_seq = {c.msg.hdr.seq: c for c in fus}

    for c in syncs:
        s = c.msg
        f = by_seq.get(s.hdr.seq)

        checks = {
            "two-step": s.hdr.two_step,
            "logMessageInterval -3": s.hdr.log_interval == -3,
            "Sync controlField 0": s.hdr.control == 0,
            "Follow_Up for every Sync": f is not None,
            "Follow_Up information TLV": f is not None and f.msg.info is not None,
            "Follow_Up controlField 2": f is not None and f.msg.hdr.control == 2,
            # the default edition, IEEE 802.1AS-2020: twoStepFlag is defined for Sync and Pdelay_Resp only, every other
            # flag is FALSE (10.6.2.2.8, Table 10-9); on 802.1AS-2011 ptpTimescale is set too (G3.8e)
            "Follow_Up flags 0": f is not None and f.msg.hdr.flags == 0,
            "Sync flags: twoStepFlag alone": s.hdr.flags == gptp.FLAG_TWO_STEP,
            "preciseOriginTimestamp near the Sync": f is not None and abs(f.msg.precise_origin - c.ts) < 1_000_000,
        }
        errors += [k for k, ok in checks.items() if not ok]

    out.append(("G3.4c", bool(syncs) and not errors, "%d Sync: %s" % (
        len(syncs), "fields as expected" if not errors else ", ".join(sorted(set(errors))))))

    sync_ok = len(syncs) >= 10 and abs(median(intervals(syncs)) - 0.125) <= INTERVAL_TOL * 0.125
    out.append(("G3.4d", sync_ok, "Sync interval " + fmt_s(intervals(syncs))))

    # not asCapable: no Sync, no Announce
    resp.extra_delay_ns = 2 * VETH_NBTHRESH_NS
    gone = dut.wait_status(lambda s: not s.asCapable, ASCAP_DROP_WITHIN_S)

    if gone is None:
        out.append(("G3.4e", False, "asCapable never dropped: %r" % dut.status()))
        return out

    time.sleep(0.5)
    t1 = now_ns()
    time.sleep(3.0)

    sent = ctx.dut_frames(dut_id, types=(gptp.SYNC, gptp.ANNOUNCE), since=t1, domain=0)
    out.append(("G3.4e", not sent, "while not asCapable: %d Sync/Announce sent in 3 s" % len(sent)))

    return out


# ---- G4: signaling ---------------------------------------------------------------

def _path(st) -> str:
    return "none" if st is None else "[" + ", ".join(i.hex() for i in st.path_trace) + "] " + st.state_name


def g3_isolated_clock(ctx: Context) -> list:
    """G3.16 system GM selection survives a disabled physical port.

    IEEE 802.1AS-2011 10.3.12.1.4 b), g), i): select the system vector
    without a peer, retaining the physical port's DisabledPort role.
    """
    out = []
    variants = (("capable", [], True),
                ("gm-off", ["ptp gptp gmcapable off"], False),
                ("priority255", ["ptp priority 255 248"], False),
                ("slave-only", ["ptp pflags 2"], False))
    for name, config, capable in variants:
        dut = ctx.dut(config)
        dut_id = dut.identity()

        def isolated(st):
            return (st.portState == DISABLED and not st.asCapable
                    and bool(st.gmPresent) == capable
                    and st.gm_identity == (dut_id if capable else bytes(8))
                    and st.path_trace == ([dut_id] if capable else []))

        st = dut.wait_status(isolated, 2.0)
        out.append(("G3.16-" + name + "-startup", st is not None,
                    "no responder: " + _path(dut.status())))
        start = now_ns()
        time.sleep(1.0)
        sent = ctx.dut_frames(dut_id, types=(gptp.SYNC, gptp.FOLLOW_UP, gptp.ANNOUNCE),
                              since=start, domain=0)
        out.append(("G3.16-" + name + "-silent", not sent,
                    "%d master messages without asCapable" % len(sent)))

        resp = ctx.responder()
        gm = ctx.gm()
        st = wait_slave_to(dut, gm.identity)
        out.append(("G3.16-" + name + "-peer", st is not None,
                    "better peer: " + _path(dut.status())))
        # Lose asCapable while Ethernet remains up and Announce still arrives.
        resp.extra_delay_ns = 2 * VETH_NBTHRESH_NS
        st = dut.wait_status(isolated, ASCAP_DROP_WITHIN_S)
        out.append(("G3.16-" + name + "-loss", st is not None,
                    "peer delay above threshold: " + _path(dut.status())))
        time.sleep(0.3)
        start = now_ns()
        time.sleep(1.0)
        sent = ctx.dut_frames(dut_id, types=(gptp.SYNC, gptp.FOLLOW_UP, gptp.ANNOUNCE),
                              since=start, domain=0)
        out.append(("G3.16-" + name + "-loss-silent", not sent,
                    "%d master messages after asCapable loss" % len(sent)))
        resp.extra_delay_ns = 0
        st = wait_slave_to(dut, gm.identity)
        out.append(("G3.16-" + name + "-return", st is not None,
                    "peer restored: " + _path(dut.status())))
        gm.stop()
        resp.stop()
        ctx.tester_link(False)
        try:
            st = dut.wait_status(lambda x: not x.linkUp and isolated(x), 3.0)
            out.append(("G3.16-" + name + "-link-down", st is not None,
                        "link down: " + _path(dut.status())))
        finally:
            ctx.tester_link(True)
        st = dut.wait_status(lambda x: x.linkUp and isolated(x), 3.0)
        out.append(("G3.16-" + name + "-link-return", st is not None,
                    "link restored without peer: " + _path(dut.status())))
        dut.stop()
    return out


def g3_isolated_time_base(ctx: Context) -> list:
    """G3.17 a peer loss changes our time base once, even through DISABLED."""
    resp = ctx.responder()
    dut = ctx.dut()
    if wait_master(dut) is None:
        return [("G3.17", False, "never MASTER alone")]
    dut_id = dut.identity()
    start = now_ns()
    time.sleep(1.0)
    before = {i.gm_time_base_indicator for i in _fu_infos(ctx, dut_id, start, now_ns())}
    gm = ctx.gm()
    if wait_slave_to(dut, gm.identity) is None:
        return [("G3.17", False, "never SLAVE to peer")]
    time.sleep(1.0)
    resp.extra_delay_ns = 2 * VETH_NBTHRESH_NS
    if dut.wait_status(lambda st: st.portState == DISABLED, ASCAP_DROP_WITHIN_S) is None:
        return [("G3.17", False, "never DISABLED after peer loss")]
    gm.stop()
    resp.extra_delay_ns = 0
    if wait_master(dut) is None:
        return [("G3.17", False, "never MASTER after peer loss")]
    start = now_ns()
    time.sleep(1.0)
    after = {i.gm_time_base_indicator for i in _fu_infos(ctx, dut_id, start, now_ns())}
    want = {(value + 1) & 0xffff for value in before}
    out = [("G3.17a", len(before) == 1 and after == want,
            "Follow_Up time base %s before, %s after peer loss, expected %s" % (before, after, want))]
    ctx.tester_link(False)
    try:
        down = dut.wait_status(lambda st: not st.linkUp, 3.0)
    finally:
        ctx.tester_link(True)
    ready = wait_master(dut)
    start = now_ns()
    time.sleep(1.0)
    again = {i.gm_time_base_indicator for i in _fu_infos(ctx, dut_id, start, now_ns())}
    out.append(("G3.17b", down is not None and ready is not None and bool(after) and again == after,
                "local GM through link flap: time base %s then %s" % (after, again)))
    return out


def g3_path_trace(ctx: Context) -> list:
    """G3.6 the status block's path trace (IEEE 802.1AS-2020 10.3.9.23): as
    grandmaster the DUT alone; as SLAVE to a grandmaster one bridge away, the
    bridge's Announce path trace and then the DUT; a trace of 62 entries whole,
    the 63 the layout holds with the DUT; and one of 63 as none, never cut."""
    ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G3.6", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    st = dut.wait_status(lambda s: s.portState == MASTER and s.path_trace == [dut_id], 3.0)
    out = [("G3.6a", st is not None, "as grandmaster: %s" % _path(dut.status()))]

    tester_gm = bytes.fromhex("020000fffe0000a1")
    bridge = bytes.fromhex("020000fffe0000b2")
    gm = ctx.gm(identity=bridge, gm_identity=tester_gm, steps_removed=1, path_trace=[tester_gm, bridge])
    want = [tester_gm, bridge, dut_id]
    st = dut.wait_status(lambda s: s.portState == SLAVE and s.path_trace == want, SLAVE_WITHIN_S)
    out.append(("G3.6b", st is not None, "as SLAVE one bridge from the grandmaster: %s" % _path(dut.status())))

    # 802.1AS-2020 10.3.9.23 NOTE 1 allows 179 entries on 802.3 (stepsRemoved one less); the
    # status holds 63: a trace of 62 is published whole with the DUT, one of 63 as none
    # (the grandmaster, the bridges between, then the sending bridge)
    hops = [bytes.fromhex("020000fffe01%04x" % k) for k in range(61)]
    trace_62, trace_63 = [tester_gm] + hops[:60] + [bridge], [tester_gm] + hops + [bridge]
    for name, trace, want in (("G3.6c", trace_62, trace_62 + [dut_id]), ("G3.6d", trace_63, [])):
        gm.path_trace, gm.steps_removed = trace, len(trace) - 1
        st = dut.wait_status(lambda s, w=want: s.portState == SLAVE and s.path_trace == w, 5.0)
        got = dut.status()
        published = "nothing" if got is None else "%d entries" % len(got.path_trace)
        out.append((name, st is not None, "a %d-entry trace: %s published" % (len(trace), published)))
    return out


def g3_path_retain(ctx: Context) -> list:
    """G3.12 a better master's Announce without a path trace TLV:
    a: by default the path trace is then empty (IEEE 802.1AS-2020 10.3.9.23 NOTE 2, 10.3.11.2.1 d));
    b: with "ptp gptp pathretain on" it is left as it was (IEEE 802.1AS-2011 10.3.10.2.1 d): the pathTrace is
       copied only from a path trace TLV), here the DUT alone from when it was grandmaster; an Announce with a TLV
       then sets it (the master's trace, then the DUT), and one without it leaves it so."""
    out = []
    gm_id = bytes.fromhex("020000fffe0000c3")
    ctx.responder()

    for name, config in (("G3.12a", []), ("G3.12b", ["ptp gptp pathretain on"])):
        dut = ctx.dut(config)

        if wait_master(dut) is None:
            out.append((name, False, "never MASTER alone: %r" % dut.status()))
            dut.stop()
            continue

        dut_id = dut.identity()
        dut.wait_status(lambda s: s.path_trace == [dut_id], 3.0)
        gm = ctx.gm(identity=gm_id, path_trace=False)
        want = [] if name == "G3.12a" else [dut_id]
        st = dut.wait_status(lambda s, w=want: s.portState == SLAVE and s.path_trace == w, SLAVE_WITHIN_S)
        detail = "no TLV: %s" % _path(dut.status())

        if name == "G3.12b" and st is not None:
            gm.path_trace = None                     # the master's own identity as its trace
            st = dut.wait_status(lambda s: s.portState == SLAVE and s.path_trace == [gm_id, dut_id], 5.0)
            detail += "; a TLV: %s" % _path(dut.status())

            if st is not None:
                gm.path_trace = False
                time.sleep(3.0)
                st = dut.status()
                st = st if st is not None and st.path_trace == [gm_id, dut_id] else None
                detail += "; no TLV again: %s" % _path(dut.status())

        out.append((name, st is not None, detail))
        gm.send_announce = False
        gm.send_sync = False
        dut.stop()

    return out


MEAN_TOL = 0.001                 # a mean message interval: +/-0.1 %, against the exact value


def mean_interval(caps: list) -> float:
    """The mean interval of a run of captures: the first to the last over their count, so only the two ends'
    capture jitter enters it."""
    return (caps[-1].ts - caps[0].ts) / 1e9 / (len(caps) - 1) if len(caps) > 1 else float("nan")


def g3_mean_intervals(ctx: Context) -> list:
    """G3.7 as grandmaster, the mean interval of Sync, Announce and Pdelay_Req over 10 s is the exact log
    interval: 125 ms (-3), 1 s (0) and 1 s (0), within 0.1 % (IEEE 802.1AS-2020 10.7.2.1 and 11.5.2.1, a
    mean interval; 11.5.2.3, 10.7.2.2 and 11.5.2.2 the defaults; Milan v1.2 4.2.6.2.2)."""
    ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G3.7", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    t0 = now_ns()
    time.sleep(10.0)
    out = []

    for name, label, kind, nominal in (("G3.7a", "Sync", gptp.SYNC, 0.125), ("G3.7b", "Announce", gptp.ANNOUNCE, 1.0),
                                       ("G3.7c", "Pdelay_Req", gptp.PDELAY_REQ, 1.0)):
        caps = ctx.dut_frames(dut_id, types=kind, since=t0, domain=0)
        mean = mean_interval(caps)
        ok = len(caps) >= 9 and abs(mean - nominal) <= MEAN_TOL * nominal
        out.append((name, ok, "%s: mean %.6f s over %d intervals, nominal %.3f s (%+.3f %%)" % (
            label, mean, max(len(caps) - 1, 0), nominal, (mean / nominal - 1) * 100)))

    return out


GM_TIMESCALE_GAP_NS = 553_341_804_942    # as a board met it: its next grandmaster 553 s from the last one's timescale
GM_SMALL_STEP_NS = 500_000_000          # a step the coarse correction handles alone: over 20 ms, under 1 s
SKEW_SANE_PPB = 1_000_000.0             # two clocks within +/-100 ppm each (IEEE 802.1AS-2011 B.1.1), with margin
LOCK_WITHIN_S = 30.0                    # the coarse correction and the servo's settling
LOCKED_TE_NS = 1_000_000                # a time error this small, once settled
SETTLE_MIN_S = 8.0                      # the earliest a lock counts: the coarse correction takes about 1 s


def _wait_locked(dut: Dut):
    """The first status, from SETTLE_MIN_S on, of a SLAVE that reports itself locked with a time error under 1 ms and a
    tuning within +/-1000 ppm; None after LOCK_WITHIN_S.
    On software timestamps the daemon's own lock is not asked for: it needs the filtered |time error| under
    PTP_ACCURACY_LIMIT_NS (100 ns, BSP patch 0031), a hardware timestamp figure, and the per-Sync error on a veth
    with software timestamps is noise of a few hundred ns (sd about 400 ns, mean |d| about 290 ns) while the clock
    itself stays within about 100 ns of the grandmaster, so it is never earned there."""
    time.sleep(SETTLE_MIN_S)
    return dut.wait_status(lambda s: s.portState == SLAVE and (s.locked or dut.sw)
                           and abs(s.timeError_ns) < LOCKED_TE_NS
                           and abs(s.tuning_ppb) < SKEW_SANE_PPB, LOCK_WITHIN_S - SETTLE_MIN_S)


def _skews(log_path: str) -> list:
    """The coarse correction's skew compensations the DUT logged, in ppb."""
    out = []

    with open(log_path, errors="replace") as f:
        for line in f:
            if "Skew compensation:" in line:
                out.append(float(line.rsplit(":", 1)[1].split()[0]))

    return out


def g3_gm_timescale(ctx: Context) -> list:
    """G3.9 a new grandmaster on another timescale: the DUT, a slave of grandmaster A, loses it and becomes master,
    then takes grandmaster B, whose time is 553 s from A's. The coarse correction's first skew estimate must not span
    the two grandmasters (a period of A's Sync to B's), and no estimate may leave the clock's tuning beyond what two
    clocks within +/-100 ppm can need (IEEE 802.1AS-2011 B.1.1).
    a: every skew compensation logged within +/-1000 ppm (none is needed where the clock is stepped to B's time);
    b: SLAVE to B and locked, its time error under 1 ms and its tuning within +/-1000 ppm, within 30 s;
    c: then B steps its own time by 553 s: the same, from the skew compensations after the step;
    d: then by 0.5 s, which only the coarse correction handles: the same."""
    ctx.responder()
    a = ctx.gm()
    dut = ctx.dut()

    if wait_slave_to(dut, a.identity) is None:
        return [("G3.9", False, "never SLAVE to grandmaster A: %r" % dut.status())]

    time.sleep(6.0)
    a.send_sync = False
    a.send_announce = False

    if wait_master(dut) is None:
        return [("G3.9", False, "never MASTER once A went silent: %r" % dut.status())]

    time.sleep(2.0)
    b_id = bytes.fromhex("0447070000000b0b")
    b = ctx.gm(identity=b_id, time_offset_ns=GM_TIMESCALE_GAP_NS)

    if wait_slave_to(dut, b.identity) is None:
        return [("G3.9", False, "never SLAVE to grandmaster B: %r" % dut.status())]

    st = _wait_locked(dut)
    skews = _skews(dut.log_path)
    bad = [x for x in skews if abs(x) > SKEW_SANE_PPB]
    out = [("G3.9a", not bad, "%d skew compensation(s) logged: %s" % (
        len(skews), ", ".join("%.0f" % x for x in skews[:8]) or "none"))]
    last = dut.status()
    out.append(("G3.9b", st is not None, "after B came: %s; last: timeError %d ns, tuning %.0f ppb, %s" % (
        "locked" if st is not None else "not locked within %.0f s" % LOCK_WITHIN_S,
        last.timeError_ns, last.tuning_ppb, last.state_name)))

    if st is None:
        return out

    # c: the same grandmaster steps its time by as much: the first skew estimate must not span the step either
    n0 = len(skews)
    b.time_offset_ns += GM_TIMESCALE_GAP_NS
    st = _wait_locked(dut)
    after = _skews(dut.log_path)[n0:]
    bad = [x for x in after if abs(x) > SKEW_SANE_PPB]
    last = dut.status()
    out.append(("G3.9c", not bad and st is not None,
                "B stepped its time %d s: %d skew compensation(s): %s; %s; last: timeError %d ns, tuning %.0f ppb" % (
                    GM_TIMESCALE_GAP_NS // 1_000_000_000, len(after), ", ".join("%.0f" % x for x in after[:8]) or "none",
                    "locked again" if st is not None else "not locked again within %.0f s" % LOCK_WITHIN_S,
                    last.timeError_ns, last.tuning_ppb)))

    if st is None:
        return out

    # d: a step under a second, past the coarse threshold (20 ms): its first skew estimate must start after it
    n0 = len(_skews(dut.log_path))
    b.time_offset_ns += GM_SMALL_STEP_NS
    st = _wait_locked(dut)
    after = _skews(dut.log_path)[n0:]
    bad = [x for x in after if abs(x) > SKEW_SANE_PPB]
    last = dut.status()
    out.append(("G3.9d", bool(after) and not bad and st is not None,
                "B stepped its time 0.5 s: %d skew compensation(s): %s; %s; last: timeError %d ns, tuning %.0f ppb" % (
                    len(after), ", ".join("%.0f" % x for x in after[:8]) or "none",
                    "locked again" if st is not None else "not locked again within %.0f s" % LOCK_WITHIN_S,
                    last.timeError_ns, last.tuning_ppb)))

    b.send_sync = False
    b.send_announce = False
    return out


def _header_octets(caps: list) -> dict:
    """The second header octet (minorVersionPTP, versionPTP) of each message type among the captures."""
    seen = {}

    for c in caps:
        h = c.msg.hdr
        seen.setdefault(gptp.MSG_NAMES.get(h.msg_type, hex(h.msg_type)), set()).add((h.minor_version << 4) | h.version)

    return seen


# the flagField of each message type but the Announce, per edition (minorVersionPTP)
HEADER_FLAGS = {
    # IEEE 802.1AS-2020 10.6.2.2.8, Table 10-9: twoStepFlag on Sync and Pdelay_Resp; ptpTimescale on the Announce alone
    1: {"Sync": 0x0200, "Follow_Up": 0x0000, "Pdelay_Req": 0x0000, "Pdelay_Resp": 0x0200, "Pdelay_Resp_Follow_Up": 0x0000},
    # IEEE 802.1AS-2011 10.5.2.2.6, Table 10-6: ptpTimescale reserved as TRUE, which conformance testing of that edition
    # expects on these messages too (11.4.2)
    0: {"Sync": 0x0208, "Follow_Up": 0x0008, "Pdelay_Req": 0x0008, "Pdelay_Resp": 0x0208, "Pdelay_Resp_Follow_Up": 0x0008},
}


def _header_flags(caps: list) -> dict:
    """The flagField of each message type among the captures."""
    seen = {}

    for c in caps:
        h = c.msg.hdr
        seen.setdefault(gptp.MSG_NAMES.get(h.msg_type, hex(h.msg_type)), set()).add(h.flags)

    return seen


def _dut_messages(ctx: Context, dut: Dut, dut_id: bytes, seconds: float) -> list:
    """Every message the DUT sends in `seconds` as grandmaster, with a Pdelay initiator so that its Pdelay_Resp and
    Pdelay_Resp_Follow_Up are among them."""
    init = PdelayInitiator(ctx.ep)
    t0 = now_ns()
    end = time.monotonic() + seconds

    while time.monotonic() < end:
        init.measure()
        time.sleep(0.5)

    return ctx.dut_frames(dut_id, since=t0)


def g3_header_quality(ctx: Context) -> list:
    """G3.8 as grandmaster, the clock quality of the Announce and the header's minorVersionPTP.
    a: clockAccuracy 0xFE and offsetScaledLogVariance 0x436A, a clock whose values are not known (IEEE 802.1AS-2011
       8.6.2.3 b) and 8.6.2.4 b) as IEEE 802.1AS-2011/Cor1-2013 changed it; IEEE 802.1AS-2020 8.6.2.3, 8.6.2.4).
    b: by default every message carries minorVersionPTP 1 (IEEE 802.1AS-2020 10.6.2.2.4, 11.4.2.3).
    c: with "ptp gptp minorversion 0" every message's second octet is 0x02: the upper nibble is reserved in IEEE
       802.1AS-2011 (Table 10-4, Table 11-4) and sent as 0 (10.5.1, 11.4.1), the edition Milan v1.2 4.2.6 builds on.
    d, e: the flags of each message type in either edition (HEADER_FLAGS), and ptpTimescale on the Announce in both."""
    out = []
    ctx.responder()

    for name, config, want, flags_name, minor in (("G3.8b", [], 0x12, "G3.8d", 1),
                                                  ("G3.8c", ["ptp gptp minorversion 0"], 0x02, "G3.8e", 0)):
        dut = ctx.dut(config)

        if wait_master(dut) is None:
            return out + [(name, False, "never MASTER alone: %r" % dut.status())]

        dut_id = dut.identity()
        caps = _dut_messages(ctx, dut, dut_id, 4.0)

        if name == "G3.8b":
            anns = [c.msg for c in caps if c.msg.hdr.msg_type == gptp.ANNOUNCE]
            bad = sorted({"clockAccuracy 0x%02x" % a.clock_accuracy for a in anns if a.clock_accuracy != 0xFE} |
                         {"offsetScaledLogVariance 0x%04x" % a.variance for a in anns if a.variance != 0x436A})
            out.append(("G3.8a", bool(anns) and not bad, "%d Announce: %s" % (
                len(anns), "clockAccuracy 0xfe, offsetScaledLogVariance 0x436a" if not bad else ", ".join(bad))))

        seen = _header_octets(caps)
        kinds = {"Announce", "Sync", "Follow_Up", "Pdelay_Req", "Pdelay_Resp", "Pdelay_Resp_Follow_Up"}
        bad = sorted("%s %s" % (k, "/".join("0x%02x" % v for v in sorted(vs))) for k, vs in seen.items() if vs != {want})
        missing = sorted(kinds - set(seen))
        out.append((name, not bad and not missing, "second octet 0x%02x expected; %s%s" % (
            want, "every message as expected (%s)" % ", ".join(sorted(seen)) if not bad else "found " + ", ".join(bad),
            "; none sent: " + ", ".join(missing) if missing else "")))

        flags = _header_flags(caps)
        expected = HEADER_FLAGS[minor]
        bad = sorted("%s %s" % (k, "/".join("0x%04x" % v for v in sorted(flags[k]))) for k in expected
                     if k in flags and flags[k] != {expected[k]})
        bad += ["Announce without ptpTimescale"] if any(not v & gptp.FLAG_PTP_TIMESCALE for v in flags.get("Announce", ())) else []
        missing = sorted(set(expected) - set(flags))
        out.append((flags_name, not bad and not missing, "%s; %s%s" % (
            ", ".join("%s 0x%04x" % (k, v) for k, v in expected.items()),
            "every message as expected" if not bad else "found " + ", ".join(bad),
            "; none sent: " + ", ".join(missing) if missing else "")))
        dut.stop()

    return out


LIVE_EDITION_SETTLE_S = 0.5      # the line read and applied, and the Sync then in flight followed up


def g3_live_edition(ctx: Context) -> list:
    """G3.8f the edition changed on a running grandmaster ("ptp gptp minorversion" typed on its terminal, no reset):
    from then on every message carries the new edition, its minorVersionPTP and the flags of HEADER_FLAGS, and each
    Follow_Up the edition of its Sync."""
    ctx.responder()
    dut = ctx.dut(tty=True)

    if wait_master(dut) is None:
        return [("G3.8f", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    bad, pairs, frames = [], 0, 0

    for minor in (0, 1, 0):
        dut.cli("ptp gptp minorversion %d" % minor)
        time.sleep(LIVE_EDITION_SETTLE_S)
        caps = _dut_messages(ctx, dut, dut_id, 3.0)
        frames += len(caps)
        want = (minor << 4) | 2

        bad += ["to %d: %s 0x%02x" % (minor, k, v) for k, vs in sorted(_header_octets(caps).items())
                for v in sorted(vs) if v != want]
        bad += ["to %d: %s flags 0x%04x" % (minor, k, v) for k, vs in sorted(_header_flags(caps).items())
                if k in HEADER_FLAGS[minor] for v in sorted(vs) if v != HEADER_FLAGS[minor][k]]

        syncs = {c.msg.hdr.seq: c.msg.hdr for c in caps if c.msg.hdr.msg_type == gptp.SYNC}
        for c in caps:
            f = c.msg.hdr
            s = syncs.get(f.seq) if f.msg_type == gptp.FOLLOW_UP else None
            if s is not None:
                pairs += 1
                if (f.minor_version, f.flags & gptp.FLAG_PTP_TIMESCALE) != (s.minor_version,
                                                                         s.flags & gptp.FLAG_PTP_TIMESCALE):
                    bad.append("to %d: Follow_Up %d minor %d, its Sync's %d" % (minor, f.seq, f.minor_version,
                                                                              s.minor_version))

    dut.stop()
    return [("G3.8f", frames > 0 and pairs > 0 and not bad, "minorversion 0, 1, 0 typed live: %d messages, %d "
             "Sync/Follow_Up pairs; %s" % (frames, pairs, "every one in the edition set" if not bad else
                                          "%d not: %s" % (len(bad), ", ".join(sorted(set(bad))[:8]))))]


def _rates(ctx: Context, dut_id: bytes, seconds: float) -> dict:
    t0 = now_ns()
    time.sleep(seconds)

    def iv(t):
        return intervals(ctx.dut_frames(dut_id, types=t, since=t0, domain=0))

    return {
        "pdelay": iv(gptp.PDELAY_REQ),
        "sync": iv(gptp.SYNC),
        "announce": iv(gptp.ANNOUNCE),
    }


def _match(r: dict, want: dict) -> tuple:
    bad = []

    for k, nominal in want.items():
        xs = r[k]

        if nominal is None:
            if xs:
                bad.append("%s still sent (%s)" % (k, fmt_s(xs)))
        elif not xs or not within(median(xs), nominal, INTERVAL_TOL):
            bad.append("%s %s, expected %.3f s" % (k, fmt_s(xs), nominal))

    return (not bad, "; ".join(bad) if bad else "as requested")


def g4_signaling(ctx: Context) -> list:
    """G4.1 message interval requests set the DUT's intervals; G4.2 a malformed
    or foreign TLV changes nothing."""
    ctx.responder()
    dut = ctx.dut()

    if wait_master(dut) is None:
        return [("G4.1", False, "never MASTER alone: %r" % dut.status())]

    dut_id = dut.identity()
    out = []
    seq = [0]

    def ask(ldi, tsi, ai, extra=b""):
        seq[0] += 1
        req = None if ldi is None else gptp.MsgIntervalReqTlv(ldi, tsi, ai)
        send_signaling(ctx.ep, req, seq=seq[0], extra=extra)
        time.sleep(0.3)

    ask(1, -2, 1)
    ok, d = _match(_rates(ctx, dut_id, 7.0), {"pdelay": 2.0, "sync": 0.25, "announce": 2.0})
    out.append(("G4.1-set", ok, "linkDelay 1, timeSync -2, announce 1: " + d))

    ask(gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE)
    ok, d = _match(_rates(ctx, dut_id, 5.0), {"pdelay": 2.0, "sync": 0.25, "announce": 2.0})
    out.append(("G4.1-no-change", ok, "-128 everywhere: " + d))

    ask(gptp.INTERVAL_INITIAL, gptp.INTERVAL_INITIAL, gptp.INTERVAL_INITIAL)
    ok, d = _match(_rates(ctx, dut_id, 4.0), {"pdelay": 1.0, "sync": 0.125, "announce": 1.0})
    out.append(("G4.1-initial", ok, "126 everywhere: " + d))

    ask(gptp.INTERVAL_STOP, gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE)
    ok, d = _match(_rates(ctx, dut_id, 4.0), {"pdelay": None, "sync": 0.125})
    out.append(("G4.1-stop", ok, "127 for linkDelay: " + d))

    ask(gptp.INTERVAL_INITIAL, gptp.INTERVAL_NO_CHANGE, gptp.INTERVAL_NO_CHANGE)
    time.sleep(1.5)

    # G4.2: a request in a foreign organization, then one with a bad length
    foreign = gptp.Tlv(
        gptp.TLV_ORGANIZATION_EXTENSION,
        bytes.fromhex("001122") + (2).to_bytes(3, "big") + bytes([1, 0xFE, 1, 6, 0, 0]),
    ).pack()

    short = gptp.Tlv(
        gptp.TLV_ORGANIZATION_EXTENSION,
        gptp.ORG_IEEE_8021 + (2).to_bytes(3, "big") + bytes([1, 0xFE]),
    ).pack()

    ask(None, None, None, extra=foreign)
    ask(None, None, None, extra=short)

    ok, d = _match(_rates(ctx, dut_id, 4.0), {"pdelay": 1.0, "sync": 0.125, "announce": 1.0})
    out.append(("G4.2", ok and dut.alive(), "foreign organization and short TLV: " + d))

    return out


# ---- G5: reverse sync -------------------------------------------------------------

def _rsync_frames(ctx: Context, dut_id: bytes, since: int, until: Optional[int] = None) -> list:
    return [c for c in ctx.dut_frames(dut_id, types=gptp.SYNC, since=since, until=until) if c.domain != 0]


def g5_rsync_messages(ctx: Context) -> list:
    """G5.1 off by default; when on: its domain only, its rate, two-step, the TLV."""
    out = []

    ctx.responder()
    gm = ctx.gm()

    # off by default
    dut = ctx.dut()
    wait_slave_to(dut, gm.identity)
    dut_id = dut.identity()
    t0 = now_ns()
    time.sleep(4.0)

    others = [c for c in ctx.dut_frames(dut_id, since=t0) if c.domain != 0]
    st = dut.status()
    out.append(("G5.1-default-off", not others and st is not None and not st.rsyncEnabled,
                "%d frames on other domains, rsyncEnabled %s" % (len(others), st.rsyncEnabled if st else "n/a")))
    dut.stop()

    variants = [
        ("default", ["ptp rsync on", "ptp rsync domain 1"], RSYNC_DEFAULT_S),
        ("interval 200 ms", ["ptp rsync on", "ptp rsync domain 1", "ptp rsync interval 200"], 0.200),
    ]

    if RSYNC_RATE_IS_INTERVAL_PCT:
        variants.append(("rate 50 %", ["ptp rsync on", "ptp rsync domain 1", "ptp rsync rate 50"], 0.5 * 0.125))

    for name, cfg, nominal in variants:
        dut = ctx.dut(config=cfg)

        if wait_slave_to(dut, gm.identity) is None:
            out.append(("G5.1-" + name, False, "never SLAVE: %r" % dut.status()))
            dut.stop()
            continue

        dut_id = dut.identity()
        t0 = now_ns()
        time.sleep(5.0)

        # the window's Syncs, and their Follow_Ups a moment later: one sent at the window's end is still paired
        t1 = now_ns()
        time.sleep(RSYNC_FU_GRACE_S)
        rs = _rsync_frames(ctx, dut_id, t0, t1)
        fus = {c.msg.hdr.seq: c for c in ctx.dut_frames(dut_id, types=gptp.FOLLOW_UP, since=t0) if c.domain == 1}
        dom0 = ctx.dut_frames(dut_id, types=(gptp.SYNC, gptp.FOLLOW_UP), since=t0, domain=0)

        errors = []

        for c in rs:
            f = fus.get(c.msg.hdr.seq)

            checks = {
                "domain 1": c.domain == 1,
                "two-step": c.msg.hdr.two_step,
                "Follow_Up paired": f is not None,
                "Follow_Up information TLV": f is not None and f.msg.info is not None,
            }
            errors += [k for k, ok in checks.items() if not ok]

        ivs = intervals(rs)
        rate_ok = len(rs) >= 10 and within(median(ivs), nominal, RSYNC_INTERVAL_TOL)

        ok = rate_ok and not errors and not dom0
        out.append(("G5.1-" + name, ok, "%d reverse Sync, interval %s (expected %.4f +/-%d %%), %s, %d Sync/Follow_Up on domain 0" % (
            len(rs), fmt_s(ivs), nominal, RSYNC_INTERVAL_TOL * 100,
            "fields as expected" if not errors else ", ".join(sorted(set(errors))), len(dom0))))

        dut.stop()

    return out


def g5_rsync_error(ctx: Context) -> list:
    """G5.2 the time error from reverse sync agrees with the DUT's own; G5.3
    reverse sync goes on in holdover."""
    out = []

    ctx.responder()
    gm = ctx.gm()
    rx = ctx.role(ReverseSyncReceiver(ctx.ep, 1))

    dut = ctx.dut(config=["ptp rsync on", "ptp rsync domain 1"], offset_ns=3_000_000, drift_ppb=30_000)

    if wait_slave_to(dut, gm.identity) is None:
        return [("G5.2", False, "never SLAVE: %r" % dut.status())]

    locked = dut.wait_status(lambda s: s.locked, 30.0)
    time.sleep(5.0)

    t0 = now_ns()
    m0 = time.monotonic()
    reported = []

    for _ in range(40):
        st = dut.status()

        if st is not None:
            reported.append(st.timeError_ns)

        time.sleep(0.25)

    link = dut.status().meanLinkDelay_ns
    egress = rx.time_errors(link, since=t0)
    truth = dut.vclock_errors(m0)

    if not egress or not truth or not reported:
        return [("G5.2", False, "egress samples %d, vclock-error lines %d (is -v printing?), status samples %d" % (
            len(egress), len(truth), len(reported)))]

    e = statistics.mean(egress)
    r = statistics.mean(reported)
    g = statistics.mean(truth)

    ok = abs(e - r) <= TE_AGREE_NS and abs(e - g) <= TE_AGREE_NS
    out.append(("G5.2", ok, "time error by reverse sync %.0f ns (n %d, sd %.0f), reported %.0f, virtual clock %.0f; agree within %d; locked %s" % (
        e, len(egress), statistics.pstdev(egress), r, g, TE_AGREE_NS, locked is not None)))

    # holdover: the grandmaster stops, reverse sync does not
    gm.send_sync = False
    gm.send_announce = False

    time.sleep(1.0)
    t1 = now_ns()
    time.sleep(5.0)

    held = [s for s in rx.samples if s[0] >= t1]
    expected = 5.0 / RSYNC_DEFAULT_S

    drift = ""
    if len(held) >= 2:
        pts = [((s[0] - t1) / 1e9, s[1] + link - s[0]) for s in held]
        drift = ", drift %+.3f ppm" % (slope(pts) / 1e3)

    out.append(("G5.3", len(held) >= 0.8 * expected, "grandmaster gone: %d reverse Sync in 5 s (expected about %.0f)%s" % (
        len(held), expected, drift)))

    return out


# ---- the registry ----------------------------------------------------------------

CHECKS = [
    ("g1-link", g1_link),
    ("g1-daemon", g1_daemon),
    ("g2-cadence", g2_cadence),
    ("g2-rate-delay", g2_rate_delay),
    ("g2-latency", g2_latency),
    ("g2-latency-speed", g2_latency_speed),
    ("g2-ascapable", g2_ascapable),
    ("g2-cease", g2_cease),
    ("g2-responder", g2_responder),
    ("g3-bmca", g3_bmca),
    ("g3-timeouts", g3_timeouts),
    ("g3-aging-instant", g3_aging_instant),
    ("g3-gm-change", g3_gm_change),
    ("g3-gm-change-late-follow-up", g3_gm_change_late_follow_up),
    ("g3-gm-change-drifting", g3_gm_change_drifting),
    ("g3-gm-change-sync-fallback", g3_gm_change_sync_fallback),
    ("g3-gm-change-reference", g3_gm_change_reference),
    ("g3-gm-change-reference-warmed", g3_gm_change_reference_warmed),
    ("g3-sync-info", g3_sync_info),
    ("g3-follow-up-timing", g3_follow_up_timing),
    ("g3-slave-silent", g3_slave_silent),
    ("g3-foreign-sync", g3_foreign_sync),
    ("g3-grandmaster", g3_grandmaster),
    ("g3-mean-intervals", g3_mean_intervals),
    ("g3-header-quality", g3_header_quality),
    ("g3-live-edition", g3_live_edition),
    ("g3-gm-timescale", g3_gm_timescale),
    ("g3-isolated-clock", g3_isolated_clock),
    ("g3-isolated-time-base", g3_isolated_time_base),
    ("g3-path-trace", g3_path_trace),
    ("g3-path-retain", g3_path_retain),
    ("g4-signaling", g4_signaling),
    ("g5-rsync-messages", g5_rsync_messages),
    ("g5-rsync-error", g5_rsync_error),
]
