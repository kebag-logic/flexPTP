# SPDX-License-Identifier: MIT
# Copyright Kebag-Logic, 2026
"""run.py - run the conformance checks against flexptpd. Inside the network
namespace run.sh builds; on its own only with an existing veth pair.

usage: run.py --flexptpd BIN --dut-if IF --tester-if IF --out DIR [-k PATTERN] [--list]

Prints one PASS / FAIL line per check ID, writes DIR/summary.txt, and one
pcap and DUT log per check. Exit 0 when every check passed.

Against the test double (mock_flexptpd.py), a check it lists in UNMODELLED is
expected to fail: XFAIL. One that passes there is XPASS, and fails the run, as
does a listed ID the full suite no longer has: the list stays exact.
"""

import argparse
import os
import sys
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from checks import CHECKS, Context      # noqa: E402
from dut import DutError                # noqa: E402


def unmodelled_checks(daemon: str) -> dict:
    """The test double's UNMODELLED table, {check ID: reason}; empty for a real daemon."""
    if os.path.basename(daemon) != "mock_flexptpd.py":
        return {}
    from mock_flexptpd import UNMODELLED
    return UNMODELLED


def stale(unmodelled: dict, results: list) -> list:
    """The listed IDs no check reported: the table names checks the suite no longer has."""
    seen = {cid for cid, _, _ in results}
    return sorted(set(unmodelled) - seen)


def verdict(cid: str, ok: bool, unmodelled: dict) -> str:
    """PASS or FAIL; XFAIL or XPASS for a check the test double does not model."""
    if cid in unmodelled:
        return "XPASS" if ok else "XFAIL"
    return "PASS" if ok else "FAIL"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--flexptpd", required=True)
    ap.add_argument("--dut-if", default="vethA")
    ap.add_argument("--tester-if", default="vethB")
    ap.add_argument("--out", required=True)
    ap.add_argument("-k", "--filter", default="", help="run the checks whose name contains this")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    selected = [(n, f) for n, f in CHECKS if args.filter in n]

    if args.list:
        for n, f in selected:
            print("%-20s %s" % (n, (f.__doc__ or "").strip().splitlines()[0]))
        return 0

    os.makedirs(args.out, exist_ok=True)

    ctx = Context(os.path.abspath(args.flexptpd), args.dut_if, args.tester_if, args.out)
    unmodelled = unmodelled_checks(args.flexptpd)
    results = []

    for name, fn in selected:
        print("--- %s: %s" % (name, (fn.__doc__ or "").strip().splitlines()[0]), flush=True)
        t0 = time.monotonic()

        try:
            ctx.begin(name)
            rows = fn(ctx)
        except DutError as e:
            rows = [(name, False, "DUT: %s" % e)]
        except Exception:
            rows = [(name, False, "ERROR: " + traceback.format_exc().strip().replace("\n", " | "))]
        finally:
            ctx.end()

        for cid, ok, detail in rows:
            v = verdict(cid, ok, unmodelled)
            if v == "XFAIL":
                detail = "%s (not modelled: %s)" % (detail, unmodelled[cid])
            print("%s %-22s %s" % (v, cid, detail), flush=True)
            results.append((cid, v, detail))

        print("    (%.0f s)" % (time.monotonic() - t0), flush=True)

    if not args.filter:
        for cid in stale(unmodelled, results):
            print("STALE %-22s listed as not modelled, but no check has this ID" % cid, flush=True)
            results.append((cid, "STALE", "listed as not modelled, but no check has this ID"))

    checks = [r for r in results if r[1] != "STALE"]
    failed = [r for r in results if r[1] in ("FAIL", "XPASS", "STALE")]
    expected = [r for r in results if r[1] == "XFAIL"]

    with open(os.path.join(args.out, "summary.txt"), "w") as f:
        for cid, v, detail in results:
            f.write("%s %s %s\n" % (v, cid, detail))

    print("RESULT: %s (%d checks, %d failed, %d not modelled by the test double), evidence in %s" % (
        "PASS" if not failed else "FAIL", len(checks), len(failed), len(expected), args.out))

    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
