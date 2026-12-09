"""Aim lock stall check (PC only), 2026-12-09.

For every TeleOp launch that waited for the target lock ("LAUNCH queued until the lock is ALIGNED" or, from the
start-held build, "LAUNCH START HELD"), report how the wait ended and whether the robot was STALLED just outside
the aligned window: the last 0.4 s before the outcome all at 2.0 to 3.5 deg of error and the error changing less
than 0.3 deg.

Before TargetLock.kStatic went 0.05 -> 0.09 (2026-12-09), the TeleOps of 2026-12-05 to 12-08 gave:
aligned 145 (4 stalled first), dropped 6 (all 6 stalled), second press 50 (18 stalled).
After the change the stalled counts should be about 0. Also look at overshoot: the largest swing past the target.

Usage: python tools/logs/aim_stall_check.py robot-logs/2026-12-1*  (folders or teleop.log files; default all)
"""
import collections
import glob
import os
import sys

STARTS = ("LAUNCH queued until the lock is ALIGNED", "LAUNCH START HELD")
ENDS = ("LAUNCH released", "LAUNCH START released", "LAUNCH queue dropped", "LAUNCH dropped")


def files(args):
    out = []
    for a in args or ["robot-logs/*"]:
        for p in glob.glob(a):
            out += sorted(glob.glob(os.path.join(p, "*teleop.log"))) if os.path.isdir(p) else [p]
    return out


def main():
    tally = collections.Counter()
    overs = []
    stalled_rows = []
    for f in files(sys.argv[1:]):
        lines = open(f, errors="replace").read().splitlines()
        hdr = next((l.split(",") for l in lines if l.startswith("H,")), None)
        if not hdr or "lock_err_deg" not in hdr:
            continue
        ie, ic = hdr.index("lock_err_deg"), hdr.index("cmd_turn")
        iv = hdr.index("volt") if "volt" in hdr else None
        rows = []
        for l in lines:
            if l.startswith("S,"):
                p = l.split(",")
                try:
                    rows.append((float(p[1]), float(p[ie]), float(p[ic]), p[iv] if iv is not None else ""))
                except (ValueError, IndexError):
                    pass
        ev = [(float(l.split(",")[1]), l.split(",", 2)[2]) for l in lines if l.startswith("E,") and ",TR " not in l]
        for i, (t, e) in enumerate(ev):
            if not e.startswith(STARTS):
                continue
            nxt = next(((t2, e2) for t2, e2 in ev[i + 1:] if e2.startswith(ENDS + STARTS)), None)
            if nxt is None:
                continue
            if nxt[1].startswith(STARTS):
                kind = "second press"
            elif "dropped" in nxt[1]:
                kind = "dropped"
            else:
                kind = "aligned"
            seg = [r for r in rows if t <= r[0] <= nxt[0]]
            last = [r for r in seg if r[0] >= nxt[0] - 0.4]
            stalled = len(last) >= 2 and all(2.0 < abs(r[1]) < 3.5 for r in last) and abs(last[-1][1] - last[0][1]) < 0.3
            tally[(kind, stalled)] += 1
            if seg:
                e0 = seg[0][1]
                overs.append(max([abs(r[1]) for r in seg if (r[1] > 0) != (e0 > 0)], default=0.0))
            if stalled:
                r = last[-1]
                stalled_rows.append("  %s t=%.1f %s: error %+.1f, command %+.2f, %s V" % (os.path.basename(f), t, kind, r[1], r[2], r[3]))
    for kind in ("aligned", "dropped", "second press"):
        n = tally[(kind, False)] + tally[(kind, True)]
        print("%-13s %4d  stalled 2-3.5 deg at the end: %d" % (kind, n, tally[(kind, True)]))
    if overs:
        big = sorted(overs)
        print("overshoot past the target: largest %.1f deg, %d of %d over 2 deg" % (big[-1], sum(o > 2 for o in big), len(big)))
    if stalled_rows:
        print("stalled waits:")
        print("\n".join(stalled_rows))


if __name__ == "__main__":
    main()
