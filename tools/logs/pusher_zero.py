"""Where the pusher's zero moved: the belt-skip report (2026-12-07, user: "as long as we can reconstruct it with the log data we have ... maybe an offline tool").

The pusher's angle comes from its encoder. If the belt skips, the encoder and the arm part company and the angle is wrong from then on, until a pusher check finds the arm at CS4 and corrects the zero.
So the log already holds the evidence, in the pusher check's lines (Pusher check, specs/pusher.md):
    PUSHER CHECK look: arm at A deg by the zero (expected E), CS4 SEES / does not see the arm      one per check: the error is A - E when CS4 sees the arm
    PUSHER CHECK: zero corrected by S deg from ...                                                     a sweep found the arm elsewhere and moved the zero by S
    PUSHER CHECK LOST ...                                                                              a sweep of 420 deg did not find the arm
    PUSHER ZERO: ASSUMED at HOLD at this init                                                          a fresh zero: the arm was taken to be at the HOLD (the chain of corrections starts again)
This reads those lines from every log, in time order, and gives for each log the looks (how many, and the median and range of the error when CS4 saw the arm), each correction, and the running total of the
corrections since the last assumed zero. A correction of CORRECTION_FLAG deg or more is marked: the belt slipped, the arm was moved by hand or bumped, or the sweep itself was wrong (a bring-up opmode that
moves the arm by hand will show those too: the opmode is shown beside each log).

    python tools/logs/pusher_zero.py                      # every log under robot-logs/
    python tools/logs/pusher_zero.py --since 2026-12-05   # from a date on
    python tools/logs/pusher_zero.py robot-logs/2026-12-05/212913_teleop.log ...
    python tools/logs/pusher_zero.py --quiet              # only the logs that have a flagged correction, and the summary
"""
import argparse
import glob
import os
import re
import statistics
import sys

CORRECTION_FLAG = 10.0   # deg: a correction this big or bigger is marked
TOOTH_DEG = 18.0         # one belt tooth on the pusher (specs/pusher.md section 7): a slip is a whole number of these

LOOK = re.compile(r"PUSHER CHECK look: arm at (-?[\d.]+) deg by the zero \(expected (-?[\d.]+)\), CS4 (SEES|does not see) the arm")
CORRECTED = re.compile(r"PUSHER CHECK: zero corrected by ([+-]?[\d.]+) deg from (.*)")


def events(path):
    out = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if not line.startswith("E,"):
                continue
            parts = line.rstrip("\n").split(",", 2)
            if len(parts) < 3:
                continue
            try:
                out.append((float(parts[1]), parts[2]))
            except ValueError:
                pass
    return out


def kind_of(path):
    base = os.path.basename(path)
    m = re.search(r"_([a-z]+)\.log$", base)
    return m.group(1) if m else "?"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--since", help="a date, YYYY-MM-DD: only the logs of that day and after")
    ap.add_argument("--flag", type=float, default=CORRECTION_FLAG, help="mark corrections of at least this many degrees (default %.0f)" % CORRECTION_FLAG)
    ap.add_argument("--quiet", action="store_true", help="only the logs with a marked correction, and the summary")
    args = ap.parse_args()
    paths = args.logs or sorted(glob.glob(os.path.join("robot-logs", "20??-??-??", "*.log")))
    if args.since:
        paths = [p for p in paths if os.path.basename(os.path.dirname(p)) >= args.since]
    if not paths:
        sys.exit("No logs found.")
    chain = 0.0              # running total of the corrections since the last assumed zero
    total_corr, flagged, lost_total, looks_total = 0, [], 0, 0
    all_errors = []
    for p in paths:
        ev = events(p)
        looks, corrs, lost, fresh = [], [], 0, False
        for t, text in ev:
            if text.startswith("PUSHER ZERO: ASSUMED"):
                fresh = True
                chain = 0.0
            m = LOOK.search(text)
            if m:
                looks.append((t, float(m.group(1)), float(m.group(2)), m.group(3) == "SEES"))
                continue
            m = CORRECTED.search(text)
            if m:
                shift = float(m.group(1))
                chain += shift
                corrs.append((t, shift, chain, m.group(2)))
                continue
            if text.startswith("PUSHER CHECK LOST"):
                lost += 1
        if not (looks or corrs or lost or fresh):
            continue
        seen = [a - e for (_, a, e, s) in looks if s]
        all_errors += seen
        big = [c for c in corrs if abs(c[1]) >= args.flag]
        total_corr += len(corrs)
        lost_total += lost
        looks_total += len(looks)
        flagged += [(p, c) for c in big]
        if args.quiet and not big and not lost:
            continue
        day = os.path.basename(os.path.dirname(p))
        print("%s/%s  [%s]  %s%d looks (%d with CS4 seeing the arm)%s%s" % (
            day, os.path.basename(p), kind_of(p), "FRESH ZERO, " if fresh else "", len(looks), len(seen),
            (", error to expected: median %+.1f, range %+.1f to %+.1f deg" % (statistics.median(seen), min(seen), max(seen))) if seen else "",
            (", %d LOST (no arm seen in a 420 deg sweep)" % lost) if lost else ""))
        for t, shift, run, how in corrs:
            print("    t %7.1f s  zero corrected by %+6.1f deg = %+.1f belt teeth   (total since the last assumed zero %+7.1f)%s   %s" % (
                t, shift, shift / TOOTH_DEG, run, "   <-- MARKED" if abs(shift) >= args.flag else "", how[:60]))
    print("\nSUMMARY: %d logs read, %d checks looked, %d corrections (%d of %.0f deg or more), %d LOST sweeps." % (len(paths), looks_total, total_corr, len(flagged), args.flag, lost_total))
    if all_errors:
        print("When CS4 saw the arm the error to the expected 326.7 deg was: median %+.1f deg, middle 90 %% from %+.1f to %+.1f deg (%d looks)." % (
            statistics.median(all_errors), sorted(all_errors)[int(0.05 * (len(all_errors) - 1))], sorted(all_errors)[int(0.95 * (len(all_errors) - 1))], len(all_errors)))
    print("A look error that is steady and small is the sensor's own window; a correction of tens of degrees is the zero moving: read the opmode beside the log before blaming the belt.")


if __name__ == "__main__":
    main()
