"""What each piece of an auto costs in seconds, from the AUTO TIMING lines of the auto logs (2026-12-07, for specs/auto-pieces.md).

    python tools/logs/auto_piece_times.py                       # every auto log under robot-logs/, all programs
    python tools/logs/auto_piece_times.py --program Solo        # one program (a part of its name, case-insensitive)
    python tools/logs/auto_piece_times.py --since 2026-11-19    # from a date on (the code and the leg power changed over time)
    python tools/logs/auto_piece_times.py --runs                # one line per run: program, finish time, steps, drives that timed out

Each step of an auto writes `AUTO TIMING <step> <seconds> s ( <start> to <end> s into the auto)`. The step names carry the thing they did ("drive: east helper (outside the support rails)",
"launch (wait + salvo): garden pollen"); this groups them by the part before the colon and the leg's own name, so the same piece in different programs lands in one row. For each row: how many
times it was seen, the median, the shortest and the longest.

A wait until a time (DuoKit.waitUntil: the partner's tip, Daryl's last salvo) writes no AUTO TIMING line, only `AUTO WAIT <label> until <t> s: waited <s> s (...)` (2026-12-07: both tools read these too).
Each is counted as a step named "wait: <label>" and gets its own row (a wait of 6 s for a partner and one that had already passed, 0 s, are different things); it has no start and end time of its own, so it does not move
the "last ends" of --runs, which is the end of the last AUTO TIMING step. The numbers are of the code and the leg power of their day (legs ran at 0.6 power, then 0.85, then 1.0 in places; see
specs/auto-pieces.md); use --since to look at only the newer ones. A drive that ends by its time cap shows the cap, not the travel time (the flower ram is 0.6 s by design).
"""
import argparse
import glob
import os
import re
import statistics

TIMING = re.compile(r"AUTO TIMING (.+?)\s+([\d.]+) s\s+\(\s*([\d.]+) to\s+([\d.]+) s into the auto\)")
WAIT = re.compile(r"AUTO WAIT (.+?)\s+until [\d.]+ s: waited ([\d.]+) s")   # DuoKit.waitUntil: the only line a wait writes


def runs(root, since, program):
    for path in sorted(glob.glob(os.path.join(root, "*-*-*", "*_auto.log"))):
        day = os.path.basename(os.path.dirname(path))
        if day < since:
            continue
        name = None
        steps = []
        ended = None
        timed_out = 0
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                if line.startswith("# ") and ", opened" in line and name is None:
                    name = line[2:].split(", opened")[0].strip()
                elif line.startswith("E,"):
                    p = line.rstrip("\n").split(",", 2)
                    if len(p) < 3:
                        continue
                    if p[2].startswith("DRIVE TIMED OUT"):
                        timed_out += 1
                    if p[2].startswith("AUTO TIMING") and not p[2].startswith("AUTO TIMING total"):
                        m = TIMING.search(p[2])
                        if m:
                            steps.append((m.group(1).strip(), float(m.group(2)), float(m.group(3)), float(m.group(4))))
                            ended = float(m.group(4))
                    elif p[2].startswith("AUTO WAIT"):
                        m = WAIT.search(p[2])
                        if m:
                            steps.append(("wait: " + m.group(1).strip(), float(m.group(2)), None, None))   # no start and end of its own: `ended` stays the last AUTO TIMING step's
        if name and steps and (program is None or program.lower() in name.lower()):
            yield path, day, name, steps, ended, timed_out


def key(step):
    # "launch (wait + salvo): garden pollen" -> "launch (wait + salvo)" ; "drive: east helper (outside the support rails)" and "wait: last salvo (as late as the park allows)" stay whole ; "aim: preload" -> "aim"
    if step.startswith("drive:") or step.startswith("wait:"):
        return step
    return step.split(":")[0].strip()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default="robot-logs")
    ap.add_argument("--program")
    ap.add_argument("--since", default="0000-00-00")
    ap.add_argument("--runs", action="store_true")
    args = ap.parse_args()
    rows = {}
    n_runs = 0
    for path, day, name, steps, ended, timed_out in runs(args.root, args.since, args.program):
        n_runs += 1
        if args.runs:
            print("%s %s %-26s %2d steps, last ends %5.1f s, drives timed out %d" % (day, os.path.basename(path)[:6], name, len(steps), ended or 0, timed_out))
        for step, dur, a, b in steps:
            rows.setdefault(key(step), []).append(dur)
    if args.runs:
        return
    print("%d runs. step (the part before the colon; drives by their leg name) | seen | median | min | max (seconds)" % n_runs)
    for k in sorted(rows, key=lambda k: -len(rows[k])):
        v = rows[k]
        print("  %-78s %4d  %5.2f  %5.2f  %5.2f" % (k[:78], len(v), statistics.median(v), min(v), max(v)))


if __name__ == "__main__":
    main()
