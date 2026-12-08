"""The EXIT CHECK: after the match, which elements of each salvo were seen leaving the track, from the motors' own signals (specs/tools.md 4.2).

    python tools/logs/exit_check.py robot-logs\\<day>\\<run>.log [more logs]          # one line per salvo: the load, CS4's kind at the start, the first run's count, each element seen or not
    python tools/logs/exit_check.py <logs> --detail                                    # ... and every element's numbers (arm angle, pusher drop or effort, flywheel dip, current rise)
    python tools/logs/exit_check.py <logs> --truth truth.csv                           # judge against loads you wrote down (lines: run,salvo,load   e.g. 022738_teleop,3,PPPP)

Nothing here runs on the robot. Built 2026-12-08 (user) from the exit-dip assessment of that day; the limits below are PROVISIONAL until a data session with written-down loads.

WHAT IS MEASURED. As the arm pushes an element into the flywheel, both motors feel it:
  * the PUSHER slows (a one-sweep salvo runs at a steady power, so its speed dips), or, in a position move (the mixed salvo), the PID adds power over the feed-forward and the
    speed hardly changes. The arm speed is the hub's pusher_vel (steps of 20 ticks/s, yet it told 4 pollens from 3 better than a speed worked out from the logged angle);
    the effort is pusher_power less pusher_ff (columns from 2026-12-08; older logs have no plan, so in their mixed salvos only the speed is judged);
  * the FLYWHEEL slows: the speed at the element's exit less the lowest speed in the next EXIT_FLY_AFTER_DEG of arm travel (from fly_ticks over two rows where the log has it,
    else the hub's fly_vel);
  * the CURRENT of either motor rises: only judged where the log read it on every loop (from 2026-12-08, Mechanisms.CURRENT_EVERY_LOOP_IN_SALVO; the Mixed Salvo Test every 40 ms).

WHERE AN ELEMENT LEAVES. A packed row leaves at fixed arm angles (from the HOLD the salvo started at), measured 2026-12-08 on one-kind salvos: the LAST element at EXIT_END_DEG of
its kind, and each element before it one SPACING earlier per element behind it (pollen 57.5, nectar 92.5: the dip lattices 140/198/255/313 and 125/215/310). A mixed row uses the
same rule with each element's own spacing: NOT yet checked against a written-down mixed load. A window of -EXIT_BEFORE_DEG / +EXIT_AFTER_DEG around the predicted angle is searched
(the exits of 2026-12-07/08 ran later than the robot's own plan).

THE FIRST RUN. CS4 reads the front element's kind before the arm moves (its TR reads, else the slot letter). The row's earliest exit then gives the first run's count: the tool tries
1 to 4 elements of CS4's kind in front of the rest of the robot's load and takes the largest count whose earliest exit is SEEN or WEAK (a shorter row leaves almost nothing at a
longer row's first exit; nectar: SEEN only, no nectar truth yet). Tuner salvos of 2026-12-08 (truth: a pollen left at CS1 after the salvo means 3 launched): 4 pollens counted 4 in 40 of 41, 3 pollens counted 3 in 11 of 13. An exit the arm had already passed at the start cannot be checked: then the count is "at least".

SEEN, WEAK, NOT SEEN. An element is SEEN when one signal passes its SEEN limit, WEAK when the pusher or a current passes only half of it (the flywheel's speed, in steps
of 20, is never WEAK), NOT SEEN otherwise, "-" when nothing could be judged
(the arm was at or past the exit at the start, or slower than EXIT_MIN_ARM_DPS before it and no other signal). A missing LAST pollen is normal (its dip falls in the arm's own
slowing at the end of the stroke, 2 of 86 strong in the 4-pollen salvos); a missing MIDDLE element is the flag worth a look (a gap, a slow exit, a jam).
"""
import argparse
import collections
import csv
import os
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from load_fit import read_log, track_reads, cs4_raw_letter   # noqa: E402

TICKS_PER_DEG = 751.8 / 360.0                # Pusher.TICKS_PER_REV
EXIT_END_DEG = {"P": 313.0, "N": 310.0}      # the last element's exit, measured 2026-12-08 (one-kind salvos)
SPACING_DEG = {"P": 57.5, "N": 92.5}         # one element's share of the lattice (pollen = W_POLLEN_DEG; nectar measured, the robot's width is 85.1)
EXIT_BEFORE_DEG, EXIT_AFTER_DEG = 15.0, 30.0
EXIT_FLY_AFTER_DEG = 50.0                    # as the robot's own per-element dip (MixedSalvo: "the lowest speed to 50 deg after the exit")
EXIT_RING_DEG = 30.0                         # the pusher's speed before the window is the highest in this much arm travel before it
EXIT_MIN_ARM_DPS = 150.0                     # below this before the window the pusher's speed is not judged (the arm starting or stopping)
REACH_MARGIN_DEG = 20.0                      # an exit this close to (or behind) the start angle cannot be judged: the arm is still speeding up
CAPACITY_DEG = 270.0                         # LoadKeeper.TRACK_CAPACITY_DEG, plus OVERFILL below: candidate first runs longer than this are not tried
OVERFILL_DEG = 16.0
# the SEEN limits (PROVISIONAL, 2026-12-08: from 4-pollen tuner salvos and four mixed salvos, no written-down truth). WEAK = half.
SEEN = {
    "push_drop": 48.0,     # deg/s (100 ticks/s): pusher speed lost in the window. Tuner salvos of 2026-12-08 at the 140 deg exit: 4 pollens 37 of 41 seen, 3 pollens (one left at CS1) 1 of 13
    "push_effort": 0.08,   # power above the feed-forward, position moves only
    "fly_dip_P": 60.0,     # ticks/s: the flywheel's dip for a pollen (hold noise about +-20, steps of 20: a 3-pollen salvo showed 40 at the 140 deg exit where no pollen left)
    "fly_dip_N": 60.0,     # ... for a nectar
    "amps": 0.5,           # A: either motor's current rise (not yet seen in a log: no salvo had every-loop current before 2026-12-08)
}
WEAK_FRACTION = 0.5       # a signal at half its SEEN limit marks the element WEAK (not the flywheel's speed, see Salvo.mark)
START = re.compile(r"(MIXED )?SALVO started")
DONE = re.compile(r"(SALVO done|MIXED SALVO DONE|AT HOLD)")
LOAD_IN = [re.compile(r"LAUNCH SUMMARY #\d+ \[[^\]]*\]: (\S+) of (\S+)"), re.compile(r"MIXED SALVO started: load (\S+)"), re.compile(r"LAUNCH ALL: load ([^,\s]+)")]


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def kind(letter):
    return "P" if letter == "P" else "N" if letter in ("N", "R", "B") else "?"


def predicted_exits(load):
    """The arm angle of each element's exit, first out first."""
    out, behind = [], 0.0
    for c in reversed(load):
        out.append(EXIT_END_DEG[c] - behind)
        behind += SPACING_DEG[c]
    return out[::-1]


def width_of(load):
    return sum(SPACING_DEG[c] for c in load)


class Salvo:
    def __init__(self, head, rows, events, t0, t1, n):
        self.n, self.t0, self.t1 = n, t0, t1
        self.rows = [r for r in rows if t0 - 0.06 <= r["t"] <= t1 + 0.25]
        ev = [(t, e) for t, e in events if t0 - 3.0 <= t <= t1 + 1.0]
        self.what, self.load = "SALVO", ""
        for t, e in ev:
            m = LOAD_IN[0].match(e)
            if m and t >= t1 - 0.05:
                self.what, self.load = m.group(1), m.group(2)
                break
        if not self.load:
            for t, e in ev:
                for rx in LOAD_IN[1:]:
                    m = rx.match(e)
                    if m and t <= t0 + 0.05:
                        self.load, self.what = m.group(1), "MIXED" if "MIXED" in e else "SALVO"
        self.load = "".join(kind(c) for c in self.load if c not in ".")
        self.mixed = any(e.startswith("MIXED SALVO started") for t, e in ev if abs(t - t0) < 0.05)
        self.robot_dips = next((e.split("): ", 1)[-1] for t, e in ev if e.startswith("MIXED SALVO elements") and t0 <= t <= t1 + 0.5), "")
        # the arm, unwrapped from the start (TeleOp/auto: pusher_deg 0..360; Mixed Salvo Test: turned_deg past the HOLD)
        col = "pusher_deg" if self.rows and "pusher_deg" in self.rows[0] else "turned_deg"
        prev, base, arms = None, 0.0, []
        for r in self.rows:
            a = f(r.get(col))
            if a is None:
                arms.append(None)
                continue
            if prev is not None:
                if a - prev < -180.0:
                    base += 360.0
                elif a - prev > 180.0:
                    base -= 360.0
            prev = a
            arms.append(a + base)
        first = next((a for a in arms if a is not None), None)
        if first is not None and first > 300.0:   # the HOLD read as 352..359
            arms = [None if a is None else a - 360.0 for a in arms]
        self.arms = arms
        self.a0 = next((a for a in arms if a is not None), None)
        # speeds: the arm from the hub's own speed (pusher_vel, ticks/s); from angle and time only where the log has no pusher_vel (the hub's speed told 4 pollens from 3 better:
        # 37 of 41 against 1 of 13 at the 140 deg exit, the angle's 37 against 3); the flywheel from its count over two rows where logged
        hub = [f(r.get("pusher_vel")) for r in self.rows]
        self.arm_from = "pusher_vel" if sum(x is not None for x in hub) > len(hub) // 2 else "the angle"
        self.arm_dps = [None] * len(self.rows)
        for i in range(len(self.rows)):
            if self.arm_from == "pusher_vel":
                self.arm_dps[i] = None if hub[i] is None else hub[i] / TICKS_PER_DEG
            elif i > 0:
                a, b = arms[i - 1], arms[i]
                dt = self.rows[i]["t"] - self.rows[i - 1]["t"]
                if a is not None and b is not None and dt > 0.005:
                    self.arm_dps[i] = (b - a) / dt
        ticks = [f(r.get("fly_ticks")) for r in self.rows]
        self.fly_from = "fly_ticks" if sum(x is not None for x in ticks) > len(ticks) // 2 else "fly_vel"
        self.fly = []
        for i, r in enumerate(self.rows):
            if self.fly_from == "fly_ticks" and i >= 2 and None not in (ticks[i], ticks[i - 2]) and self.rows[i]["t"] - self.rows[i - 2]["t"] > 0.01:
                self.fly.append((ticks[i] - ticks[i - 2]) / (self.rows[i]["t"] - self.rows[i - 2]["t"]))
            else:
                self.fly.append(f(r.get("fly_vel")))
        self.has_plan = any(f(r.get("pusher_ff")) is not None for r in self.rows)
        self.fresh_amps = {}
        for c in ("pusher_amps", "fly_amps"):
            v = [r.get(c) for r in self.rows if r.get(c) not in (None, "")]
            changes = sum(1 for a, b in zip(v, v[1:]) if a != b)
            self.fresh_amps[c] = len(v) > 4 and changes >= 0.5 * (len(v) - 1)
        self.cs4 = "?"

    def idx_between(self, lo, hi):
        return [i for i, a in enumerate(self.arms) if a is not None and lo <= a <= hi]

    def signals(self, exit_deg, k):
        """Every signal at one predicted exit: dict, None where it cannot be judged."""
        s = {}
        if self.a0 is None or exit_deg - EXIT_BEFORE_DEG < self.a0 + REACH_MARGIN_DEG:
            return None
        win = self.idx_between(exit_deg - EXIT_BEFORE_DEG, exit_deg + EXIT_AFTER_DEG)
        ring = self.idx_between(exit_deg - EXIT_BEFORE_DEG - EXIT_RING_DEG, exit_deg - EXIT_BEFORE_DEG)
        if not win:
            return None
        before = [self.arm_dps[i] for i in ring if self.arm_dps[i] is not None]
        inside = [self.arm_dps[i] for i in win if self.arm_dps[i] is not None]
        plan = [f(self.rows[i].get("pusher_ff")) for i in win]
        if before and inside and max(before) >= EXIT_MIN_ARM_DPS:
            s["push_drop"] = max(before) - min(inside)
        if any(p is not None for p in plan):
            eff = [f(self.rows[i].get("pusher_power")) - p for i, p in zip(win, plan) if p is not None and f(self.rows[i].get("pusher_power")) is not None]
            ring_eff = [f(self.rows[i].get("pusher_power")) - f(self.rows[i].get("pusher_ff")) for i in ring
                        if f(self.rows[i].get("pusher_ff")) is not None and f(self.rows[i].get("pusher_power")) is not None]
            if eff:
                s["push_effort"] = max(eff) - (statistics.median(ring_eff) if ring_eff else 0.0)
        at = self.idx_between(exit_deg - EXIT_BEFORE_DEG, exit_deg - EXIT_BEFORE_DEG + 8.0) or win[:1]
        after = self.idx_between(exit_deg - EXIT_BEFORE_DEG, exit_deg + EXIT_FLY_AFTER_DEG)
        met = [self.fly[i] for i in at if self.fly[i] is not None]
        low = [self.fly[i] for i in after if self.fly[i] is not None]
        if met and low:
            s["fly_dip"] = met[0] - min(low)
        for c in ("pusher_amps", "fly_amps"):
            if self.fresh_amps.get(c):
                a_at = [f(self.rows[i].get(c)) for i in at if f(self.rows[i].get(c)) is not None]
                a_in = [f(self.rows[i].get(c)) for i in after if f(self.rows[i].get(c)) is not None]
                if a_at and a_in:
                    s[c] = max(a_in) - a_at[0]
        return s

    @staticmethod
    def mark(s, k):
        if s is None:
            return "-"
        lim = {"push_drop": SEEN["push_drop"], "push_effort": SEEN["push_effort"], "fly_dip": SEEN["fly_dip_" + k], "pusher_amps": SEEN["amps"], "fly_amps": SEEN["amps"]}
        ratios = {x: s[x] / lim[x] for x in s if s[x] is not None}
        if not ratios:
            return "-"
        if max(ratios.values()) >= 1.0:
            return "+"
        # WEAK from the pusher and the currents only: the flywheel's speed comes in steps of 20 and showed 40 where no pollen left (2026-12-08), so half its limit says nothing
        return "?" if any(r >= WEAK_FRACTION for x, r in ratios.items() if x != "fly_dip") else "x"


def salvos_of(path):
    head, rows, events = read_log(path)
    starts = []
    for t, e in events:
        if START.match(e) and not (starts and t - starts[-1] < 0.2):   # a mixed salvo logs "MIXED SALVO started" and the coordinator's own start together
            starts.append(t)
    dones = [t for t, e in events if DONE.match(e)]
    reads = [r for r in track_reads(events) if r["sensor"] == 3]
    out = []
    for n, t0 in enumerate(starts, 1):
        t1 = min([d for d in dones if d > t0] + [t0 + 6.0])
        s = Salvo(head, rows, events, t0, t1, n)
        # CS4's kind before the arm moved: the last half second of its raw reads, sorted as load_fit does; else the slot letter
        mine = [r for r in reads if t0 - 0.5 <= r["t"] <= t0]
        votes, present = collections.Counter(), False
        for r in mine:
            letter, present = cs4_raw_letter(r, present)
            if kind(letter) != "?":
                votes[kind(letter)] += 1
        if votes:
            s.cs4 = votes.most_common(1)[0][0]
        else:
            before = [r for r in rows if t0 - 0.5 <= r["t"] <= t0 and len(r.get("slots", "")) >= 4]
            if before:
                s.cs4 = kind(before[-1]["slots"][3])
        out.append(s)
    return head, out


def first_run(s):
    """The first run's count from the earliest exit seen: (count, 'exact' / 'at least' / '', the load tried)."""
    if s.cs4 == "?" or not s.load:
        return None, "", ""
    rest = s.load.lstrip(s.load[0]) if s.load and s.load[0] == s.cs4 else s.load
    best = None
    for m in range(1, 5):
        load = s.cs4 * m + rest
        if width_of(load) > CAPACITY_DEG + OVERFILL_DEG + SPACING_DEG["P"]:   # the lattice width runs one element past the track's capacity (the last exit is the arm's own end)
            break
        sig = s.signals(predicted_exits(load)[0], s.cs4)
        if sig is None:   # the arm started at or past this row's first exit: a longer first run cannot be told from this one
            return (best, "at least", s.cs4 * best + rest) if best else (None, "", "")
        if Salvo.mark(sig, s.cs4) in (("+", "?") if s.cs4 == "P" else ("+",)):   # pollen: WEAK counts (a shorter row leaves 0 to 19 deg/s at a longer one's first exit, one 57); nectar: no truth yet, SEEN only (an NN left 38 at 125)
            best = m
    return best, "exact" if best else "", (s.cs4 * best + rest) if best else ""


def load_truth(path):
    out = {}
    if not path:
        return out
    with open(path, newline="") as fh:
        for row in csv.reader(fh):
            if len(row) >= 3 and not row[0].startswith("#"):
                out[(row[0].strip(), int(row[1]))] = row[2].strip().upper()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--detail", action="store_true", help="print each element's numbers")
    ap.add_argument("--truth", help="CSV of written-down loads: run,salvo,load (run = the log's name without .log)")
    args = ap.parse_args()
    truth = load_truth(args.truth)
    tally = collections.Counter()
    for path in args.logs:
        head, found = salvos_of(path)
        run = os.path.splitext(os.path.basename(path))[0]
        print("=" * 8, path, "|", head[:70])
        if not found:
            print("  no salvo in this log")
            continue
        for s in found:
            if not s.load or s.a0 is None:
                print("  #%-2d %7.1f  %s: no load or no arm angle in the log" % (s.n, s.t0, s.what))
                continue
            if "?" in s.load:
                print("  #%-2d %7.1f  %-9s %-5s: an undecided element in the robot's load, not judged" % (s.n, s.t0, s.what, s.load))
                continue
            exits = predicted_exits(s.load)
            marks, sigs = [], []
            for c, e in zip(s.load, exits):
                sig = s.signals(e, c)
                sigs.append(sig)
                marks.append(c + Salvo.mark(sig, c))
            cnt, how, tried = first_run(s)
            middle_missing = [i for i, m in enumerate(marks[:-1]) if m.endswith("x") and i > 0]
            tally["salvos"] += 1
            tally["mixed" if s.mixed else "one"] += 1
            line = "  #%-2d %7.1f  %-9s %-5s from %5.0f deg | CS4 at the start %s | first run %s | exits %s" % (
                s.n, s.t0, s.what, s.load, s.a0, s.cs4,
                "-" if cnt is None else ("%s%d" % ("at least " if how == "at least" else "", cnt)),
                " ".join(marks))
            want = truth.get((run, s.n))
            if want:
                tally["truth"] += 1
                first_true = len(want) - len(want.lstrip(want[0]))
                ok = cnt == first_true if how == "exact" else (cnt is not None and first_true >= cnt) if how == "at least" else None
                tally["truth first-run right"] += bool(ok)
                line += " | truth %s: first run %s" % (want, "RIGHT" if ok else "not judged" if ok is None else "WRONG (%d)" % first_true)
            elif cnt is not None and how == "exact" and s.load and s.load[0] == s.cs4:
                robot_first = len(s.load) - len(s.load.lstrip(s.load[0]))
                if cnt != robot_first:
                    tally["first run differs from the robot"] += 1
                    line += " | the robot had %d in the first run" % robot_first
            if middle_missing:
                tally["middle element not seen"] += 1
                line += " | MIDDLE NOT SEEN: element %s" % ", ".join(str(i + 1) for i in middle_missing)
            print(line)
            if args.detail:
                print("        flywheel speed from %s; pusher speed from %s%s; current every loop: pusher %s, flywheel %s" % (
                    s.fly_from, s.arm_from, ", effort over the plan's feed-forward" if s.has_plan else "", s.fresh_amps["pusher_amps"], s.fresh_amps["fly_amps"]))
                for i, (c, e, sig) in enumerate(zip(s.load, exits, sigs), 1):
                    print("        %d %s exit %5.0f deg: %s" % (i, c, e, "not judged" if sig is None else "  ".join("%s %.2f" % (k, v) if "effort" in k or "amps" in k else "%s %.0f" % (k, v) for k, v in sig.items())))
                if s.robot_dips:
                    print("        the robot's own per-element flywheel dips: " + s.robot_dips)
    print()
    print("%d salvo(s): %d one sweep, %d mixed; %d with a middle element not seen; %d where the first run's count differs from the robot's" % (
        tally["salvos"], tally["one"], tally["mixed"], tally["middle element not seen"], tally["first run differs from the robot"]))
    if tally["truth"]:
        print("%d salvo(s) with a written-down load: the first run's count right in %d" % (tally["truth"], tally["truth first-run right"]))
    print("Marks: + seen, ? weak, x not seen, - not judged. A missing LAST pollen is normal. The limits are provisional (specs/tools.md 4.2).")


if __name__ == "__main__":
    main()
