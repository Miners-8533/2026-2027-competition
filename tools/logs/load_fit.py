"""PC replay of the LOAD FIT: which loads can explain what the four track sensors read, given where the sensors are and where the pusher arm is.

    python tools/logs/load_fit.py calibrate                       # where the sensors are, from the typed-label Mixed Salvo Test logs
    python tools/logs/load_fit.py score                           # the labelled loads: the fit's answer beside the letters' answer
    python tools/logs/load_fit.py replay robot-logs\\<day>\\<run>.log  # every standing reading of one run: fit, robot, what was launched
    python tools/logs/load_fit.py explain ..OB 0                  # one reading (CS1 first) at one arm angle: every load's cost
    python tools/logs/load_fit.py positions robot-logs\\<day>\\<run>.log  # a Track Sensor Position Study run: the measured sensor angles and the GAP
    python tools/logs/load_fit.py reads robot-logs\\<day>\\<run>.log      # the TR lines (one per track sensor read, from 2026-12-07): how often each sensor was read; --csv writes them as a table
    python tools/logs/load_fit.py sweep robot-logs\\<day>\\<run>.log      # the CS4 sweep check: each launch, what slid past CS4 (sorted by group from the raw values) beside the load the robot had, and whether CS4 explains a jam

Nothing here runs on the robot. It is the design check for specs/load.md "fit the load to the sensor positions" (proposal C of 2026-12-07).

THE MODEL (arm degrees, measured as the arm angle at which the arm's centre is at that place; CS4 is at 326.7, PusherCheck.ARM_CENTER_DEG):
  * the elements stand in a row in front of the arm's back. With the arm `a` degrees past the HOLD the front of the row is at most at 360 + a - GAP.
  * a pollen takes 57.5 deg of the row and a nectar 85.1 (MixedSalvo.W_POLLEN_DEG, W_NECTAR_DEG); the first out is at the front.
  * THREE OR FOUR elements are PACKED against the arm's back by the feed wheel (the user, 2026-12-07: only the third and fourth touch the wheel);
    ONE OR TWO are LOOSE: each can be anywhere between the arm's back and the entrance, so one can sit unseen between two sensors.
  * a sensor well inside an element reads its kind; within EDGE_DEG of a joint or an end it may read either neighbour, O or (at an end) nothing.
A load's COST is what its best placement leaves unexplained (a kind read as the other kind 3, a phantom 3, a missed element 2.5, an O 1). The ANSWER is every
load within MARGIN of the lowest cost; the first one listed is the smallest. One load = the fit is sure; several = it says which it cannot tell apart.

Only readings with the arm stopped between -8 and 45 deg past the HOLD are fitted (the HOLD and the 30 deg nectar wait): further on the arm's front has the row.
Where the log has raw values (TRACK lines of the Mixed Salvo Test, TRACK RAW lines from 2026-12-07) the letters are first put through the two rules of
2026-12-07 that need them (an O with the empty track's colour is empty; a near-pollen O at CS1 to CS3 is a pollen), so old logs are judged as the robot would now.
"""
import argparse
import collections
import glob
import itertools
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "robot-logs")

# ---- the model's numbers. CS4 and the widths are the robot's own. The other sensor angles and the GAP are PROVISIONAL (2026-12-07): the labelled logs fix only
# CS1 + GAP (158 to 166); CS2 + GAP can be 184 to 254, CS3 + GAP 242 to 311 and the GAP itself 1 to 34 (`calibrate`). Sets inside those ranges score from 27 to 56 %
# "right and sure" on the same labelled loads (`score`), so the answers below wait on measured angles (specs/tools.md section 4.1). ----
W = {"P": 57.5, "N": 85.1}
CAPACITY_DEG = 270.0          # LoadKeeper.TRACK_CAPACITY_DEG: full = one more pollen would pass this
POS = [142.0, 203.5, 265.0, 326.7]   # CS1..CS4, arm degrees. CS4 = PusherCheck.ARM_CENTER_DEG. CS1..CS3 are PROVISIONAL: CS1 from `calibrate`, CS2 and CS3 spaced evenly between (NOT measured)
GAP_DEG = 20.0                # the front of a packed row is this far behind the arm's centre (one turn on)
EDGE_DEG = 7.0                # a sensor this far or less inside an element's end (a joint, or the end of the row) is not asked for one answer
OUT_DEG = 1.5                 # ... and this far outside it
SLACK_COST_PER_DEG = 0.01     # a row standing back from the arm costs this per degree (front slack plus gaps): of two equal answers the packed one comes first
PACK_TOL_DEG = 9.0            # a packed row may sit this far back in all (front slack plus gaps)
OVERFILL_DEG = 16.0           # a row may be this much longer than the capacity (a fourth element rammed in: PNNP at the HOLD)
PACKED_FROM = 3               # rows of this many elements or more are packed
ARM_MIN_DEG, ARM_MAX_DEG = -8.0, 45.0
C_KIND, C_PHANTOM, C_MISS, C_O, C_JOINT_EMPTY, C_COLOUR = 3.0, 3.0, 2.5, 1.0, 0.5, 3.0
C_UNSEEN, C_UNSEEN_LOOSE = 0.8, 1.0   # an element that no sensor reads as its kind: in a packed row (the last one, just past CS1) it stays a possible answer, never the first; in a loose row it is not offered
MARGIN = 0.9                  # loads within this of the lowest cost are all part of the answer
STEP = 3.0                    # placement search step, degrees

# the two letter rules of 2026-12-07 that need raw values (ElementCounter)
OTHER_MIN_SHIFT, CS1_OTHER_MIN_SHIFT, RELAXED_G_OVER_B, POLLEN_MAX_RED = 0.05, 0.08, 1.40, 0.35

SCAN = [(100, 220), (150, 290), (200, 340), (300, 380)]   # `calibrate` looks for each sensor's angle + GAP in this range

ALL_LOADS = [""] + ["".join(p) for n in (1, 2, 3, 4) for p in itertools.product("PN", repeat=n)]


def width(load):
    return sum(W[c] for c in load)


def fits_no_more(load):
    return len(load) > 0 and width(load) + W["P"] > CAPACITY_DEG


def norm_arm(deg):
    """An arm angle as -180..180 past the nearest HOLD."""
    return (deg + 180.0) % 360.0 - 180.0


def kind_of(letter):
    """A slot letter as the model sees it: P, N (R or B), O, '.' or '?' (the arm, or anything else: no evidence)."""
    if letter == "P":
        return "P"
    if letter in "RB":
        return "N"
    if letter in "O.":
        return letter
    return "?"


# ---------------------------------------------------------------- the forward model

def zones(load, fronts, pos, edge):
    """For each sensor: ('in', i), ('joint', i, j), ('end', i) or ('empty',) for a row whose element i has its front at fronts[i]."""
    out = []
    for s in pos:
        z = ("empty",)
        for i, c in enumerate(load):
            hi, lo = fronts[i], fronts[i] - W[c]
            if lo - OUT_DEG <= s <= hi + OUT_DEG:   # an element is seen over its own width only: a pollen (57.5) cannot light two sensors 61 apart
                near_hi, near_lo = hi - s <= edge, s - lo <= edge
                if not near_hi and not near_lo:
                    z = ("in", i)
                    break
                # near an end of element i: is another element just across it?
                other = None
                if near_hi and i > 0 and fronts[i - 1] - W[load[i - 1]] - hi <= edge:
                    other = i - 1
                if near_lo and i < len(load) - 1 and lo - fronts[i + 1] <= edge:
                    other = i + 1
                z = ("joint", i, other) if other is not None else ("end", i)
                break
        out.append(z)
    return out


def cost_of(load, fronts, letters, pos, edge, whole=True):
    """What this placement leaves unexplained. whole=False: the sensors' readings only (for `calibrate`, which looks at one sensor at a time)."""
    total = 0.0
    seen_colour = {}
    confirmed = set()
    for k, z in enumerate(zones(load, fronts, pos, edge)):
        obs = kind_of(letters[k])
        if obs == "?":
            continue
        if z[0] == "empty":
            total += 0.0 if obs == "." else C_O if obs == "O" else C_PHANTOM
        elif z[0] == "in":
            want = load[z[1]]
            total += 0.0 if obs == want else C_O if obs == "O" else C_MISS if obs == "." else C_KIND
            if obs == want:
                confirmed.add(z[1])
            if obs == "N" and want == "N":
                seen_colour.setdefault(z[1], set()).add(letters[k])
        elif z[0] == "joint":
            kinds = {load[z[1]], load[z[2]]}
            total += 0.0 if obs in kinds or obs == "O" else C_JOINT_EMPTY if obs == "." else C_KIND
            if obs == load[z[1]]:
                confirmed.add(z[1])
            elif obs == load[z[2]]:
                confirmed.add(z[2])
        else:   # an end of the row, or an end beside a gap
            total += 0.0 if obs in (load[z[1]], "O", ".") else C_KIND
            if obs == load[z[1]]:
                confirmed.add(z[1])
    total += C_COLOUR * sum(1 for c in seen_colour.values() if len(c) > 1)   # one nectar cannot be red at one sensor and blue at the next
    if whole:
        total += (C_UNSEEN if len(load) >= PACKED_FROM else C_UNSEEN_LOOSE) * (len(load) - len(confirmed))
    return total


def placements(load, arm, gap, packed_from):
    """Every way the row can stand (the front of each element), on a STEP grid."""
    front_max = 360.0 + arm - gap
    back_min = 360.0 - gap - CAPACITY_DEG - OVERFILL_DEG          # the entrance does not move with the arm
    room = front_max - back_min - width(load)
    if room < -1e-6:
        return
    n = len(load)
    if n == 0:
        yield [], 0.0
        return
    slack_max = min(room, PACK_TOL_DEG) if n >= packed_from else room
    steps = int(slack_max // STEP)
    for combo in itertools.product(range(steps + 1), repeat=n):   # combo[0] = front slack, combo[i] = the gap before element i
        if sum(combo) > steps:
            continue
        fronts, f = [], front_max
        for i, c in enumerate(load):
            f -= combo[i] * STEP
            fronts.append(f)
            f -= W[c]
        yield fronts, sum(combo) * STEP


_cache = {}


def fit(letters, arm, pos=None, gap=None, edge=None, packed_from=None):
    """Every load's lowest cost for this reading (CS1 first) with the arm at `arm` degrees past the HOLD. Returns [(cost, load)], lowest first, smallest first."""
    pos = POS if pos is None else pos
    gap = GAP_DEG if gap is None else gap
    edge = EDGE_DEG if edge is None else edge
    packed_from = PACKED_FROM if packed_from is None else packed_from
    key = (letters, round(arm / 2.0), tuple(pos), gap, edge, packed_from)
    if key in _cache:
        return _cache[key]
    res = []
    for load in ALL_LOADS:
        best = None
        for fronts, slack in placements(load, arm, gap, packed_from):
            c = cost_of(load, fronts, letters, pos, edge) + SLACK_COST_PER_DEG * slack
            if best is None or c < best:
                best = c
                if c == 0.0:
                    break
        if best is not None:
            res.append((best, load))
    res.sort(key=lambda r: (round(r[0], 3), len(r[1]), width(r[1])))
    _cache[key] = res
    return res


class Answer:
    """The fit's answer to one reading: the loads it cannot tell apart, the smallest first."""

    def __init__(self, letters, arm, **kw):
        self.letters, self.arm = letters, arm
        self.fitted = ARM_MIN_DEG <= arm <= ARM_MAX_DEG and len(letters) == 4
        self.ranked = fit(letters, arm, **kw) if self.fitted else []
        self.cost = self.ranked[0][0] if self.ranked else None
        self.loads = [l for c, l in self.ranked if c <= self.cost + MARGIN] if self.ranked else []

    @property
    def best(self):
        return self.loads[0] if self.loads else None

    @property
    def sure(self):
        return len(self.loads) == 1

    def full(self):
        """'yes', 'no' or 'maybe': does every / no / some load of the answer fill the track."""
        f = [fits_no_more(l) for l in self.loads]
        return "-" if not f else "yes" if all(f) else "no" if not any(f) else "maybe"

    def text(self):
        if not self.fitted:
            return "(arm at %.0f: not fitted)" % self.arm
        names = [l or "empty" for l in self.loads]
        s = names[0] if self.sure else names[0] + " or " + " ".join(names[1:6]) + (" ..." if len(names) > 6 else "")
        return "%s (cost %.1f)" % (s, self.cost)


# ---------------------------------------------------------------- the robot's own answers, for comparison

def letters_load(letters):
    """What the letters alone say, first out first (CS4 first): P, N, and ? for an O; the arm and empties are left out. This is the robot's reading before any rule."""
    out = ""
    for ch in reversed(letters):
        out += "P" if ch == "P" else "N" if ch in "RB" else "?" if ch == "O" else ""
    return out


def rules_load(letters):
    """The letters with the two position rules of 2026-12-07 (ElementCounter): an O beside a nectar is its edge unless all four hold something; an O alone at CS3 is not an element."""
    holds = [ch not in ".A" for ch in letters]
    out = ""
    for i in (3, 2, 1, 0):
        ch = letters[i]
        if ch == "O":
            if i == 2 and sum(holds) == 1:
                continue
            beside = (i > 0 and letters[i - 1] in "RB") or (i < 3 and letters[i + 1] in "RB")
            if beside and sum(holds) < 4:
                continue
            out += "?"
        else:
            out += "P" if ch == "P" else "N" if ch in "RB" else ""
    return out


def reclass(letters, raw):
    """The letters as the robot would give them from 2026-12-07 on, where the raw values are known: raw = [(shift, r, g, b)] per sensor, or None."""
    if not raw:
        return letters
    out = list(letters)
    for i, ch in enumerate(letters):
        if ch != "O" or raw[i] is None:
            continue
        shift, r, g, b = raw[i]
        if shift < (CS1_OTHER_MIN_SHIFT if i == 0 else OTHER_MIN_SHIFT):
            out[i] = "."
        elif i < 3 and g >= RELAXED_G_OVER_B * b and r <= POLLEN_MAX_RED:
            out[i] = "P"
    return "".join(out)


# ---------------------------------------------------------------- reading a log

RAW_SENSOR = re.compile(r"CS(\d) (\S) shift ([\d.]+) alpha [\d.]+ dist [\d.]+ shares ([\d.]+)/([\d.]+)/([\d.]+)")
TRACK_MST = re.compile(r"TRACK (\S+) -> (\S+) \(")
TRACK_RAW = re.compile(r"TRACK RAW (?:\S+ -> )?(\S+)(?: standing)? \(")


def read_log(path):
    """The first line, the sample rows (dicts, t as a number) and the events [(t, text)]."""
    head, cols, rows, events = "", None, [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for n, line in enumerate(fh):
            if n == 0:
                head = line.strip()
            p = line.rstrip("\n").split(",")
            if p[0] == "H":
                cols = p[1:]
            elif p[0] == "S" and cols:
                d = dict(zip(cols, p[1:]))
                try:
                    d["t"] = float(d["t"])
                except (KeyError, ValueError):
                    continue
                rows.append(d)
            elif p[0] == "E" and len(p) > 2:
                try:
                    events.append((float(p[1]), ",".join(p[2:])))
                except ValueError:
                    pass
    return head, rows, events


def raw_timeline(events):
    """[(t, letters, raw)] from the TRACK (Mixed Salvo Test) and TRACK RAW (2026-12-07 on) lines; raw = [(shift, r, g, b)] CS1 first."""
    out = []
    for t, e in events:
        m = TRACK_RAW.match(e) or (TRACK_MST.match(e) if not e.startswith("TRACK RAW") else None)
        if not m:
            continue
        letters = m.group(m.lastindex)
        raw = [None] * 4
        for s in RAW_SENSOR.finditer(e):
            raw[int(s.group(1)) - 1] = (float(s.group(3)), float(s.group(4)), float(s.group(5)), float(s.group(6)))
        if len(letters) == 4 and any(raw):
            out.append((t, letters, raw))
    return out


class Run:
    """One log as a list of standing readings: (t0, t1, letters as logged, letters by today's rules, arm, extra)."""

    def __init__(self, path):
        self.path = path
        self.head, self.rows, self.events = read_log(path)
        self.kind = ("test" if "Mixed Salvo Test" in self.head else "flytest" if ("Model Flywheel Test" in self.head or "Flywheel Characterization" in self.head)
                     else "teleop" if "pusher_deg" in (self.rows[0] if self.rows else {}) else "other")
        self.raws = raw_timeline(self.events)
        self.readings = self._readings()

    def _standing(self, r):
        if self.kind == "test":
            return r.get("state", "").endswith("/HOLD") and not r.get("state", "").startswith("MOVE"), norm_arm(float(r["turned_deg"]))
        vel = abs(float(r.get("pusher_vel") or 0.0))
        return r.get("pusher_state") == "HOLD" and vel <= 60.0 and r.get("launch") == "idle", norm_arm(float(r["pusher_deg"]))

    def _readings(self):
        out, ri, raw = [], 0, None
        for r in self.rows:
            letters = r.get("slots", "")
            if len(letters) != 4:
                continue
            try:
                still, arm = self._standing(r)
            except (KeyError, ValueError):
                continue
            while ri < len(self.raws) and self.raws[ri][0] <= r["t"] + 0.05:
                raw = self.raws[ri]
                ri += 1
            now = reclass(letters, raw[2]) if raw and raw[1] == letters else letters
            key = (letters, now, round(arm / 3.0), still)
            if out and out[-1]["key"] == key and r["t"] - out[-1]["t1"] < 1.0:
                out[-1]["t1"] = r["t"]
                out[-1]["last"] = r
            else:
                out.append(dict(key=key, t0=r["t"], t1=r["t"], letters=letters, now=now, arm=arm, still=still, first=r, last=r))
        return out


def test_logs(typed_only=True):
    out = []
    for f in sorted(glob.glob(os.path.join(ROOT, "2026-12-0[56]", "*_bringup.log"))):
        with open(f, encoding="utf-8", errors="replace") as fh:
            if "Mixed Salvo Test" not in fh.readline():
                continue
            text = fh.read()
        if "\nH," in text and ",slots," in text and (not typed_only or re.search(r"^E,[\d.]+,LABEL ", text, re.M)):
            out.append(f)
    return out


# Typed loads that were not what the track held (MixedSalvoTest.java, 2026-12-05 19:17: an extra element was rammed in past the stopped intake and never labelled).
BAD_LABELS = {("191727", "NN"), ("191727", "NNN")}


def labelled_loads(run):
    """The typed-label launches of a Mixed Salvo Test: (load, t of the last label, t of the launch request), for loads typed in full before the launch."""
    out, last_label, labels = [], None, ""
    for t, e in run.events:
        if e.startswith("LABEL "):
            labels, last_label = e[6:].strip(), t
        elif e.startswith("LOAD cleared") or e.startswith("AT HOLD"):
            labels, last_label = "", None
        elif e.startswith("LAUNCH ALL: load "):
            load = e[17:].split(",")[0].strip()
            tag = os.path.basename(run.path)[:6]
            if last_label is not None and load == labels and (tag, load) not in BAD_LABELS:
                out.append((load, last_label, t))
            last_label = None   # a refused launch asked again is the same load: counted once
    return out


def labelled_readings(typed_only=True):
    """Every standing reading between the last typed label and the launch request, with the load: [(file tag, load, reading, seconds)]."""
    out = []
    for f in test_logs(typed_only):
        run = Run(f)
        tag = os.path.basename(f)[:6]
        for load, t_label, t_launch in labelled_loads(run):
            for rd in run.readings:
                a, b = max(rd["t0"], t_label), min(rd["t1"], t_launch)
                if rd["still"] and b >= a and ARM_MIN_DEG <= rd["arm"] <= ARM_MAX_DEG:
                    out.append((tag, load, rd, b - a + 0.05))
    return out


# ---------------------------------------------------------------- calibrate

def cmd_calibrate(args):
    obs = [(tag, load, rd, sec) for tag, load, rd, sec in labelled_readings() if len(load) >= PACKED_FROM]
    loads = collections.Counter()
    for tag, load, rd, sec in obs:
        loads[(load, int(round(rd["arm"] / 10.0)) * 10)] += sec
    print("Packed labelled loads (three or four elements), standing, typed in full before the launch: %d readings, %.0f s" % (len(obs), sum(o[3] for o in obs)))
    print("  load at arm: seconds   " + "  ".join("%s@%d: %.0f" % (l, a, s) for (l, a), s in sorted(loads.items())))
    print()
    print("Each sensor alone: the share of the standing time the true load does NOT explain its reading, against the sensor's place.")
    print("(u = the sensor's angle + GAP: the model only sees that sum. CS4 is known to be at 326.7, so its best u gives the GAP.)")
    best_u = []
    for k in range(4):
        curve = []
        for u in range(SCAN[k][0], SCAN[k][1] + 1):   # 1 deg steps
            bad = tot = 0.0
            for tag, load, rd, sec in obs:
                fronts, f = [], 360.0 + rd["arm"]
                for c in load:
                    fronts.append(f)
                    f -= W[c]
                # one sensor at u, no gap: the same as the sensor at u - GAP with the gap
                c1 = cost_of(load, fronts, rd["now"][k], [u], args.edge, whole=False)
                tot += sec
                bad += sec * min(1.0, c1 / C_MISS)
            curve.append((bad / tot, u))
        lo = min(c for c, u in curve)
        flat = [u for c, u in curve if c <= lo + 0.02]
        # the flat stretch nearest the middle of the best ones
        runs, cur = [], [flat[0]]
        for u in flat[1:]:
            if u - cur[-1] <= 1.5:
                cur.append(u)
            else:
                runs.append(cur)
                cur = [u]
        runs.append(cur)
        runs.sort(key=lambda r: -len(r))
        best_u.append((runs[0][0], runs[0][-1]))
        print("  CS%d: least unexplained %.0f %% of the time; within 2 points of that for u = %s; this file has %.1f" % (
            k + 1, 100 * lo, ", ".join("%.0f to %.0f" % (r[0], r[-1]) for r in runs[:3]), POS[k] + GAP_DEG))
        if args.curves:
            print("        " + " ".join("%.0f:%.0f" % (u, 100 * c) for c, u in curve if u == int(u) and int(u) % 4 == 0))
    print()
    print("The GAP can be %.0f to %.0f (CS4's range less 326.7); each sensor's angle is its u less the GAP." % (best_u[3][0] - 326.7, best_u[3][1] - 326.7))
    print("A range of a few degrees fixes a sensor; a wide one means these loads cannot tell where it is (nearly all are full loads at the 30 deg wait).")
    print("In this file now: CS1 %.1f, CS2 %.1f, CS3 %.1f, CS4 326.7, GAP %.1f" % (POS[0], POS[1], POS[2], GAP_DEG))


# ---------------------------------------------------------------- score

def verdict(ans, truth):
    if not ans.fitted:
        return "n/a"
    if ans.best == truth and ans.sure:
        return "RIGHT"
    if truth in ans.loads:
        return "right, not sure" if ans.best == truth else "possible"
    return "WRONG"


def cmd_score(args):
    obs = labelled_readings()
    tally = collections.Counter()
    time_tally = collections.Counter()
    print("The typed-label launches of the Mixed Salvo Test (2026-12-05, hand fed, standing). The reading judged is the one standing when the launch was asked;")
    print("'time right' is the share of the whole standing time since the last label for which the answer was the load.")
    print()
    print("%-7s %-5s %-5s %4s | %-30s %-9s | %-7s %-7s | time right: fit / letters / rules" % ("log", "load", "read", "arm", "fit", "", "letters", "rules"))
    # group by launch: consecutive readings of one (tag, load) with rising time
    groups, cur = [], None
    for tag, load, rd, sec in obs:
        if cur is None or cur["tag"] != tag or cur["load"] != load or rd["t0"] < cur["items"][-1][0]["t0"]:
            cur = dict(tag=tag, load=load, items=[])
            groups.append(cur)
        cur["items"].append((rd, sec))
    for g in groups:
        load = g["load"]
        tot = sum(s for rd, s in g["items"])
        ok = collections.Counter()
        for rd, s in g["items"]:
            a = Answer(rd["now"], rd["arm"])
            ok["fit"] += s if a.best == load and a.sure else 0
            ok["set"] += s if load in a.loads else 0
            ok["letters"] += s if letters_load(rd["letters"]) == load else 0
            ok["rules"] += s if rules_load(rd["now"]) == load else 0
        rd = g["items"][-1][0]
        a = Answer(rd["now"], rd["arm"])
        v = verdict(a, load)
        lt, rl = letters_load(rd["letters"]), rules_load(rd["now"])
        tally["fit " + v] += 1
        tally["letters " + ("RIGHT" if lt == load else "WRONG")] += 1
        tally["rules " + ("RIGHT" if rl == load else "WRONG")] += 1
        for k in ok:
            time_tally[k] += ok[k]
        time_tally["all"] += tot
        print("%-7s %-5s %-5s %4.0f | %-30s %-9s | %-7s %-7s | %3.0f %% (%3.0f %% possible) / %3.0f %% / %3.0f %%" % (
            g["tag"], load, rd["now"], rd["arm"], a.text(), v, lt or "-", rl or "-", 100 * ok["fit"] / tot, 100 * ok["set"] / tot, 100 * ok["letters"] / tot, 100 * ok["rules"] / tot))
    n = len(groups)
    print()
    print("%d labelled launches. At the launch request:" % n)
    print("  the fit:     right and sure %d, right but not sure %d, possible (in the answer, not first) %d, wrong %d" % (
        tally["fit RIGHT"], tally["fit right, not sure"], tally["fit possible"], tally["fit WRONG"]))
    print("  the letters: right %d, wrong %d (the reading as logged, an O as an unknown element)" % (tally["letters RIGHT"], tally["letters WRONG"]))
    print("  the rules:   right %d, wrong %d (today's letter rules: empty-colour O, near-pollen O, nectar edge, lone CS3)" % (tally["rules RIGHT"], tally["rules WRONG"]))
    t = time_tally["all"]
    print("Over all %.0f s of standing time: the fit right and sure %.0f %%, the load in its answer %.0f %%, the letters %.0f %%, the rules %.0f %%" % (
        t, 100 * time_tally["fit"] / t, 100 * time_tally["set"] / t, 100 * time_tally["letters"] / t, 100 * time_tally["rules"] / t))


# ---------------------------------------------------------------- replay

def cmd_replay(args):
    for path in args.logs:
        run = Run(path)
        print("=" * 8, path, "|", run.head[:70])
        if run.kind == "other" or not run.readings:
            print("  no track sensor columns in this log")
            continue
        marks = []   # (t, text) lines of the launches
        for t, e in run.events:
            if e.startswith("LAUNCH SUMMARY") or e.startswith("MIXED SALVO started") or e.startswith("LAUNCH ALL: load"):
                marks.append((t, e[:110]))
        mi = 0
        shown = fitted = sure = 0
        differs = collections.Counter()
        for rd in run.readings:
            while mi < len(marks) and marks[mi][0] <= rd["t0"]:
                print("  %8.1f  -- %s" % marks[mi])
                mi += 1
            dur = rd["t1"] - rd["t0"]
            if not rd["still"] or dur < args.min_sec:
                continue
            a = Answer(rd["now"], rd["arm"])
            robot = rd["last"].get("trk_kinds", "") if run.kind == "teleop" else ""
            rules = rules_load(rd["now"])
            shown += 1
            if a.fitted:
                fitted += 1
                sure += a.sure
                if a.best != rules:
                    differs[(rd["now"], rules or "-", a.text())] += 1
            flag = "" if not a.fitted or a.best == rules else "   <-- differs from the rules"
            print("  %8.1f %5.1f s  %s%s arm %4.0f | fit %-34s full %-5s | rules %-5s%s%s" % (
                rd["t0"], dur, rd["letters"], (" (now %s)" % rd["now"]) if rd["now"] != rd["letters"] else "", rd["arm"], a.text(), a.full(), rules or "-",
                (" | tracker %-5s" % (robot or "-")) if run.kind == "teleop" else "", flag))
        for m in marks[mi:]:
            print("  %8.1f  -- %s" % m)
        print("  %d standing readings of %.1f s or more, %d fitted, %d with one answer; the fit's first answer differs from the rules in %d" % (
            shown, args.min_sec, fitted, sure, sum(differs.values())))
        for (letters, rules, text), n in differs.most_common(12):
            print("      %3d x  %s: rules %s, fit %s" % (n, letters, rules, text))


# ---------------------------------------------------------------- positions (the Track Sensor Position Study's log)

POSITION_STEP = re.compile(r"POSITION STEP pass (\d+) step (\d+): arm (-?[\d.]+) deg \(target (-?[\d.]+)\) \| pollen seen (\S{4}) \| (.*)")
ARM_LETTER = re.compile(r"CS4 (\S) ")
POSITION_START = re.compile(r"POSITION PASS (\d+) started: element (\w+),")
NECTAR_LIMITS = dict(red_min_red=0.28, red_max_blue=0.34, red_max_green=0.42, blue_min_blue=0.40, blue_over_green=0.04, blue_max_red=0.25)   # ElementCounter's own, on the raw shares
ELEMENT_WINDOW = {"POLLEN": 57.5, "RED_NECTAR": 85.1, "BLUE_NECTAR": 85.1}   # MixedSalvo.W_POLLEN_DEG, W_NECTAR_DEG


def raw_sees(element, shift, r, g, b):
    if shift < OTHER_MIN_SHIFT:
        return False
    if element == "RED_NECTAR":
        return r >= NECTAR_LIMITS["red_min_red"] and r >= b - 0.01 and g <= NECTAR_LIMITS["red_max_green"] and b < NECTAR_LIMITS["red_max_blue"]
    if element == "BLUE_NECTAR":
        return b >= NECTAR_LIMITS["blue_min_blue"] and b - g >= NECTAR_LIMITS["blue_over_green"] and r <= NECTAR_LIMITS["blue_max_red"]
    return g >= RELAXED_G_OVER_B * b and r <= POLLEN_MAX_RED


def longest_run(flags):
    best, start = None, None
    for j in range(len(flags) + 1):
        on = j < len(flags) and flags[j]
        if on and start is None:
            start = j
        if not on and start is not None:
            if best is None or j - start > best[1] - best[0] + 1:
                best = (start, j - 1)
            start = None
    return best


def bridge_dropouts(flags):
    """A single stop at which a sensor lost the element between two stops where it saw it is a flicker, not a departure (2026-12-07: CS3 in pass 2 of the first pollen run)."""
    out = list(flags)
    for j in range(1, len(flags) - 1):
        if not flags[j] and flags[j - 1] and flags[j + 1]:
            out[j] = True
    return out


def pass_marks(steps):
    """steps = [(arm, [saw pollen per sensor], arm seen)] in the order they were taken (the arm going FORWARD, pushing the pollen with its leading face). Per sensor: (arrive, depart) in arm degrees,
    the angle where it first sees the pollen and where it stops; None where not found (None arrive = seen from the first stop, None depart = still seen at the last)."""
    out = []
    for k in range(4):
        run = longest_run(bridge_dropouts([s[1][k] for s in steps]))
        arrive = depart = None
        if run and (run[1] - run[0] >= 1 or run[0] == 0):   # one stop is enough when the pollen was there from the start (CS1)
            if run[1] + 1 < len(steps):
                depart = (steps[run[1]][0] + steps[run[1] + 1][0]) / 2.0
            if run[0] > 0:
                arrive = (steps[run[0] - 1][0] + steps[run[0]][0]) / 2.0
        out.append((arrive, depart))
    return out


def pass_result(marks, cs4):
    """(face, [cs1, cs2, cs3], window) from one pass, or None. CSn = CS4 + (arrival n - arrival 4); a sensor that saw the pollen from the start uses its departure less the window
    (departure less arrival) that the other sensors show; FACE (the arm's pushing face ahead of its centre) is CS4's place less the window less CS4's arrival."""
    a4 = marks[3][0]
    if a4 is None:
        return None
    wins = [d - a for a, d in marks if a is not None and d is not None]
    window = sum(wins) / len(wins) if wins else None
    places = []
    for k in range(3):
        a, d = marks[k]
        if a is not None:
            places.append(cs4 + a - a4)
        elif d is not None and window is not None:
            places.append(cs4 + d - window - a4)
        else:
            places.append(None)
    return (cs4 - window - a4) if window is not None else None, places, window


def cmd_positions(args):
    cs4 = POS[3]
    results = []
    by_element = {}
    for path in args.logs:
        head, rows, events = read_log(path)
        passes = collections.OrderedDict()
        elements = {}
        for t, e in events:
            ms = POSITION_START.match(e)
            if ms:
                elements[int(ms.group(1))] = ms.group(2)
            m = POSITION_STEP.match(e)
            if not m:
                continue
            element = elements.get(int(m.group(1)), "POLLEN")   # logs from before the element setting are pollen
            saw = [ch == "P" for ch in m.group(5)]   # the robot's flag: the chosen element's own test
            if args.from_raw:   # judge the element from the raw values with this tool's own limits instead of the robot's flags
                saw = [False] * 4
                for s in RAW_SENSOR.finditer(m.group(6)):
                    shift, r, g, b = float(s.group(3)), float(s.group(4)), float(s.group(5)), float(s.group(6))
                    saw[int(s.group(1)) - 1] = raw_sees(element, shift, r, g, b)
            arm_seen = bool(ARM_LETTER.search(m.group(6)) and ARM_LETTER.search(m.group(6)).group(1) == "A")
            passes.setdefault(int(m.group(1)), []).append((float(m.group(3)), saw, arm_seen))
        print("=" * 8, path, "|", head[:70])
        if not passes:
            print("  no POSITION STEP lines: not a Track Sensor Position Study run")
            continue
        for n, steps in passes.items():
            if len(steps) > 1 and steps[-1][0] < steps[0][0]:
                print("  pass %d: the arm went BACKWARD (the first version of the study, 2026-12-07 evening): no result from it" % n)
                continue
            marks = pass_marks(steps)
            sizes = [abs(b[0] - a[0]) for a, b in zip(steps, steps[1:])]
            element = elements.get(n, "POLLEN")
            line = "  pass %d (%s): %d stops from %.1f to %.1f deg (median step %.1f)" % (n, element, len(steps), steps[0][0], steps[-1][0], sorted(sizes)[len(sizes) // 2] if sizes else 0.0)
            for k in (0, 1, 2, 3):
                ar, de = marks[k]
                line += " | CS%d %s to %s" % (k + 1, "start" if ar is None else "%.1f" % ar, "end" if de is None else "%.1f" % de)
                if ar is not None and de is not None:
                    line += " (%.0f wide)" % (de - ar)
            print(line)
            arm = longest_run([s[2] for s in steps])
            if arm:
                print("          CS4 saw the arm from %.1f to %.1f deg: centre %.1f (expected %.1f; the difference is the pusher zero's error, which moves the GAP and not the sensors)" % (
                    steps[arm[0]][0], steps[arm[1]][0], (steps[arm[0]][0] + steps[arm[1]][0]) / 2.0, cs4))
            res = pass_result(marks, cs4)
            if res is None:
                print("          CS4's arrival was not found: this pass gives no result")
            else:
                face, places, window = res
                if window is not None:
                    print("          window %.1f deg (expected about %.0f for %s)" % (window, ELEMENT_WINDOW.get(element, 57.5), element))
                note = "".join("  (CS%d from its departure)" % (k + 1) for k in range(3) if marks[k][0] is None and places[k] is not None)
                print("          FACE %s, CS1 %s, CS2 %s, CS3 %s%s" % ("NOT FOUND" if face is None else "%.1f" % face, *["%.1f" % x if x is not None else "NOT FOUND" for x in places], note))
                # cross-check: the window of CS3 alone (CS3's arrival and departure come well after the arm's contact), and CS1 and CS2 from their DEPARTURES with it. If CS2's arrival is
                # early because the pollen was already moving when the pass began, this differs from the line above.
                a3, d3 = marks[2]
                a4 = marks[3][0]
                if a3 is not None and d3 is not None and a4 is not None:
                    w3 = d3 - a3
                    alt = [cs4 + marks[k][1] - w3 - a4 if marks[k][1] is not None else None for k in (0, 1)]
                    txt = ", ".join("CS%d %s" % (k + 1, "-" if alt[k] is None else "%.1f" % alt[k]) for k in (0, 1))
                    flag = ""
                    if alt[1] is not None and places[1] is not None and abs(alt[1] - places[1]) > 3.0:
                        flag = "  <- CS2 differs by %.1f deg from its arrival-based place: the pollen was probably moving before the arm reached CS2's arrival" % (alt[1] - places[1])
                    print("          from departures and CS3's window (%.1f): %s%s" % (w3, txt, flag))
                if all(x is not None for x in places) and face is not None:
                    results.append((face,) + tuple(places))
                    by_element.setdefault(element, []).append((face,) + tuple(places))
    if results:
        cols = list(zip(*results))
        med = [sorted(c)[len(c) // 2] for c in cols]
        spread = [max(c) - min(c) for c in cols]
        print()
        print("%d pass(es) with every sensor placed. Median: FACE %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f (CS4 %.1f)" % ((len(results),) + tuple(med) + (cs4,)))
        print("Largest difference between passes: FACE %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f deg%s" % (tuple(spread) + ("" if len(results) > 1 else "  (one pass: run two or three to see whether they agree)",)))
        if max(spread) > 6.0:
            print("The passes differ by more than 6 deg: the pollen did not stay on the arm's back in at least one of them.")
        if len(by_element) > 1:   # the cross-check: the sensors do not care which element passes them
            print("By element (median FACE, CS1, CS2, CS3):")
            meds = {}
            for el, rs in by_element.items():
                cols_e = list(zip(*rs))
                meds[el] = [sorted(c)[len(c) // 2] for c in cols_e]
                print("  %-11s %d pass(es): %s" % (el, len(rs), ", ".join("%.1f" % x for x in meds[el])))
            diffs = [max(m[k] for m in meds.values()) - min(m[k] for m in meds.values()) for k in range(1, 4)]
            print("  Sensor places differ between elements by CS1 %.1f, CS2 %.1f, CS3 %.1f deg%s" % (diffs[0], diffs[1], diffs[2], "  <- more than 6: the element changes where a sensor first sees it" if max(diffs) > 6.0 else ""))
        print("CAD (2026-12-07, track-sensor-angles memory): CS1 106, CS2 165, CS3 250, CS4 323 (the CAD CS4 is 3.7 deg from the 326.7 measured).")
        print("FACE is how far the arm's pushing face is ahead of its centre. It is NOT the load fit's --gap (the row's front behind the arm centre): decide how they relate from the result.")
        print("To try the sensors:  python tools/logs/load_fit.py --cs1 %.1f --cs2 %.1f --cs3 %.1f score" % (med[1], med[2], med[3]))
        print("To keep them: put them in POS at the top of this file (and in specs/tools.md section 4.1, robot_design/sensors.md).")


def cmd_explain(args):
    a = Answer(args.letters, args.arm)
    print("Reading %s (CS1 first) with the arm %.0f deg past the HOLD: %s; full: %s" % (args.letters, args.arm, a.text(), a.full()))
    for c, l in a.ranked[:args.top]:
        print("   %4.1f  %-5s %5.1f deg%s" % (c, l or "empty", width(l), "   (packed)" if len(l) >= PACKED_FROM else ""))


# ---------------------------------------------------------------- TR lines (one per track sensor read, from 2026-12-07) and the sweep read-out

TR_LINE = re.compile(r"TR (\d) (\S) (\d+) (\d+) (\d+) (\d+) (-|[\d.Ee+-]+) (-|[\d.Ee+-]+)(?: ([sfb]))?\s*$")
SWEEP_O_ELEMENT_DEG = 35.0    # an O seen over this much arm travel or more, with no kind beside it of its own, is listed as an element of unknown kind; shorter is a joint or an edge
SWEEP_TAIL_AT_DEG = 310.0     # the arm angle at which the row's tail (the arm's front) passes CS4: CS4 at 326.7 less half the 33 deg over which CS4 sees the arm. NOT measured on its own
SWEEP_LAG_DEG = 35.0          # readings from this far past it are no longer the load (the letter is held between reads)
SWEEP_WAIT_DEG = 30.0         # the furthest forward the arm stands with a load behind it (the nectar wait): the capacity is 270 deg plus this
MAX_HELD = 4                  # the most elements the robot may hold (rule G407)
SWEEP_ARM_FROM_DEG = 300.0    # the arm itself is expected at CS4 from here on in a sweep (its centre passes at 326.7); a reading of the arm before this is a joint or the empty track (their colour is close to the arm's)
SWEEP_LAG_SEC = {"sample rows": 0.15, "TR lines": 0.0}   # how late a change of kind shows, as time: the slot letter in the sample rows is held between reads of CS4 (160 to 240 ms apart, on a value up to 100 ms old); a TR line is the read itself
SWEEP_LOOKBACK_SEC = 20.0     # how far back from a launch the last standing reading at the HOLD or the wait is looked for


def track_reads(events):
    """Every TR line: dict(t, sensor 0..3, letter, r, g, b, alpha (shares and alpha 0..1), dist (cm or None), arm (deg, 0..360, or None), mark '', 's', 'f' or 'b' (CS4 by its burst read, from 2026-12-08))."""
    out = []
    for t, e in events:
        if not e.startswith("TR "):
            continue
        m = TR_LINE.match(e)
        if not m:
            continue
        out.append(dict(t=t, sensor=int(m.group(1)) - 1, letter=m.group(2), r=int(m.group(3)) / 1000.0, g=int(m.group(4)) / 1000.0, b=int(m.group(5)) / 1000.0,
                        alpha=int(m.group(6)) / 1000.0, dist=None if m.group(7) == "-" else float(m.group(7)), arm=None if m.group(8) == "-" else float(m.group(8)),
                        mark=m.group(9) or ""))
    return out


# ---- the CS4 sweep check sorts CS4's raw reads itself (2026-12-08, the user: decide each element from its GROUP of reads, not from single readings) ----
# The letter in a TR line is the robot's DEBOUNCED slot (ElementCounter.DEBOUNCE_MS 150: about 48 deg of a 320 deg/s sweep), so an element that passes quickly is logged as
# empty (four lone pollens of 2026-12-08 read "nothing"). The check therefore sorts each read from its raw values with the robot's own limits (ElementCounter; keep in step),
# without the debounce, and then decides by group: the reads between two empty (or arm) reads are one stretch of the row; inside it a change of kind is believed only
# if it holds for GROUP_MIN_READS reads with GROUP_MIN_WEIGHT of brightness, otherwise it is absorbed by its neighbour. A read's weight is its brightness above the
# empty track, so the faint reads at an element's edges (part element, part track or arm) count for little and the clear reads in its middle decide.
CS4_BASE_SHARES = (0.248, 0.415, 0.337)   # ElementCounter.BASE_SHARES[3], BASE_ALPHA[3], BASE_DIST[3]: CS4's empty track (re-measured 2026-11-21)
CS4_BASE_ALPHA = 0.128
CS4_BASE_DIST = 4.53
GROUP_MIN_READS = 2        # a nectar fills about 110 deg of CS4's view, a pollen about 80: 2 or more reads at the 12 to 30 deg between reads in a sweep. The phantom nectars of 2026-12-07/08 were ONE bright reddish read between pollen reads
GROUP_MIN_WEIGHT = 0.5     # summed brightness above the empty track; a faint edge read weighs 0.1 to 0.3, a clear one 0.6 to 0.9


def cs4_raw_letter(r, was_present):
    """One CS4 read sorted from its raw values with the robot's limits and no debounce: (letter '.', 'A', 'P', 'R', 'B' or 'O', present)."""
    sr, sg, sb, a = r["r"], r["g"], r["b"], r["alpha"]
    d = r["dist"] if r["dist"] is not None else CS4_BASE_DIST
    shift = ((sr - CS4_BASE_SHARES[0]) ** 2 + (sg - CS4_BASE_SHARES[1]) ** 2 + (sb - CS4_BASE_SHARES[2]) ** 2) ** 0.5
    ratio, rise, drop = a / CS4_BASE_ALPHA, a - CS4_BASE_ALPHA, CS4_BASE_DIST - d
    on = shift >= 0.05 or (ratio >= 2.0 and rise >= 0.02) or drop >= 1.5          # ElementCounter.presenceNext: COLOR_SHIFT_ON, ALPHA_RATIO_ON, ALPHA_MIN_RISE, DIST_DROP_ON_CM
    off = shift < 0.03 and ratio < 1.6 and drop < 0.8                              # ... COLOR_SHIFT_OFF, ALPHA_RATIO_OFF, DIST_DROP_OFF_CM
    present = (not off) if was_present else on
    if not present:
        return ".", False
    if 0.34 <= sb <= 0.42 and sr <= 0.28 and abs(sg - sb) <= 0.10:                 # ElementCounter.classify: the arm (CS4 only)
        return "A", True
    if sr >= 0.28 and sr >= sb - 0.01 and sg <= 0.42 and sb < 0.34:
        return "R", True
    if sb >= 0.40 and sb - sg >= 0.04 and sr <= 0.25:
        return "B", True
    if sg >= 1.5 * sb and sr <= 0.35:
        return "P", True
    return ("O" if shift >= 0.05 else "."), True                                   # OTHER_MIN_SHIFT: an OTHER with the empty track's colour is empty


def cs4_group_letters(reads):
    """
    The CS4 reads of a sweep, in order, sorted by group: (a letter per read, the absorbed reads as [(index, raw letter)], the stretches as [(first index, last index, kinds
    in order)]). A stretch with too little in it altogether (a lone faint read) is the empty track.
    """
    raw, was = [], False
    for r in reads:
        letter, was = cs4_raw_letter(r, was)
        raw.append(letter)
    weight = [max(0.0, r["alpha"] - CS4_BASE_ALPHA) for r in reads]
    out, absorbed, stretches_found = list(raw), [], []
    kind = lambda c: "P" if c == "P" else "N" if c in "RB" else None
    i = 0
    while i < len(raw):
        if raw[i] in ".A":
            i += 1
            continue
        j = i
        while j + 1 < len(raw) and raw[j + 1] not in ".A":
            j += 1
        subs = []   # [kind, [indices]]; an O read goes with the run before it (or the first one)
        pending_o = []
        for k in range(i, j + 1):
            c = kind(raw[k])
            if c is None:
                (subs[-1][1] if subs else pending_o).append(k)
                continue
            if subs and subs[-1][0] == c:
                subs[-1][1].append(k)
            else:
                subs.append([c, pending_o + [k]])
                pending_o = []
        strength = lambda s: (sum(1 for k in s[1] if kind(raw[k])), sum(weight[k] for k in s[1]))
        while len(subs) > 1:
            weak = [n for n, s in enumerate(subs) if strength(s)[0] < GROUP_MIN_READS or strength(s)[1] < GROUP_MIN_WEIGHT]
            if not weak:
                break
            # first a weak run with the same kind on both sides (one odd read inside a run of one kind), then the weakest
            sandwiched = [n for n in weak if 0 < n < len(subs) - 1 and subs[n - 1][0] == subs[n + 1][0]]
            n = min(sandwiched or weak, key=lambda n: strength(subs[n])[1])
            nb = [m for m in (n - 1, n + 1) if 0 <= m < len(subs)]
            into = max(nb, key=lambda m: strength(subs[m])[1])
            absorbed += [(k, raw[k]) for k in subs[n][1] if kind(raw[k]) and kind(raw[k]) != subs[into][0]]
            subs[into][1] = sorted(subs[into][1] + subs[n][1])
            del subs[n]
            merged = []   # two runs of one kind that now touch are one
            for s in subs:
                if merged and merged[-1][0] == s[0]:
                    merged[-1][1] = sorted(merged[-1][1] + s[1])
                else:
                    merged.append(s)
            subs = merged
        if not subs or sum(weight[k] for k in range(i, j + 1)) < GROUP_MIN_WEIGHT:
            if subs:   # a lone faint stretch: the empty track
                for k in range(i, j + 1):
                    out[k] = "."
            stretches_found.append((i, j, "" if subs else "O"))
            i = j + 1
            continue
        for c, idx in subs:
            if c == "N":
                red = sum(weight[k] for k in idx if raw[k] == "R")
                blue = sum(weight[k] for k in idx if raw[k] == "B")
                letter = "R" if red >= blue else "B"
            else:
                letter = "P"
            for k in idx:
                out[k] = letter
        stretches_found.append((i, j, "".join(c for c, idx in subs)))
        i = j + 1
    return out, absorbed, stretches_found


def quantile(values, q):
    v = sorted(values)
    return v[int(q * (len(v) - 1))] if v else float("nan")


def cmd_reads(args):
    for path in args.logs:
        head, rows, events = read_log(path)
        reads = track_reads(events)
        print("=" * 8, path, "|", head[:70])
        if not reads:
            print("  no TR lines in this log (it is from before 2026-12-07, or Mechanisms.TRACK_READ_LOG was off)")
            continue
        span = reads[-1]["t"] - reads[0]["t"]
        print("  %d TR lines over %.1f s: %.1f a second" % (len(reads), span, len(reads) / max(span, 1e-9)))
        for label, pick in (("outside a sweep", lambda r: r["mark"] == ""), ("in a sweep", lambda r: r["mark"] != "")):
            part = [r for r in reads if pick(r)]
            if not part:
                print("  %-16s no reads" % label)
                continue
            cells = []
            for k in range(4):
                mine = [r for r in part if r["sensor"] == k]
                gaps = [b["t"] - a["t"] for a, b in zip(mine, mine[1:]) if b["t"] - a["t"] < 1.0]   # a longer gap is the other kind of reading in between
                cells.append("CS%d %d reads, every %.0f ms (9 in 10 within %.0f)" % (k + 1, len(mine), 1000 * quantile(gaps, 0.5), 1000 * quantile(gaps, 0.9)) if gaps else "CS%d %d reads" % (k + 1, len(mine)))
            print("  %-16s %s" % (label, " | ".join(cells)))
        cs4 = [r for r in reads if r["sensor"] == 3 and r["mark"] != "" and r["arm"] is not None]
        steps = []
        for a, b in zip(cs4, cs4[1:]):
            if b["t"] - a["t"] < 0.5:
                d = (b["arm"] - a["arm"] + 180.0) % 360.0 - 180.0
                if abs(d) >= 3.0:   # the arm was moving
                    steps.append(abs(d))
        if steps:
            print("  CS4 in a sweep, the arm moving: %.0f deg of arm travel between reads (9 in 10 within %.0f, largest %.0f); a pollen is %.1f deg, a nectar %.1f" % (
                quantile(steps, 0.5), quantile(steps, 0.9), max(steps), W["P"], W["N"]))
        fast = sum(1 for r in reads if r["mark"] in ("f", "b"))
        burst = sum(1 for r in reads if r["mark"] == "b")
        sweep4 = sum(1 for r in reads if r["sensor"] == 3 and r["mark"] != "")
        if sweep4:
            print("  CS4 at its 25 ms colour rate in %d of its %d sweep reads (%d of them by the burst read, ElementCounter.CS4_BURST_READ)" % (fast, sweep4, burst))
        if args.csv:
            with open(args.csv, "w", encoding="utf-8", newline="") as fh:
                fh.write("t,sensor,letter,red,green,blue,alpha,dist_cm,arm_deg,mark\n")
                for r in reads:
                    fh.write("%.3f,CS%d,%s,%.3f,%.3f,%.3f,%.3f,%s,%s,%s\n" % (r["t"], r["sensor"] + 1, r["letter"], r["r"], r["g"], r["b"], r["alpha"],
                                                                      "" if r["dist"] is None else "%.2f" % r["dist"], "" if r["arm"] is None else "%.1f" % r["arm"], r["mark"]))
            print("  written: %s (%d rows)" % (args.csv, len(reads)))


def believed_kinds(text):
    """A load as the robot or the labels gave it, first out first: P, N, and ? for anything else (an undecided element)."""
    return "".join("P" if c == "P" else "N" if c in "NRB" else "?" for c in text.strip() if c not in " .-")


def kind_runs(load):
    return "".join(c for i, c in enumerate(load) if i == 0 or c != load[i - 1])


def same_load(a, b):
    """Two loads agree element by element; a ? agrees with anything."""
    return len(a) == len(b) and all(x == y or "?" in (x, y) for x, y in zip(a, b))


def same_order(a, b):
    """The kinds come in the same order (how many of each in a row is left out); a load with a ? is not judged."""
    return None if "?" in a + b else kind_runs(a) == kind_runs(b)


def find_launches(run):
    """The launches of a run: dict(t0, t1, what, believed, truth). t0 is the last standing reading at the HOLD or the wait before it; truth is True for a load typed in full before the launch."""
    out = []
    if run.kind == "flytest":
        # the flywheel test opmodes (2026-12-09): Model Flywheel Test "MFT SALVO #n start: ..., sensors XXXX, ..." to "MFT SALVO #n done"; Flywheel Characterization "CHAR SHOT #n sweep: ..., sensors XXXX" to
        # "CHAR SHOT #n done". The believed load is the track sensors' letters at the start (or the typed count of pollen); a jam or an abort ends it 6 s on, marked failed.
        starts = {}
        for t, e in run.events:
            m = re.match(r"(MFT SALVO|CHAR SHOT) #(\d+) (start|sweep):", e)
            if m:
                ms = re.search(r"sensors (\S+?)[,;]", e)
                starts[(m.group(1), m.group(2))] = (t, ms.group(1) if ms and ms.group(1) not in ("-", "none") else "?")
                continue
            m = re.match(r"(MFT SALVO|CHAR SHOT) #(\d+) done:", e) or re.match(r"(MFT|CHAR) JAM (?:shot )?#(\d+)", e)
            if m:
                key = ("MFT SALVO" if m.group(1).startswith("MFT") else "CHAR SHOT", m.group(2))
                if key in starts:
                    ts, believed = starts.pop(key)
                    jam = "JAM" in e[:12]
                    out.append(dict(t0=ts - 0.5, t1=t if not jam else ts + 6.0, ts=ts, what="#%s %s%s" % (key[1], key[0], " [JAM]" if jam else ""), believed=believed, truth=False))
        return out
    if run.kind == "test":
        typed = {t_launch: load for load, t_label, t_launch in labelled_loads(run)}
        req = started = None
        for t, e in run.events:
            if e.startswith("LAUNCH ALL: load "):
                if req and started:
                    out.append(dict(t0=req[0], t1=t, what="MIXED SALVO TEST", believed=req[1], truth=req[0] in typed))
                req, started = (t, e[17:].split(",")[0].strip()), None
            elif req and (e.startswith("MIXED SALVO started") or e.startswith("SALVO started")):
                started = t
            elif req and started and e.startswith("AT HOLD"):
                out.append(dict(t0=req[0], t1=t, what="MIXED SALVO TEST", believed=req[1], truth=req[0] in typed))
                req = started = None
        if req and started:
            out.append(dict(t0=req[0], t1=started + 6.0, what="MIXED SALVO TEST", believed=req[1], truth=req[0] in typed))
        return out
    for t, e in run.events:
        m = re.match(r"LAUNCH SUMMARY #(\d+) \[([^\]]*)\]: (\S+) of (\S+)", e)
        if not m:
            continue
        # the salvo's own rows, then back to the last standing reading at the HOLD or the wait
        i = max((k for k, r in enumerate(run.rows) if r["t"] <= t), default=None)
        while i is not None and i > 0 and run.rows[i].get("launch") != "salvo" and t - run.rows[i]["t"] < 3.0:
            i -= 1
        while i is not None and i > 0 and run.rows[i - 1].get("launch") in ("salvo", "queued"):
            i -= 1
        if i is None:
            continue
        t_first = run.rows[i]["t"]
        t0 = t_first
        for r in reversed(run.rows[:i + 1]):
            if t_first - r["t"] > SWEEP_LOOKBACK_SEC:
                break
            try:
                still, arm = run._standing(r)
            except (KeyError, ValueError):
                continue
            if still and ARM_MIN_DEG <= arm <= ARM_MAX_DEG:
                t0 = r["t"]
                break
        clamped = bool(out) and out[-1]["t1"] > t0 and "[" in out[-1]["what"]   # it follows a FAILED launch (a jam, a stall, given up): the arm was in that launch's recovery
        if out:
            t0 = max(t0, out[-1]["t1"])   # a launch that follows a failed one: the arm was never back at the HOLD in between
        out.append(dict(t0=t0, t1=t, what="#%s %s%s" % (m.group(1), m.group(3), "" if m.group(2) == "done" else " [%s]" % m.group(2)[:40]), believed=m.group(4), truth=False, clamped=clamped))
    return out


def cs4_scan(run, reads, t0, t1):
    """What CS4 read from t0 to t1, with the arm angle unwrapped from the start: [(arm, letter, read or None)], and where it came from ('TR lines' or 'sample rows')."""
    mine = [r for r in reads if r["sensor"] == 3 and t0 - 0.3 <= r["t"] <= t1 and r["arm"] is not None]
    if len(mine) >= 3:
        seq, source = [(r["arm"], r["letter"], r, r["t"]) for r in mine], "TR lines"
    else:
        seq, source = [], "sample rows"
        col = "turned_deg" if run.kind == "test" else "pusher_deg"
        for r in run.rows:
            if t0 - 0.3 <= r["t"] <= t1 and len(r.get("slots", "")) == 4:
                try:
                    seq.append((float(r[col]), r["slots"][3], None, r["t"]))
                except (KeyError, ValueError):
                    pass
    out, offset, prev = [], 0.0, None
    for arm, letter, read, t in seq:
        if prev is None:
            arm0 = norm_arm(arm)
            offset = arm0 - arm
        else:
            d = arm - prev
            if d < -180.0:
                offset += 360.0
            elif d > 180.0:
                offset -= 360.0
        prev = arm
        out.append((arm + offset, letter, read, t))
    return out, source


def stretches(scan):
    """Consecutive readings of one letter, for the listing: [(letter, arm at its first reading, arm at its last, readings)], the arm as the furthest it had been."""
    out = []
    for far, letter, t in scan:
        if out and out[-1][0] == letter:
            out[-1][2], out[-1][3] = far, out[-1][3] + 1
        else:
            out.append([letter, far, far, 1])
    return out


def sweep_readout(scan, lag_sec=0.0):
    """
    The load as it passed CS4: [kind, least, most, deg or None] per run of one kind, first out first, and whether the sweep reached the end of the load.

    How it is worked out. The arm goes round and pushes the row from behind, so the row's TAIL is always at the arm's front, and it passes CS4 when the arm is at SWEEP_TAIL_AT_DEG. From the first change of kind
    on, the place where one kind gives way to the next is therefore known in degrees from the tail, whatever the arm did before it touched the row: a run's length is the arm travel between its two borders (the
    last run: from its border to the tail), and its count is that over the element's width, rounded. The FIRST run is different: it is under CS4 when the sweep starts, partly past it, and it stands still until
    the arm arrives, so its length is not in the sweep. It is given as "1 to n", n being what the track's capacity leaves beside the other runs. A load of one kind only is one first run: the sweep says its kind, not its count.
    """
    arm0 = scan[0][0]
    runs = []   # [kind, far of its first reading, far of its last reading, time of its first reading]
    o_from = None
    reached = False
    for far, letter, t in scan:
        if far >= SWEEP_TAIL_AT_DEG + SWEEP_LAG_DEG or (letter == "A" and far >= SWEEP_ARM_FROM_DEG):
            reached = True
            break
        kind = "P" if letter == "P" else "N" if letter in "RB" else None
        if kind is None:
            if letter == "O":
                o_from = far if o_from is None else o_from
                if runs and far - o_from >= SWEEP_O_ELEMENT_DEG and runs[-1][0] != "?" and far - runs[-1][2] >= SWEEP_O_ELEMENT_DEG:
                    runs.append(["?", o_from, far, t])
                elif runs and runs[-1][0] == "?":
                    runs[-1][2] = far
            continue
        o_from = None
        if runs and runs[-1][0] == kind:
            runs[-1][2] = far
        else:
            runs.append([kind, far, far, t])
    reached = reached or (bool(scan) and scan[-1][0] >= SWEEP_TAIL_AT_DEG - 5.0)
    borders = []
    for k in range(len(runs) - 1):
        t_b = runs[k + 1][3]
        near = [(far, t) for far, letter, t in scan if abs(t - t_b) <= 0.25]
        speed = (near[-1][0] - near[0][0]) / (near[-1][1] - near[0][1]) if len(near) >= 2 and near[-1][1] > near[0][1] else 0.0
        b = (runs[k][2] + runs[k + 1][1]) / 2.0 - speed * lag_sec   # the change showed late by lag_sec: that far back along the arm's travel
        borders.append(max(b, borders[-1] if borders else arm0))
    out = []
    for k, (kind, first, last, t_first) in enumerate(runs):
        if k == 0:
            out.append([kind, 1, None, None])
            continue
        end = borders[k] if k < len(runs) - 1 else (SWEEP_TAIL_AT_DEG if reached else last)
        deg = max(0.0, end - borders[k - 1])
        n = 1 if kind == "?" else max(1, int(round(deg / W[kind])))
        out.append([kind, n, n, deg])
    if out:
        rest = sum(W.get(kind, W["P"]) * n for kind, n, m, deg in out[1:])
        room = CAPACITY_DEG + min(max(arm0, 0.0), SWEEP_WAIT_DEG) + OVERFILL_DEG - rest   # the row had to fit in the track with the arm where it stood
        held = sum(n for kind, n, m, deg in out[1:])
        out[0][2] = 1 if out[0][0] == "?" else max(1, min(int(room // W[out[0][0]]), MAX_HELD - held))
    return out, reached


def readout_text(runs):
    return " ".join("%s x %s" % (kind, n if n == m else "%d to %d" % (n, m)) for kind, n, m, deg in runs) or "nothing"


def believed_runs(load):
    out = []
    for c in load:
        if out and out[-1][0] == c:
            out[-1][1] += 1
        else:
            out.append([c, 1])
    return out


def compare(runs, want, reached=True):
    """
    ('same' | 'count' (the same kinds in order, another count) | 'order' (the kinds differ) | None (the load given has an undecided element), what the sweep's undecided elements were taken as).
    An element the sweep could not name (a long O) is tried as a pollen and as a nectar; the best outcome counts. A sweep that did not reach the end of the load (a salvo stopped
    by a jam: the row stops with the wheel) is held against the FRONT of the load only: its kinds must be the load's first ones, and its last run may be cut short.
    """
    if "?" in want:
        return None, ""
    wr = believed_runs(want)
    best = ("order", "")
    unknown = [k for k, r in enumerate(runs) if r[0] == "?"]
    for kinds in itertools.product("PN", repeat=len(unknown)):
        merged = []
        for k, (kind, lo, hi, deg) in enumerate(runs):
            kind = kinds[unknown.index(k)] if k in unknown else kind
            if merged and merged[-1][0] == kind:
                merged[-1][1], merged[-1][2] = merged[-1][1] + lo, merged[-1][2] + hi
            else:
                merged.append([kind, lo, hi])
        if not reached and merged and len(merged) <= len(wr):
            if [r[0] for r in merged] != [w[0] for w in wr[:len(merged)]]:
                continue
            last = len(merged) - 1
            v = "same" if all((r[1] <= w[1] <= r[2]) if k < last else r[1] <= w[1] for k, (r, w) in enumerate(zip(merged, wr))) else "count"
        elif [r[0] for r in merged] != [w[0] for w in wr]:
            continue
        else:
            v = "same" if all(r[1] <= w[1] <= r[2] for r, w in zip(merged, wr)) else "count"
        if v == "same" or best[0] == "order":
            best = (v, "".join(kinds))
        if v == "same":
            break
    return best


VERDICT = {"same": "agrees", "count": "the same kinds in order, ANOTHER COUNT", "order": "DIFFERS", None: "not judged (the load given has an undecided element)", "follows": "not judged (it follows a failed launch: its window starts in that launch's recovery)"}

FLIP_LINE = re.compile(r"FLYWHEEL POSITION -> (POLLEN|NECTAR)")
SUMMARY_SENSORS = re.compile(r"sensors read (\S+?)[,)]")


def launch_summary(run, L):
    """The LAUNCH SUMMARY line that ends a launch, or ''."""
    return next((e for t, e in run.events if t == L["t1"] and e.startswith("LAUNCH SUMMARY")), "")


def flip_findings(run, L, raw, letters):
    """
    The flywheel servo's changes during the salvo against what was in front of CS4 at that moment (the grouped letters): a change to POLLEN with a nectar still read at CS4 on both
    sides of it (that nectar then goes into the wheel at the pollen position and speed: the jams of 2026-12-07 23:15), or to NECTAR with a pollen still there. [(text, harmful)].
    """
    started = next((t for t, e in run.events if L["t0"] <= t <= L["t1"] and (e.startswith("MIXED SALVO started") or e.startswith("SALVO started"))), None)
    if started is None:
        return []
    out = []
    for t, e in run.events:
        if not (started <= t <= L["t1"]):
            continue
        m = FLIP_LINE.search(e)
        if not m:
            continue
        before = [k for k, x in enumerate(raw) if x[3] <= t]
        after = [k for k, x in enumerate(raw) if x[3] > t]
        if not before or not after:
            continue
        kb, ka = letters[before[-1]], letters[after[0]]
        wrong = "N" if m.group(1) == "POLLEN" else "P"
        if believed_kinds(kb) == wrong and believed_kinds(ka) == wrong:
            last = after[0]
            while last + 1 < len(raw) and believed_kinds(letters[last + 1]) == wrong:
                last += 1
            what = "a NECTAR" if wrong == "N" else "a pollen"
            out.append(("the servo went to %s at arm %.0f deg with %s still at CS4 (read there until arm %.0f deg, %.2f s later)" % (
                m.group(1), raw[before[-1]][0], what, raw[last][0], raw[last][3] - t), wrong == "N"))
    return out


def cmd_sweep(args):
    tally = collections.Counter()
    for path in args.logs:
        run = Run(path)
        print("=" * 8, path, "|", run.head[:70])
        if run.kind == "other":
            print("  no track sensor columns in this log")
            continue
        reads = track_reads(run.events)
        found = find_launches(run)
        if not found:
            print("  no launch in this log")
            continue
        for L in found:
            raw, source = cs4_scan(run, reads, L["t0"], L["t1"])
            if len(raw) < 2:
                print("  %8.1f  %s of %s: no CS4 readings in its window" % (L["t0"], L["what"], L["believed"]))
                continue
            # the arm's angle as degrees from the HOLD the SALVO started at: between two launches the arm can go a whole turn (an auto's gather), which would put the salvo a turn on
            ts = L.get("ts") or next((t for t, e in run.events if L["t0"] <= t <= L["t1"] and (e.startswith("SALVO started") or e.startswith("MIXED SALVO started"))), None)
            before = [x for x in raw if ts is not None and x[3] <= ts]
            if before:
                turns = round((before[-1][0] - norm_arm(before[-1][0])) / 360.0)
                if turns:
                    raw = [(arm - 360.0 * turns, letter, read, t) for arm, letter, read, t in raw]
                    raw = [x for x in raw if x[0] > -180.0 or x[3] > ts]   # reads from the turn before belong to no load of this launch
            grouped = source == "TR lines" and not args.robot_letters
            if grouped:
                letters, absorbed, groups = cs4_group_letters([read for arm, letter, read, t in raw])
            else:
                letters, absorbed, groups = [letter for arm, letter, read, t in raw], [], []
            scan, far = [], -1e9
            for (arm, letter, read, t), mine in zip(raw, letters):
                far = max(far, arm)   # the furthest the arm has been: the row does not come back with it
                scan.append((far, mine, t))
            runs, reached = sweep_readout(scan, SWEEP_LAG_SEC[source])
            failed = "[" in L["what"] and ("STALL" in L["what"] or "JAM" in L["what"])
            reached = reached and not failed   # a stalled wheel stops the row: the arm's travel past the tail angle no longer means the whole load passed CS4
            summary = launch_summary(run, L)
            believed, against = L["believed"], "typed label" if L["truth"] else "the robot's load"
            ms = SUMMARY_SENSORS.search(summary)
            if believed_kinds(believed) == "" and ms and believed_kinds(ms.group(1)):
                believed, against = ms.group(1), "the track sensors' load: the tracker had none"   # an auto's preload: the tracker is not told, the sensors see it
            want = believed_kinds(believed)
            v, taken = compare(runs, want, reached)
            if L.get("clamped"):
                v, taken = "follows", ""   # its window starts where the launch before it ended, the arm not back at the HOLD (a jam's recovery, an eject's turns): not judged
            who = "typed" if L["truth"] else "robot"
            tally[(who, "n")] += 1
            tally[(who, v)] += 1
            tally[(source, "launches")] += 1
            moving = [b[0] - a[0] for a, b in zip(scan, scan[1:]) if b[0] - a[0] >= 3.0]
            print("  %8.1f  %s of %s (%s) | passed CS4: %s%s | %s | %d CS4 readings from the %s%s, %.0f deg apart while the arm moved" % (
                L["t0"], L["what"], believed, against, readout_text(runs), "" if reached else " (the sweep did not reach the end of the load)",
                VERDICT[v] + (" (the undecided element taken as %s)" % " and ".join("a pollen" if c == "P" else "a nectar" for c in taken) if taken and v != "order" else ""), len(scan), source,
                " sorted by group" if grouped else "", quantile(moving, 0.5) if moving else 0.0))
            # a failed launch: does what passed CS4 explain it?
            flips = flip_findings(run, L, raw, letters) if grouped else []
            if failed:
                tally["failed"] += 1
                why = []
                if v == "order":
                    why.append("the load was not what the launch was planned for: CS4 saw %s, the plan was %s" % (readout_text(runs), believed))
                why += [text for text, harmful in flips if harmful]
                if why:
                    tally["failed explained"] += 1
                print("              %s: %s" % ("JAM EXPLAINED" if why else "JAM NOT EXPLAINED by CS4", "; ".join(why) if why else "the load and the servo's changes agree with what CS4 saw"))
            else:
                for text, harmful in flips:
                    if not harmful and not args.detail:
                        continue   # a pollen at the nectar position and speed launches; listed with --detail only
                    print("              %s: %s" % ("NOTE" if not harmful else "RISK", text))
            if args.detail or v in ("count", "order"):
                for kind, n, m, deg in runs:
                    print("              %s: %s" % (kind, "the first run, under CS4 at the start: its length is not in the sweep" if deg is None else "%.0f deg, %.2f widths" % (deg, deg / W.get(kind, W["P"]))))
                print("              CS4 letter by arm angle: " + "  ".join("%s %.0f-%.0f (%d)" % (l, a, b, n) for l, a, b, n in stretches(scan)))
                if absorbed:
                    print("              absorbed by their group (a lone change of kind or a faint read): " + "  ".join("%s at %.0f" % (c, raw[k][0]) for k, c in absorbed))
            if args.trace:
                for (arm, letter, read, t), mine in zip(raw, letters):
                    print("              %7.1f %s%s%s" % (arm, mine, "" if mine == letter else " (logged %s)" % letter, "" if read is None else "  shares %.3f/%.3f/%.3f alpha %.3f dist %s %s" % (
                        read["r"], read["g"], read["b"], read["alpha"], "-" if read["dist"] is None else "%.2f" % read["dist"], read["mark"])))
    print()
    for who, text in (("typed", "launch(es) of a load typed in full (the truth)"), ("robot", "launch(es) judged against the robot's own load (not a truth)")):
        n = tally[(who, "n")]
        if n:
            print("%d %s: the sweep agrees in %d, has the same kinds in order but another count in %d, differs in %d, not judged %d (an undecided element %d, following a failed launch %d)" % (
                n, text, tally[(who, "same")], tally[(who, "count")], tally[(who, "order")], tally[(who, None)] + tally[(who, "follows")], tally[(who, None)], tally[(who, "follows")]))
    print("CS4 readings came from the TR lines in %d launch(es)%s, and from the sample rows (the slot letter, held between reads) in %d" % (
        tally[("TR lines", "launches")], " (sorted again from the raw values, by group)" if not args.robot_letters else " (the robot's logged letters)", tally[("sample rows", "launches")]))
    if tally["failed"]:
        print("%d launch(es) ended in a flywheel stall or jam: CS4 explains %d (the load was not as planned, or a nectar was still at CS4 when the servo went to POLLEN)" % (
            tally["failed"], tally["failed explained"]))
    print("The first run's count is not in the sweep (\"1 to n\": n is what the capacity leaves); the other counts are arm travel over the element's width, rounded.")
    print("In a one-sweep salvo the feed wheel can move the front of the row on before the arm reaches its tail, so the counts there are less sure than in a mixed salvo.")


def main():
    global POS, GAP_DEG, EDGE_DEG
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--cs1", type=float), ap.add_argument("--cs2", type=float), ap.add_argument("--cs3", type=float)
    ap.add_argument("--gap", type=float), ap.add_argument("--edge", type=float, default=EDGE_DEG)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("--curves", action="store_true", help="print each sensor's whole curve")
    sub.add_parser("score")
    r = sub.add_parser("replay")
    r.add_argument("logs", nargs="+")
    r.add_argument("--min-sec", type=float, default=0.3, help="leave out readings that stood for less (default 0.3)")
    p = sub.add_parser("positions")
    p.add_argument("logs", nargs="+")
    p.add_argument("--from-raw", action="store_true", help="judge 'sees the pollen' from the raw values with this tool's limits, not the robot's flags")
    rd = sub.add_parser("reads")
    rd.add_argument("logs", nargs="+")
    rd.add_argument("--csv", help="write the TR lines of the (last) log to this file as a table")
    sw = sub.add_parser("sweep")
    sw.add_argument("logs", nargs="+")
    sw.add_argument("--detail", action="store_true", help="list the stretches of every launch, not only of those that differ")
    sw.add_argument("--trace", action="store_true", help="list every CS4 reading of every launch (with its raw values where the log has TR lines)")
    sw.add_argument("--robot-letters", action="store_true", help="use the robot's logged (debounced) CS4 letters instead of sorting the raw values by group")
    e = sub.add_parser("explain")
    e.add_argument("letters"), e.add_argument("arm", type=float), e.add_argument("--top", type=int, default=12)
    args = ap.parse_args()
    POS = [args.cs1 if args.cs1 is not None else POS[0], args.cs2 if args.cs2 is not None else POS[1], args.cs3 if args.cs3 is not None else POS[2], POS[3]]
    GAP_DEG = args.gap if args.gap is not None else GAP_DEG
    EDGE_DEG = args.edge
    {"calibrate": cmd_calibrate, "score": cmd_score, "replay": cmd_replay, "explain": cmd_explain, "positions": cmd_positions, "reads": cmd_reads, "sweep": cmd_sweep}[args.cmd](args)


if __name__ == "__main__":
    main()
