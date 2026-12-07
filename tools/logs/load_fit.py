"""PC replay of the LOAD FIT: which loads can explain what the four track sensors read, given where the sensors are and where the pusher arm is.

    python tools/logs/load_fit.py calibrate                       # where the sensors are, from the typed-label Mixed Salvo Test logs
    python tools/logs/load_fit.py score                           # the labelled loads: the fit's answer beside the letters' answer
    python tools/logs/load_fit.py replay robot-logs\\<day>\\<run>.log  # every standing reading of one run: fit, robot, what was launched
    python tools/logs/load_fit.py explain ..OB 0                  # one reading (CS1 first) at one arm angle: every load's cost
    python tools/logs/load_fit.py positions robot-logs\\<day>\\<run>.log  # a Track Sensor Position Study run: the measured sensor angles and the GAP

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
        self.kind = "test" if "Mixed Salvo Test" in self.head else "teleop" if "pusher_deg" in (self.rows[0] if self.rows else {}) else "other"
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


def pass_edges(steps):
    """steps = [(arm, [saw pollen per sensor])] in the order they were taken. Per sensor: (seen from, edge) in arm degrees, None where not found."""
    out = []
    for k in range(4):
        run = longest_run([s[1][k] for s in steps])
        seen_from = edge = None
        if run and run[1] - run[0] >= 1:
            if run[1] + 1 < len(steps):
                edge = (steps[run[1]][0] + steps[run[1] + 1][0]) / 2.0
            if run[0] > 0:
                seen_from = (steps[run[0] - 1][0] + steps[run[0]][0]) / 2.0
        out.append((seen_from, edge))
    return out


def cmd_positions(args):
    cs4 = POS[3]
    results = []
    for path in args.logs:
        head, rows, events = read_log(path)
        passes = collections.OrderedDict()
        for t, e in events:
            m = POSITION_STEP.match(e)
            if not m:
                continue
            saw = [ch == "P" for ch in m.group(5)]
            if args.from_raw:   # judge the pollen from the raw values with this tool's own limits instead of the robot's flags
                saw = [False] * 4
                for s in RAW_SENSOR.finditer(m.group(6)):
                    shift, r, g, b = float(s.group(3)), float(s.group(4)), float(s.group(5)), float(s.group(6))
                    saw[int(s.group(1)) - 1] = shift >= OTHER_MIN_SHIFT and g >= RELAXED_G_OVER_B * b and r <= POLLEN_MAX_RED
            arm_seen = bool(ARM_LETTER.search(m.group(6)) and ARM_LETTER.search(m.group(6)).group(1) == "A")
            passes.setdefault(int(m.group(1)), []).append((float(m.group(3)), saw, arm_seen))
        print("=" * 8, path, "|", head[:70])
        if not passes:
            print("  no POSITION STEP lines: not a Track Sensor Position Study run")
            continue
        for n, steps in passes.items():
            edges = pass_edges(steps)
            sizes = [abs(b[0] - a[0]) for a, b in zip(steps, steps[1:])]
            line = "  pass %d: %d stops from %.1f to %.1f deg (median step %.1f)" % (n, len(steps), steps[0][0], steps[-1][0], sorted(sizes)[len(sizes) // 2] if sizes else 0.0)
            for k in (3, 2, 1, 0):
                sf, ed = edges[k]
                line += " | CS%d %s to %s" % (k + 1, "start" if sf is None else "%.1f" % sf, "NOT FOUND" if ed is None else "%.1f" % ed)
                if sf is not None and ed is not None:
                    line += " (%.0f wide)" % (sf - ed)
            print(line)
            arm = longest_run([s[2] for s in steps])
            if arm:
                print("          CS4 saw the arm from %.1f to %.1f deg: centre %.1f (expected %.1f; the difference is the pusher zero's error, which moves the GAP and not the sensors)" % (
                    steps[arm[0]][0], steps[arm[1]][0], (steps[arm[0]][0] + steps[arm[1]][0]) / 2.0, cs4 - 360.0))
            if all(ed is not None for sf, ed in edges):
                e = [ed for sf, ed in edges]
                res = (360.0 + e[3] - cs4, cs4 + e[0] - e[3], cs4 + e[1] - e[3], cs4 + e[2] - e[3])
                results.append(res)
                print("          GAP %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f" % res)
            else:
                print("          not every edge found: this pass gives no result")
    if results:
        cols = list(zip(*results))
        med = [sorted(c)[len(c) // 2] for c in cols]
        spread = [max(c) - min(c) for c in cols]
        print()
        print("%d pass(es) with all four edges. Median: GAP %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f (CS4 %.1f)" % ((len(results),) + tuple(med) + (cs4,)))
        print("Largest difference between passes: GAP %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f deg%s" % (tuple(spread) + ("" if len(results) > 1 else "  (one pass: run two or three to see whether they agree)",)))
        if max(spread) > 6.0:
            print("The passes differ by more than 6 deg: the pollen did not stay on the arm's back in at least one of them.")
        print("To try them:  python tools/logs/load_fit.py --cs1 %.1f --cs2 %.1f --cs3 %.1f --gap %.1f score" % (med[1], med[2], med[3], med[0]))
        print("To keep them: put them in POS and GAP_DEG at the top of this file (and in specs/tools.md section 4.1, robot_design/sensors.md).")


def cmd_explain(args):
    a = Answer(args.letters, args.arm)
    print("Reading %s (CS1 first) with the arm %.0f deg past the HOLD: %s; full: %s" % (args.letters, args.arm, a.text(), a.full()))
    for c, l in a.ranked[:args.top]:
        print("   %4.1f  %-5s %5.1f deg%s" % (c, l or "empty", width(l), "   (packed)" if len(l) >= PACKED_FROM else ""))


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
    e = sub.add_parser("explain")
    e.add_argument("letters"), e.add_argument("arm", type=float), e.add_argument("--top", type=int, default=12)
    args = ap.parse_args()
    POS = [args.cs1 if args.cs1 is not None else POS[0], args.cs2 if args.cs2 is not None else POS[1], args.cs3 if args.cs3 is not None else POS[2], POS[3]]
    GAP_DEG = args.gap if args.gap is not None else GAP_DEG
    EDGE_DEG = args.edge
    {"calibrate": cmd_calibrate, "score": cmd_score, "replay": cmd_replay, "explain": cmd_explain, "positions": cmd_positions}[args.cmd](args)


if __name__ == "__main__":
    main()
