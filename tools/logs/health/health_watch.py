"""Robot health watch (2026-12-12, installed at States; run by robot_watch.py after each log pull): after each log pull, compare the new runs' health numbers with what was normal lately and say what moved.

    python health_watch.py                 # the runs not seen before: a short report each, then they are remembered
    python health_watch.py --brief         # the same, but only one line per WARN (for robot_watch.py on a USB plug-in)
    python health_watch.py --day 2026-12-12            # report every run of that day again (nothing is remembered twice)
    python health_watch.py path\\to\\a.log [more]      # report these runs
    python health_watch.py --replay        # go through the whole history in order as if each run had just arrived; prints the evaluation
    python health_watch.py --show intake_run_amps [--kind teleop]   # the history of one number, with the baseline it was judged against
    python health_watch.py --accept intake_run_amps --kind teleop --note "new rollers"   # 'this level is the new normal from now on'
    --logs DIR   the robot-logs folder (default: the repo's)        --state DIR   where the cache and the accept list live (default: robot-logs/health)

Hook for tools/logs/robot_watch.py (in pull_and_match, right after the "LOGS PULLED" line; the tool finds the new runs itself):
    h = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "logs", "health", "health_watch.py"), "--brief"], cwd=ROOT, capture_output=True, text=True)
    for line in h.stdout.splitlines():
        say(line)          # 'HEALTH WARN <file> <part>: <what, the number, the usual number>' per WARN, then one summary line

How it works
  * Only like is compared with like: the competition TeleOp against earlier competition TeleOps, autos against autos (drive legs: against the same auto).
  * Each number (extract.py) is defined so that it means the same in every run, e.g. 'median intake current while the intake runs IN, start-up left out, beam clear'.
  * Baseline = the last 15 runs of that kind that were long enough (20 s) and were not themselves a WARN, not older than 45 days. Median and spread (MAD), so one odd run does not move it.
  * A number is flagged when it is BOTH unusual for its own scatter (3 spreads away) AND past a plain step (e.g. intake +20 % = WATCH, +40 % = WARN). Noisy numbers can only WATCH.
  * A WARN level is kept OUT of the baseline, so a fault does not become normal. After 5 full runs in a row at the new level the tool adopts it and says so
    (a rebuilt mechanism); --accept does that at once. Known changes restart a baseline by themselves: a new flywheel control law, re-measured colour baselines.
  * A flag that the run before already had is marked '[as in the run before]'.
  * Slow creep: the last 5 runs against the older half of the last 30. Reported as WATCH (creep).
  * Fixed rules need no baseline: battery sag, flywheel encoder lost, colour sensor near its presence threshold, Pinpoint in backup mode, a crash ...
"""
import argparse
import glob
import json
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from extract import extract, EXTRACT_VERSION  # noqa: E402

DEFAULT_LOGS = os.path.normpath(os.path.join(HERE, "..", "..", "..", "robot-logs"))
DEFAULT_STATE = os.path.join(DEFAULT_LOGS, "health")   # the cache and the accept list (robot-logs is not in git)

BASE_N = 15          # runs in the baseline
KEEP_N = 30          # runs kept for the creep check
MIN_BASE = 5         # runs needed before anything is judged
MIN_RUN_SEC = 20.0   # a run shorter than this is judged but never becomes part of a baseline
MAX_AGE_DAYS = 45
ADOPT_N = 5          # WARN runs in a row after which the new level is adopted
Z_MIN = 3.0

# name: (group, plain words, unit, bad direction, WATCH step, WARN step (None = can only WATCH), smallest spread, what restarts the baseline, kinds)
# a step is ('rel', fraction of the usual value) or ('abs', amount)
M = {
    "intake_run_amps":   ("intake",   "intake current while running in",            "A",   "high", ("rel", 0.20), ("rel", 0.40), ("rel", 0.04), None, "ta"),
    "intake_rise_amps":  ("intake",   "intake current rise inside the run",         "A",   "high", ("abs", 0.15), None,          ("abs", 0.04), None, "t"),
    "beam_block_ms":     ("intake",   "time an element blocks the beam",            "ms",  "high", ("rel", 0.50), None,          ("rel", 0.10), None, "ta"),
    "fly_hold_effort":   ("flywheel", "flywheel effort to hold speed",              "V per 1000 ticks/s", "high", ("rel", 0.06), ("rel", 0.12), ("rel", 0.015), "fly_law", "ta"),
    "fly_hold_amps":     ("flywheel", "flywheel current at speed",                  "A",   "high", ("rel", 0.25), None,          ("rel", 0.05), "fly_law", "ta"),
    "fly_spinup_s":      ("flywheel", "flywheel spin-up from rest",                 "s",   "high", ("rel", 0.30), ("rel", 0.80), ("rel", 0.08), "fly_law", "ta"),
    "fly_salvo_dip_pct": ("flywheel", "flywheel dip in a salvo",                    "%",   "high", ("abs", 2.5),  None,          ("abs", 0.5),  "fly_law", "ta"),
    "pusher_sweep_amps": ("pusher",   "pusher current in a sweep",                  "A",   "high", ("rel", 0.80), None,          ("rel", 0.15), None, "ta"),
    "pusher_sweep_dps":  ("pusher",   "pusher sweep speed",                         "deg/s", "low", ("rel", 0.15), None,         ("rel", 0.04), None, "ta"),
    "bat_sag_v":         ("battery",  "battery drop under load",                    "V",   "high", ("abs", 0.7),  None,          ("abs", 0.15), None, "ta"),
    "pp_faults_per_min": ("pinpoint", "Pinpoint bad reads per minute",              "",    "high", ("abs", 3.0),  None,          ("abs", 0.7),  None, "ta"),
    "pp_hz":             ("pinpoint", "Pinpoint's own loop rate",                   "Hz",  "low",  ("rel", 0.06), None,          ("rel", 0.015), None, "t"),
    "loop_p95_ms":       ("loop",     "slow end of the loop time (95 % under)",     "ms",  "high", ("rel", 0.40), None,          ("rel", 0.05), None, "ta"),
    "io_pose_ms":        ("loop",     "time per loop talking to the Pinpoint",      "ms",  "high", ("rel", 0.60), None,          ("rel", 0.08), None, "ta"),
    "io_counter_ms":     ("loop",     "time per loop reading the colour sensors",   "ms",  "high", ("rel", 0.60), None,          ("rel", 0.06), None, "ta"),
}
for i in (1, 2, 3, 4):
    M["cs%d_empty_alpha" % i] = ("colour", "CS%d brightness at an empty track" % i, "", "both", ("abs", 0.04), None, ("abs", 0.008), "cs_baselines", "ta")
    M["cs%d_empty_dist" % i] = ("colour", "CS%d distance at an empty track" % i, "cm", "both", ("abs", 0.5), None, ("abs", 0.1), "cs_baselines", "ta")

ORDER = {"WARN": 0, "WATCH": 1, "INFO": 2, "OK": 3}


def med(a):
    return st.median(a)


def step_size(step, usual):
    return step[1] * abs(usual) if step[0] == "rel" else step[1]


def days_between(a, b):
    """Whole days from 'YYYY-MM-DD ...' a to b (rough: a year of 12 x 31-day months is good enough for an age limit)."""
    def n(s):
        return int(s[0:4]) * 372 + int(s[5:7]) * 31 + int(s[8:10])
    return n(b) - n(a)


class Series:
    """The remembered runs of one number for one kind of run."""

    def __init__(self):
        self.vals = []      # (opened, value) of the runs in the baseline, oldest first
        self.pending = []   # WARN runs in a row
        self.sig = None
        self.creep = False

    def base(self, now):
        v = [x for t, x in self.vals if days_between(t, now) <= MAX_AGE_DAYS]
        return v[-BASE_N:]


class Watch:
    def __init__(self, accepts=None):
        self.series = {}
        self.legs = {}          # (auto name, leg) -> list of 1/0 (timed out or not), oldest first
        self.accepts = list(accepts or [])   # dicts: metric, kind, since ('YYYY-MM-DD HH:MM:SS'), note
        self.done_accepts = set()
        self.last_flags = {}

    # ---- one run ----
    def judge(self, e):
        """Findings of one run, as (level, group, text, key). Updates the baselines."""
        meta, m, f = e["meta"], e["m"], e["facts"]
        kind, now = meta["kind"], meta["opened"] or ""
        long_enough = meta["run_sec"] >= MIN_RUN_SEC
        out = []
        counted = 0
        for name, spec in M.items():
            group, words, unit, direction, s_watch, s_warn, s_floor, sig_key, kinds = spec
            if kind[0] not in kinds or name not in m:
                continue
            x = m[name]
            key = (kind, name)
            s = self.series.setdefault(key, Series())
            # a known change restarts the baseline
            sig = f.get(sig_key) if sig_key else None
            if sig_key:
                sig = sig or "-"
                if s.sig is not None and sig != s.sig and s.vals:
                    s.vals, s.pending = [], []
                    out.append(("INFO", group, "%s: baseline restarted (%s changed)" % (words, {"fly_law": "the flywheel control law", "cs_baselines": "the stored colour baselines"}[sig_key]), name))
                s.sig = sig
            for i, a in enumerate(self.accepts):
                if i not in self.done_accepts and a["metric"] == name and a.get("kind", kind) == kind and now >= a["since"]:
                    self.done_accepts.add(i)
                    s.vals, s.pending = [], []
                    out.append(("INFO", group, "%s: baseline restarted (accepted as the new normal: %s)" % (words, a.get("note", "")), name))
            base = s.base(now)
            level = "OK"
            if len(base) >= MIN_BASE:
                counted += 1
                usual = med(base)
                spread = 1.4826 * med([abs(b - usual) for b in base])
                spread = max(spread, step_size(s_floor, usual), 1e-9)
                d = x - usual
                dev = d if direction == "high" else -d if direction == "low" else abs(d)
                z = dev / spread
                if s_warn is not None and dev >= step_size(s_warn, usual) and z >= Z_MIN:
                    level = "WARN"
                elif s_warn is not None and s.pending and dev >= step_size(s_watch, usual) and z >= Z_MIN:
                    level = "WARN"      # it was a WARN in the run before and has not come back under the WATCH step: still the same fault
                elif dev >= step_size(s_watch, usual) and z >= Z_MIN:
                    level = "WATCH"
                short = ""
                if level == "WARN" and not long_enough:
                    level, short = "WATCH", " (a short run: no WARN from it)"
                if level != "OK":
                    pct = (" (%+.0f %%)" % (100.0 * d / usual)) if abs(usual) > 1e-6 and s_watch[0] == "rel" else ""
                    streak = len(s.pending) + 1 if level == "WARN" and s.pending else 0
                    out.append((level, group, "%s %s %s, usual %s%s; the last %d %s ran %s to %s%s" % (
                        words, fmt(x), unit, fmt(usual), pct, len(base), "TeleOps" if kind == "teleop" else "autos", fmt(min(base)), fmt(max(base)),
                        "; run %d in a row" % streak if streak > 1 else short), name))
                else:
                    # slow creep: the last 5 (with this one) against the older half of what is kept
                    allv = [v for t, v in s.vals if days_between(t, now) <= MAX_AGE_DAYS]
                    if len(allv) >= 16:
                        recent = med(allv[-4:] + [x])
                        old = allv[:-4][:max(8, len(allv) // 2)]
                        ref = med(old)
                        dd = recent - ref
                        dv = dd if direction == "high" else -dd if direction == "low" else abs(dd)
                        creeping = dv >= step_size(s_watch, ref)
                        if creeping and not s.creep:
                            level = "WATCH"     # said once, when it begins
                            out.append((level, group, "%s is creeping: the last 5 runs %s %s against %s before" % (words, fmt(recent), unit, fmt(ref)), name + ":creep"))
                        if long_enough:
                            s.creep = creeping
            # remember
            if long_enough:
                if level == "WARN":
                    s.pending.append((now, x))
                    if len(s.pending) >= ADOPT_N:
                        s.vals = list(s.pending)
                        s.pending = []
                        out.append(("INFO", group, "%s: %d runs in a row at the new level, it is now taken as normal (%s %s). If nothing was changed on the robot, this is a fault that stayed." % (
                            words, ADOPT_N, fmt(med([v for t, v in s.vals])), unit), name + ":adopted"))
                else:
                    s.pending = []
                    s.vals.append((now, x))
                    s.vals = s.vals[-KEEP_N:]
        out += self.fixed_rules(e)
        out.sort(key=lambda r: ORDER[r[0]])
        # a flag that the run of this kind before it already had is marked, so a standing condition reads as one thing and not as news each time
        before = self.last_flags.get(kind, set())
        now_flags = set((r[3], r[0]) for r in out if r[0] in ("WARN", "WATCH"))
        out = [(lv, g, t + (" [as in the run before]" if (k, lv) in before else ""), k) for lv, g, t, k in out]
        if long_enough:
            self.last_flags[kind] = now_flags
        return out, counted

    # ---- rules that need no baseline ----
    def fixed_rules(self, e):
        meta, m, f = e["meta"], e["m"], e["facts"]
        kind = meta["kind"]
        out = []

        def add(level, group, text, key):
            out.append((level, group, text, key))

        v = m.get("bat_min_v")
        if v is not None:
            if v < 8.0:
                add("WARN", "battery", "battery fell to %.1f V in the run (the expansion hub dropped out at 7.4 V on 2026-11-06): change the battery, check the connectors" % v, "bat_min_v")
            elif v < 8.8:
                add("WATCH", "battery", "battery fell to %.1f V in the run" % v, "bat_min_v")
        v = m.get("bat_rest_v")
        if v is not None and v == v:
            if v < 12.0:
                add("WARN", "battery", "battery read %.2f V at rest at Start: it went in nearly flat; change it" % v, "bat_rest_v")
            elif v < 12.6:
                add("WATCH", "battery", "battery read %.2f V at rest at Start: not fully charged" % v, "bat_rest_v")
        v = m.get("bat_top_v")
        if v is not None and v < 11.9 and meta["run_sec"] >= 10:
            add("WATCH", "battery", "battery read only %.1f V at its best in the run: it went in low" % v, "bat_top_v")
        if f.get("fly_encoder_lost"):
            add("WARN", "flywheel", "the robot reported FLYWHEEL ENCODER LOST %d time(s): the expansion hub lost power, an element stalled the wheel, or the encoder cable (check the battery first)" % f["fly_encoder_lost"], "fly_encoder_lost")
        if f.get("counter_not_reading_sec", 0) > 1.0:
            add("WARN", "colour", "the element counter was NOT READING for %.1f s: a colour sensor or its cable" % f["counter_not_reading_sec"], "counter_not_reading")
        for i in (1, 2, 3):
            v = m.get("cs%d_empty_shift" % i)
            if v is None:
                continue
            if v >= 0.03:
                add("WARN", "colour", "CS%d reads %.3f off its empty baseline with the track empty (an element is 'seen' at 0.05): re-measure the baselines or clean the sensor" % (i, v), "cs%d_empty_shift" % i)
            elif v >= 0.02:
                add("WATCH", "colour", "CS%d reads %.3f off its empty baseline with the track empty (an element is 'seen' at 0.05)" % (i, v), "cs%d_empty_shift" % i)
        if f.get("salvos", 0) >= 3 and f.get("count_rows", 0) >= 200 and f.get("count_zero_rows", 0) == 0:
            add("WARN", "colour", "the count never went back to 0 after any of the %d salvos: a track sensor kept seeing something (a stale baseline, or the arm or an element stuck in its view)" % f["salvos"], "count_never_zero")
        v = m.get("beam_long_pct")
        if v is not None:
            if v >= 25.0:
                add("WARN", "intake", "%.0f %% of the elements blocked the beam for over 0.3 s (usual: under 5 %%): elements sit in the intake instead of going through" % v, "beam_long_pct")
            elif v >= 10.0:
                add("WATCH", "intake", "%.0f %% of the elements blocked the beam for over 0.3 s (usual: under 5 %%)" % v, "beam_long_pct")
        if f.get("pp_backup"):
            add("WARN", "pinpoint", "the Pinpoint went into BACKUP mode (%d line(s))" % f["pp_backup"], "pp_backup")
        elif f.get("pp_fault_longest_s", 0) >= 0.3:
            add("WATCH", "pinpoint", "a Pinpoint fault lasted %.2f s (backup mode begins at 0.5 s)" % f["pp_fault_longest_s"], "pp_fault_longest")
        if f.get("heading_jumps"):
            add("WATCH", "pinpoint", "%d heading jump(s) of the Pinpoint against the hub, the biggest correction %.0f deg" % (f["heading_jumps"], f.get("heading_adopt_max_deg", 0)), "heading_jumps")
        v = f.get("imu_vs_pp_end_deg")
        if v is not None and abs(v) >= 15 and not f.get("heading_jumps") and meta["run_sec"] >= MIN_RUN_SEC:
            add("WATCH", "pinpoint", "Pinpoint and hub headings were %.0f deg apart at the end" % abs(v), "imu_vs_pp")
        if f.get("pusher_check_lost", 0) >= 2:
            add("WARN", "pusher", "the pusher check could not find the arm %d times: CS4, the arm's zero, or the expansion hub's power" % f["pusher_check_lost"], "pusher_check_lost")
        if f.get("pusher_jammed_for_good"):
            add("WATCH", "pusher", "the pusher stayed jammed %d time(s) (the driver had to reject)" % f["pusher_jammed_for_good"], "pusher_jammed")
        elif f.get("pusher_jams", 0) >= 3:
            add("WATCH", "pusher", "%d pusher jams (each freed by itself)" % f["pusher_jams"], "pusher_jams")
        if f.get("fly_jams", 0) >= 2:
            add("WATCH", "flywheel", "%d flywheel jams (an element wedged in the wheel)" % f["fly_jams"], "fly_jams")
        if f.get("crash"):
            add("WARN", "run", "the opmode crashed: %s" % f["crash"][0], "crash")
        # autos: a drive leg that times out now and did not before
        if kind == "auto":
            name = meta["name"]
            timed = set(f.get("legs_timed_out") or [])
            for leg in dict.fromkeys(f.get("legs") or []):
                h = self.legs.setdefault((name, leg), [])
                hit = 1 if leg in timed else 0
                if len(h) >= 4:
                    before = sum(h[-10:]) / float(len(h[-10:]))
                    last5 = h[-4:] + [hit]
                    if hit and before <= 0.2:
                        add("WATCH", "drive", "the drive leg '%s' timed out (it did in %d of the %d runs of this auto before)" % (leg, sum(h[-10:]), len(h[-10:])), "leg:" + leg)
                    elif hit and sum(last5) >= 3 and (sum(h[:-4]) / float(max(1, len(h[:-4])))) < 0.34 and len(h) >= 8:
                        add("WATCH", "drive", "the drive leg '%s' now times out in %d of the last 5 runs of this auto" % (leg, sum(last5)), "leg:" + leg)
                if meta["run_sec"] >= MIN_RUN_SEC:
                    h.append(hit)
        return out


def fmt(v):
    a = abs(v)
    return "%.0f" % v if a >= 100 else "%.1f" % v if a >= 10 else "%.2f" % v if a >= 0.1 else "%.3f" % v


# ---------------- the cache of extracted runs ----------------
def load_runs(logs, state, verbose=False):
    os.makedirs(state, exist_ok=True)
    cache_path = os.path.join(state, "cache.json")
    cache = {}
    if os.path.exists(cache_path):
        try:
            cache = json.load(open(cache_path))
        except ValueError:
            cache = {}
    changed = False
    runs = []
    for f in sorted(glob.glob(os.path.join(logs, "2???-??-??", "*.log"))):
        b = os.path.basename(f)
        if not (b.endswith("_teleop.log") or b.endswith("_auto.log")):
            continue
        rel = os.path.relpath(f, logs).replace("\\", "/")
        stamp = "%d/%d" % (os.path.getsize(f), EXTRACT_VERSION)
        c = cache.get(rel)
        if c is None or c.get("stamp") != stamp:
            try:
                e = extract(f)
            except Exception as ex:      # one unreadable log must not stop the watch
                if verbose:
                    print("could not read %s: %s" % (rel, ex))
                continue
            e["meta"]["file"] = rel
            c = dict(stamp=stamp, e=e)
            cache[rel] = c
            changed = True
        if c["e"]["meta"]["kind"]:
            runs.append(c["e"])
    if changed:
        json.dump(cache, open(cache_path, "w"))
    runs.sort(key=lambda e: (e["meta"]["opened"] or "", e["meta"]["file"]))
    return runs


def load_json(path, default):
    if os.path.exists(path):
        try:
            return json.load(open(path))
        except ValueError:
            pass
    return default


def verdict(findings):
    lv = [r[0] for r in findings if r[0] in ("WARN", "WATCH")]
    return "WARN" if "WARN" in lv else "WATCH" if "WATCH" in lv else "OK"


def label(e):
    mt = e["meta"]
    return "%s  %s  %s (%.0f s)" % (mt["opened"][:16], mt["file"], mt["name"], mt["run_sec"])


def print_report(e, findings, counted, brief=False):
    v = verdict(findings)
    if brief:
        for lv, group, text, key in findings:
            if lv == "WARN":
                print("HEALTH WARN %s %s: %s" % (e["meta"]["file"], group, text))
        return
    print("%-5s %s" % (v, label(e)))
    for lv, group, text, key in findings:
        print("   %-5s %-8s %s" % (lv, group, text))
    if counted:
        nbad = len([1 for r in findings if r[0] in ("WARN", "WATCH")])
        print("   (%d numbers against their baseline, %d flagged)" % (counted, nbad))
    if e["meta"]["run_sec"] < MIN_RUN_SEC:
        print("   (a short run: judged, not remembered)")


def main():
    ap = argparse.ArgumentParser(description="Robot health watch (prototype)")
    ap.add_argument("paths", nargs="*")
    ap.add_argument("--logs", default=DEFAULT_LOGS)
    ap.add_argument("--state", default=DEFAULT_STATE)
    ap.add_argument("--brief", action="store_true")
    ap.add_argument("--day")
    ap.add_argument("--replay", action="store_true")
    ap.add_argument("--since", default="2026-11-01", help="--replay: count alerts from this day on")
    ap.add_argument("--show")
    ap.add_argument("--kind", default="teleop")
    ap.add_argument("--accept")
    ap.add_argument("--note", default="")
    ap.add_argument("--at", help="--accept: from this hub time on (default: now = after the newest run)")
    a = ap.parse_args()

    accepts_path = os.path.join(a.state, "accepts.json")
    seen_path = os.path.join(a.state, "seen.json")
    accepts = load_json(accepts_path, [])
    runs = load_runs(a.logs, a.state)

    if a.accept:
        if a.accept not in M:
            sys.exit("unknown number '%s'; one of: %s" % (a.accept, ", ".join(sorted(M))))
        since = a.at or (runs[-1]["meta"]["opened"][:-1] + "9" if runs else "2000-01-01 00:00:00")
        accepts.append(dict(metric=a.accept, kind=a.kind, since=since, note=a.note))
        json.dump(accepts, open(accepts_path, "w"), indent=1)
        print("accepted: %s (%s) restarts its baseline with the runs after %s" % (a.accept, a.kind, since))
        return

    w = Watch(accepts)
    results = []
    for e in runs:
        findings, counted = w.judge(e)
        results.append((e, findings, counted))

    if a.show:
        show(a.show, a.kind, runs, accepts)
        return
    if a.replay:
        replay_summary(results, a.since)
        return

    seen = set(load_json(seen_path, []))
    if a.paths:
        want = set(os.path.relpath(os.path.abspath(p), a.logs).replace("\\", "/") for p in a.paths)
        pick = [r for r in results if r[0]["meta"]["file"] in want]
    elif a.day:
        pick = [r for r in results if r[0]["meta"]["opened"].startswith(a.day)]
    else:
        pick = [r for r in results if r[0]["meta"]["file"] not in seen]
        if len(pick) > 40 and not seen:
            print("first use: %d runs read to build the baselines; showing the newest day only" % len(pick))
            day = pick[-1][0]["meta"]["opened"][:10]
            pick = [r for r in pick if r[0]["meta"]["opened"].startswith(day)]
        json.dump(sorted(seen | set(r[0]["meta"]["file"] for r in results)), open(seen_path, "w"))
    if not pick and not a.brief:
        print("no new runs")
    for e, findings, counted in pick:
        print_report(e, findings, counted, a.brief)
    if a.brief and pick:
        nw = sum(1 for r in pick if verdict(r[1]) == "WARN")
        nwatch = sum(len([1 for f in r[1] if f[0] == "WATCH"]) for r in pick)
        print("HEALTH %s: %d new run(s), %d with a WARN, %d WATCH line(s)%s" % ("WARN" if nw else "ok", len(pick), nw, nwatch, " (python health_watch.py --day %s for the detail)" % pick[-1][0]["meta"]["opened"][:10] if nw or nwatch else ""))


def show(name, kind, runs, accepts):
    w = Watch(accepts)
    print("%s (%s): each run's value, the baseline it was judged against, the verdict" % (name, kind))
    for e in runs:
        s = w.series.get((kind, name))
        base = s.base(e["meta"]["opened"]) if s else []
        findings, _ = w.judge(e)
        if e["meta"]["kind"] != kind or name not in e["m"]:
            continue
        lv = [r for r in findings if r[3].split(":")[0] == name]
        print("%s %5.0f s  %8s   usual %8s (n %2d)   %s" % (e["meta"]["opened"][:16], e["meta"]["run_sec"], fmt(e["m"][name]),
                                                          fmt(med(base)) if len(base) >= MIN_BASE else "-", len(base), " / ".join(r[0] for r in lv) or "ok"))


def replay_summary(results, since):
    """How the tool would have behaved had it run after every pull: every WARN episode (a WARN whose key was not a WARN in the run of that kind before it), counts."""
    n_runs = n_warn_runs = n_watch_runs = n_watch_lines = 0
    last_level = {}
    episodes = []
    per_key = {}
    for e, findings, counted in results:
        kind = e["meta"]["kind"]
        keys_now = {}
        for lv, group, text, key in findings:
            if lv in ("WARN", "WATCH"):
                keys_now[(kind, key)] = (lv, group, text)
        if e["meta"]["opened"] >= since:
            n_runs += 1
            v = verdict(findings)
            n_warn_runs += v == "WARN"
            n_watch_runs += v == "WATCH"
            n_watch_lines += len([1 for r in findings if r[0] == "WATCH"])
            for k, (lv, group, text) in keys_now.items():
                per_key.setdefault((k[1], lv), 0)
                per_key[(k[1], lv)] += 1
                if lv == "WARN":
                    if last_level.get(k) not in ("WARN", "OPEN"):
                        episodes.append([e["meta"]["opened"][:16], e["meta"]["file"], kind, k[1], text, 1])
                    else:
                        for ep in reversed(episodes):
                            if ep[2] == kind and ep[3] == k[1]:
                                ep[5] += 1
                                break
        # the level of every key judged in this run, for the episode logic (a key not flagged is OK)
        for k in list(last_level):
            if k[0] == kind and k not in keys_now:
                last_level[k] = "OK"
        for k, (lv, group, text) in keys_now.items():
            last_level[k] = "OPEN" if lv == "WATCH" and last_level.get(k) in ("WARN", "OPEN") else lv
    print("REPLAY from %s: %d runs; %d with a WARN, %d more with only WATCH lines; %.1f WATCH lines per run" % (since, n_runs, n_warn_runs, n_watch_runs, n_watch_lines / float(max(1, n_runs))))
    print("\nWARN episodes (first run of each; 'x N' = that many runs in a row):")
    for t, f, kind, key, text, n in episodes:
        print("  %s %-6s %-20s x%-2d %s" % (t, kind, key, n, text[:110]))
    print("\nflag counts per number (runs):")
    for (k, lv), n in sorted(per_key.items(), key=lambda kv: (-kv[1], kv[0])):
        print("  %-5s %-22s %d" % (lv, k, n))


if __name__ == "__main__":
    main()
