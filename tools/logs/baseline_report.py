"""Baseline report of a robot session, from the run logs (2026-12-07, user: baseline on the robot before the refactor, then compare after each round).

The session this reads is a short run of the opmodes we already have: Pit Check, Track Sensor Position Study, Mixed Salvo Test, the competition TeleOp (load, launch, mixed load, eject, a dash)
and one auto. Nothing on the robot is special for it. Pull the logs (tools/logs/pull-logs.cmd), then:

    python tools/logs/baseline_report.py                          # the newest day's logs under robot-logs/
    python tools/logs/baseline_report.py --day 2026-12-08         # one day
    python tools/logs/baseline_report.py --since "2026-12-08 14:00"   # every log opened from then on (hub clock)
    python tools/logs/baseline_report.py path\to\a.log b.log      # exactly these logs
    python tools/logs/baseline_report.py --save                   # also write robot-logs/baseline/<day>_<commit>.txt and .json (--out DIR for another folder)
    python tools/logs/baseline_report.py --diff old.json new.json # what moved between two saved reports

What it prints: a list of checks, each PASS, FAIL, WARN, INFO (a number to keep) or NOT RUN (that opmode, or that feature, is not in these logs), in sections:
  1 Session            build of each log (clean or not, one commit), how each run ended, a crash
  2 Pit Check          the PASS / FAIL lines and the verdict line of the last run
  3 Position Study     reads per second of each track sensor in the fast reading, the passes' results
  4 Mixed Salvo Test   salvos started and done, the flywheel dip
  5 TeleOp             loop time, slow loops, the TR lines, the Pinpoint's own columns (pp_*), the beam thread, FULL by fit, salvos and the flywheel dip, the pusher check, the warnings, the dashes
  6 Autos              each auto's finish time, drives that timed out, skipped parts, salvos
  7 Built, not run     the items that were built on 2026-12-07 and had not run on the robot: has each one now shown up in a log?

The thresholds are in the constants below. They are FIRST GUESSES from the logs of 2026-12-05 and -06 (a TeleOp loop of 45 ms, a salvo dip of 5 %); the first full session sets the real baseline and the
saved report is what the next sessions are compared with. A WARN or FAIL is a question for the person reading, not a verdict on the code.

--diff compares the numbers of two saved reports (the .json files), marks the ones that moved by more than --tol (default 10 %), says WORSE for the ones where a rise is bad (loop time, dips, time-outs,
corrections), and lists every check whose status changed.
"""
import argparse
import datetime
import glob
import json
import os
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pusher_zero   # the pusher check's line forms, shared with the belt-skip report

# ---- thresholds (first guesses, see the top) ----
LOOP_WARN_MS = 60.0          # TeleOp mean loop time above this is a WARN (45 ms on 2026-12-06)
SLOW_LOOP_WARN_FRACTION = 0.10   # more than this fraction of loops over 80 ms is a WARN
TR_MIN_PER_SEC = 10.0        # TR lines a second in a run that reads the track (about 25 expected)
PP_READY_MIN = 0.99          # fraction of sample rows with the Pinpoint READY
FLY_DIP_WARN = 0.15          # lowest flywheel speed in a salvo below the target by more than this fraction
FAST_RATE_MIN = 12.0         # reads per second per track sensor in the Position Study's fast reading (the usual reading is about 6 each)
AUTO_END_WARN_SEC = 30.0     # an auto whose last timed step ends after this did not finish inside the period
OK, FAIL, WARN, INFO, NOTRUN = "PASS", "FAIL", "WARN", "INFO", "NOT RUN"

LOWER_BETTER = ("loop", "slow", "dip", "notready", "corrections", "timed_out", "lost", "fail", "crash", "warnings", "pp_loop_us")

OPENED = re.compile(r"^# (.*?), opened (\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d)")
BUILD = re.compile(r"^# Build: commit (\w+) \((.*?)\), built .*?, (clean|UNCOMMITTED.*)$")
PROFILE_RUN = re.compile(r"LOOP PROFILE RUN ([\d.]+) s (\d+) loops \| slow 40 60 80: (\d+) (\d+) (\d+) \| loop ([\d.]+) ([\d.]+)")
PROFILE_WIN = re.compile(r"LOOP PROFILE window ([\d.]+) s (\d+) loops \| slow 40 60 80: (\d+) (\d+) (\d+) \| loop ([\d.]+) ([\d.]+)")
SALVO_START = re.compile(r"SALVO started: flywheel ([\d.]+) of ([\d.]+) ticks/s, (\d+) held \((.*?)\)")
SALVO_DONE = re.compile(r"SALVO done: lowest flywheel speed ([\d.]+) ticks/s")
RATE = re.compile(r"CS(\d) ([\d.]+)/s")
INTO_AUTO = re.compile(r"\(\s*([\d.]+) to\s+([\d.]+) s into the auto\)")


class Run:
    def __init__(self, path):
        self.path = path
        self.name = "?"
        self.opened = None
        self.commit = "?"
        self.branch = "?"
        self.dirty = ""
        self.events = []      # (t, text)
        self.header = []
        self.rows = []        # list of lists of strings, aligned with header
        self.ended = False
        self.crashed = False
        self.started = False
        self.prev = ""
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.rstrip("\n")
                if line.startswith("# "):
                    m = OPENED.match(line)
                    if m:
                        self.name = m.group(1)
                        self.opened = datetime.datetime.strptime(m.group(2) + " " + m.group(3), "%Y-%m-%d %H:%M:%S")
                        pm = re.search(r"Previous \w+ run: (.*)$", line)
                        self.prev = pm.group(1) if pm else ""
                    b = BUILD.match(line)
                    if b:
                        self.commit, self.branch = b.group(1), b.group(2)
                        self.dirty = "" if b.group(3) == "clean" else b.group(3)
                elif line.startswith("E,"):
                    p = line.split(",", 2)
                    if len(p) < 3:
                        continue
                    try:
                        t = float(p[1])
                    except ValueError:
                        continue
                    self.events.append((t, p[2]))
                    if p[2].startswith("RUN ENDED"):
                        self.ended = True
                    elif p[2].startswith("CRASH:"):
                        self.crashed = True
                    elif p[2].startswith("RUN STARTED"):
                        self.started = True
                elif line.startswith("H,"):
                    self.header = line.split(",")[1:]
                elif line.startswith("S,") and self.header:
                    parts = line.split(",")[1:]
                    if len(parts) == len(self.header):
                        self.rows.append(parts)
        self.t_end = self.events[-1][0] if self.events else 0.0
        self.t_start = next((t for t, x in self.events if x.startswith("RUN STARTED")), 0.0)

    def label(self):
        return "%s %s" % (os.path.basename(os.path.dirname(self.path)), os.path.basename(self.path)[:6])

    def texts(self, prefix):
        return [(t, x) for t, x in self.events if x.startswith(prefix)]

    def col(self, name):
        if name not in self.header:
            return None
        i = self.header.index(name)
        return [r[i] for r in self.rows]

    def nums(self, name):
        out = []
        for v in self.col(name) or []:
            try:
                out.append(float(v))
            except ValueError:
                pass
        return out


def med(xs):
    return statistics.median(xs) if xs else None


def fmt(x, nd=1):
    return "-" if x is None else ("%.*f" % (nd, x))


class Report:
    def __init__(self):
        self.checks = []     # (section, name, status, detail)
        self.metrics = {}

    def add(self, section, name, status, detail=""):
        self.checks.append((section, name, status, detail))

    def metric(self, name, value):
        if value is not None:
            self.metrics[name] = round(float(value), 3)


def loop_numbers(run):
    """(mean ms, max ms, loops, slow>80) of a run: the whole-run profile line, else the windows."""
    for t, x in run.events:
        m = PROFILE_RUN.search(x)
        if m:
            return float(m.group(6)), float(m.group(7)), int(m.group(2)), int(m.group(5))
    wins = [PROFILE_WIN.search(x) for t, x in run.events]
    wins = [w for w in wins if w]
    if not wins:
        return None
    loops = sum(int(w.group(2)) for w in wins)
    mean = sum(float(w.group(6)) * int(w.group(2)) for w in wins) / max(1, loops)
    return mean, max(float(w.group(7)) for w in wins), loops, sum(int(w.group(5)) for w in wins)


def salvos(run):
    """[(t_start, t_done or None, target, lowest or None, held)] for the plain 'SALVO started: flywheel' lines."""
    out = []
    pend = None
    for t, x in run.events:
        m = SALVO_START.match(x)
        if m:
            if pend:
                out.append(pend)
            pend = [t, None, float(m.group(2)), None, m.group(4)]
            continue
        d = SALVO_DONE.match(x)
        if d and pend:
            pend[1], pend[3] = t, float(d.group(1))
            out.append(pend)
            pend = None
    if pend:
        out.append(pend)
    return out


def salvo_checks(rep, sec, runs, prefix):
    allsv = [s for r in runs for s in salvos(r)]
    mixed = sum(len(r.texts("MIXED SALVO started")) for r in runs)
    mixed_checks(rep, sec, runs, prefix)
    if not allsv:
        rep.add(sec, "plain salvos", NOTRUN if not mixed else INFO, "no 'SALVO started: flywheel' line in these logs" + (" (the mixed salvos above are the launches)" if mixed else ""))
        return
    done = [s for s in allsv if s[1] is not None]
    unfinished = len(allsv) - len(done)
    rep.add(sec, "salvos", FAIL if unfinished else OK, "%d started, %d done%s%s" % (len(allsv), len(done), ", %d never finished" % unfinished if unfinished else "", ", %d of them mixed" % mixed if mixed else ""))
    dips = [(s[2] - s[3]) / s[2] for s in done if s[2] > 0]
    secs = [s[1] - s[0] for s in done]
    if dips:
        worst = max(dips)
        rep.add(sec, "flywheel dip in a salvo", WARN if worst > FLY_DIP_WARN else OK, "median %.1f %%, worst %.1f %% below the target speed (warn over %.0f %%)" % (100 * med(dips), 100 * worst, 100 * FLY_DIP_WARN))
        rep.metric(prefix + "fly_dip_worst_pct", 100 * worst)
        rep.metric(prefix + "fly_dip_median_pct", 100 * med(dips))
    if secs:
        rep.add(sec, "salvo time", INFO, "median %.2f s, longest %.2f s" % (med(secs), max(secs)))
        rep.metric(prefix + "salvo_sec_median", med(secs))
    rep.metric(prefix + "salvos", len(allsv))
    held = {}
    for s in allsv:
        held[s[4]] = held.get(s[4], 0) + 1
    if held:
        rep.add(sec, "loads at the launch (CS1..CS4)", INFO, ", ".join("%s x%d" % (k, v) for k, v in sorted(held.items())))
        unclear = sum(v for k, v in held.items() if "O" in k or "?" in k)
        rep.metric(prefix + "salvos_with_unclear_letter", unclear)


MIXED_DONE = re.compile(r"MIXED SALVO DONE: load (\S+), (\d+) type change\(s\), ([\d.]+) s")
MIXED_EL = re.compile(r"(\d+) ([PN]): met ([\d.]+) \(([+-][\d.]+) of target ([\d.]+)\), dip ([\d.]+)")


def mixed_checks(rep, sec, runs, prefix):
    """The typed-order mixed salvos: started, DONE (load, type changes, seconds), each element's speed met against its type's target and the dip."""
    started = sum(len(r.texts("MIXED SALVO started")) for r in runs)
    done = [MIXED_DONE.search(x) for r in runs for t, x in r.texts("MIXED SALVO DONE")]
    done = [m for m in done if m]
    failed = sum(len(r.texts("MIXED SALVO did not finish")) + len(r.texts("MIXED SALVO refused")) for r in runs)
    if not started:
        return
    rep.add(sec, "mixed salvos", OK if (len(done) == started and not failed) else FAIL, "%d started, %d DONE%s | loads %s | median %.2f s" % (
        started, len(done), ", %d refused or did not finish" % failed if failed else "", ", ".join(sorted(set(m.group(1) for m in done))) or "-", med([float(m.group(3)) for m in done]) or 0))
    els = [MIXED_EL.findall(x) for r in runs for t, x in r.texts("MIXED SALVO elements")]
    miss, dips = [], []
    for e in els:
        for n, typ, met, err, tgt, dip in e:
            miss.append(abs(float(err)) / float(tgt))
            dips.append(float(dip) / float(tgt))
    if miss:
        rep.add(sec, "mixed: speed met per element", WARN if max(miss) > 0.05 else OK, "%d elements, worst %.1f %% from its type's target, median %.1f %%; dip to 50 deg after the exit: median %.1f %%, worst %.1f %% of the target" % (
            len(miss), 100 * max(miss), 100 * med(miss), 100 * med(dips), 100 * max(dips)))
        rep.metric(prefix + "mixed_speed_miss_worst_pct", 100 * max(miss))
        rep.metric(prefix + "mixed_dip_worst_pct", 100 * max(dips))
    rep.metric(prefix + "mixed_started", started)
    rep.metric(prefix + "mixed_done", len(done))
    if done:
        rep.metric(prefix + "mixed_sec_median", med([float(m.group(3)) for m in done]))


def tr_stats(runs):
    """(count, per-sensor counts, s, f or b marked, seconds covered) over the runs' TR lines."""
    n, per, marked, secs = 0, [0, 0, 0, 0], 0, 0.0
    for r in runs:
        c = 0
        for t, x in r.events:
            if x.startswith("TR "):
                p = x.split()
                if len(p) >= 9:
                    c += 1
                    try:
                        per[int(p[1]) - 1] += 1
                    except (ValueError, IndexError):
                        pass
                    if p[-1] in ("s", "f", "b"):
                        marked += 1
        if c:
            n += c
            secs += max(1e-3, r.t_end - r.t_start)
    return n, per, marked, secs


def pp_stats(runs):
    """(rows, status counts, hz median, loop us median, loop us max, notready, updates) over the runs' pp_* columns, or None when no run has them."""
    have = [r for r in runs if "pp_status" in r.header]
    if not have:
        return None
    status, hz, lus, lmax, notready, updates, rows = {}, [], [], [], 0, 0, 0
    for r in have:
        for v in r.col("pp_status") or []:
            if v != "":
                status[v] = status.get(v, 0) + 1
        hz += r.nums("pp_hz")
        lus += r.nums("pp_loop_us")
        lmax += r.nums("pp_loop_us_max")
        notready += int(sum(r.nums("pp_notready")))
        updates += int(sum(r.nums("pp_updates")))
        rows += len(r.rows)
    return rows, status, med(hz), med(lus), (max(lmax) if lmax else None), notready, updates


def section_session(rep, runs):
    sec = "1 Session"
    commits = sorted(set(r.commit for r in runs))
    dirty = sorted(set(re.sub(r"UNCOMMITTED changes: ", "", r.dirty) for r in runs if r.dirty))
    rep.add(sec, "build", WARN if (len(commits) > 1 or dirty) else OK,
            "commit %s%s%s" % (", ".join(commits), "; several builds in one session" if len(commits) > 1 else "", ("; %d UNCOMMITTED build(s), e.g. " % len(dirty) + dirty[0]) if dirty else "; clean"))
    for r in runs:
        li = loop_numbers(r)
        bad = r.crashed or not r.ended
        why = "CRASHED" if r.crashed else ("no RUN ENDED line (stopped hard or power lost)" if not r.ended else "ended normally")
        rep.add(sec, "run " + r.label(), FAIL if bad else OK, "%s, %.0f s%s" % (r.name, r.t_end, (", loop %.1f ms" % li[0]) if li else "") + (" | " + why if bad else ""))
    rep.metric("session.crashes", sum(1 for r in runs if r.crashed))
    rep.metric("session.runs_without_end", sum(1 for r in runs if not r.ended and not r.crashed))


def section_pitcheck(rep, runs):
    sec = "2 Pit Check"
    mine = [r for r in runs if "Pit Check" in r.name]
    if not mine:
        rep.add(sec, "Pit Check", NOTRUN, "no Pit Check log in these logs")
        return
    r = mine[-1]
    fails = [x for t, x in r.events if x.startswith("FAIL ")]
    passes = [x for t, x in r.events if x.startswith("PASS ")]
    verdict = next((x for t, x in r.events if x.startswith("PIT CHECK")), "no verdict line (the run did not finish)")
    rep.add(sec, "verdict (%s)" % r.label(), FAIL if fails else (OK if "PASSED" in verdict else WARN), verdict)
    for x in fails:
        rep.add(sec, "failed item", FAIL, x[:200])
    rep.metric("pitcheck.passed", len(passes))
    rep.metric("pitcheck.failed", len(fails))
    if len(mine) > 1:
        rep.add(sec, "earlier runs", INFO, "%d Pit Check runs in these logs; the last one is judged" % len(mine))


def section_position(rep, runs):
    sec = "3 Position Study"
    mine = [r for r in runs if "Position Study" in r.name]
    if not mine:
        rep.add(sec, "Track Sensor Position Study", NOTRUN, "no Position Study log in these logs")
        return
    rates = [(r, t, x) for r in mine for t, x in r.texts("POSITION RATE")]
    if not rates:
        rep.add(sec, "POSITION RATE lines", FAIL, "the study ran but wrote no POSITION RATE line (an older build?)")
    for r, t, x in rates:
        per = {int(a): float(b) for a, b in RATE.findall(x)}
        fast = "(fast reading)" in x
        low = [k for k, v in per.items() if v < FAST_RATE_MIN]
        status = OK if (fast and not low) else (FAIL if not fast else WARN)
        rep.add(sec, "reads per second, " + x.split(":")[0].replace("POSITION RATE ", ""), status,
                "%s%s | CS1-CS4 %s" % ("fast reading" if fast else "USUAL reading: the fast reading did not switch on", ("; below %.0f/s: CS%s" % (FAST_RATE_MIN, ", CS".join(str(k) for k in low))) if low else "", ", ".join("%.1f" % per.get(i, 0) for i in (1, 2, 3, 4))))
        if per:
            for i in (1, 2, 3, 4):
                if i in per:
                    rep.metric("position.rate_cs%d" % i, per[i])
    results = [x for r in mine for t, x in r.texts("POSITION RESULT")]
    if results:
        ok = [x for x in results if "FACE" in x and "not found" not in x and "missing" not in x]
        rep.add(sec, "pass results", OK if len(ok) == len(results) else WARN, "%d of %d passes placed every sensor" % (len(ok), len(results)) + ("" if not ok else " | last: " + ok[-1][:160]))
        rep.metric("position.passes_complete", len(ok))
    bad_rate = [x for r in mine for t, x in r.texts("SWEEP READING: the colour rate of CS4 could not be set")]
    if bad_rate:
        rep.add(sec, "CS4 colour rate", WARN, bad_rate[0][:200])
    n, per, marked, secs = tr_stats(mine)
    rep.add(sec, "TR lines", OK if n else FAIL, "%d lines (%.0f/s), %d marked s, f or b" % (n, n / secs if secs else 0, marked) if n else "none: the TR lines did not reach the log")


def section_mixed(rep, runs):
    sec = "4 Mixed Salvo Test"
    mine = [r for r in runs if "Mixed Salvo Test" in r.name]
    if not mine:
        rep.add(sec, "Mixed Salvo Test", NOTRUN, "no Mixed Salvo Test log in these logs")
        return
    salvo_checks(rep, sec, mine, "mixedtest.")
    n, per, marked, secs = tr_stats(mine)
    rep.add(sec, "TR lines", OK if n else FAIL, ("%d lines (%.0f/s), %d marked s, f or b" % (n, n / secs if secs else 0, marked)) if n else "none: the TR lines did not reach the log")


def pusher_section(rep, sec, runs, prefix):
    looks, errs, corr, lost, ok, skipped = 0, [], [], 0, 0, 0
    for r in runs:
        for t, x in r.events:
            m = pusher_zero.LOOK.search(x)
            if m:
                looks += 1
                if m.group(3) == "SEES":
                    errs.append(float(m.group(1)) - float(m.group(2)))
                continue
            c = pusher_zero.CORRECTED.search(x)
            if c:
                corr.append(abs(float(c.group(1))))
            elif x.startswith("PUSHER CHECK LOST"):
                lost += 1
            elif x.startswith("PUSHER CHECK OK"):
                ok += 1
            elif x.startswith("PUSHER CHECK skipped"):
                skipped += 1
    if not (looks or corr or lost or ok or skipped):
        rep.add(sec, "pusher check", NOTRUN, "no pusher check line")
        return
    big = [c for c in corr if c >= pusher_zero.CORRECTION_FLAG]
    status = FAIL if lost else (WARN if big else OK)
    rep.add(sec, "pusher check", status, "%d looks, error to expected median %s deg (range %s to %s) | OK %d, corrections %d (%d of %.0f deg or more), LOST %d, skipped %d" % (
        looks, fmt(med(errs)), fmt(min(errs) if errs else None), fmt(max(errs) if errs else None), ok, len(corr), len(big), pusher_zero.CORRECTION_FLAG, lost, skipped))
    rep.metric(prefix + "pusher_look_error_median_deg", med(errs))
    rep.metric(prefix + "pusher_corrections", len(corr))
    rep.metric(prefix + "pusher_lost", lost)


def warnings_line(rep, sec, runs, prefix):
    counts = {}
    for r in runs:
        for t, x in r.events:
            if x.startswith("WARNING") and not x.startswith("WARNING cleared"):
                key = re.sub(r"[\d.]+", "#", x[8:70])
                counts[key] = counts.get(key, 0) + 1
    total = sum(counts.values())
    rep.add(sec, "warnings", INFO, "%d: %s" % (total, "; ".join("%s x%d" % (k, v) for k, v in sorted(counts.items(), key=lambda kv: -kv[1])[:6])) if total else "none")
    rep.metric(prefix + "warnings", total)


def section_teleop(rep, runs):
    sec = "5 TeleOp"
    mine = [r for r in runs if "TeleOp" in r.name]
    if not mine:
        rep.add(sec, "competition TeleOp", NOTRUN, "no TeleOp log in these logs")
        return
    pre = "teleop."
    loops = [loop_numbers(r) for r in mine]
    loops = [l for l in loops if l]
    if loops:
        mean = med([l[0] for l in loops])
        worst = max(l[1] for l in loops)
        n = sum(l[2] for l in loops)
        slow = sum(l[3] for l in loops)
        frac = slow / max(1, n)
        rep.add(sec, "loop time", WARN if mean > LOOP_WARN_MS else INFO, "mean %.1f ms (median of %d runs), worst loop %.0f ms (warn over %.0f ms)" % (mean, len(loops), worst, LOOP_WARN_MS))
        rep.add(sec, "slow loops (over 80 ms)", WARN if frac > SLOW_LOOP_WARN_FRACTION else INFO, "%d of %d loops (%.1f %%)" % (slow, n, 100 * frac))
        rep.metric(pre + "loop_mean_ms", mean)
        rep.metric(pre + "loop_worst_ms", worst)
        rep.metric(pre + "slow_loop_pct", 100 * frac)
    else:
        rep.add(sec, "loop time", WARN, "no LOOP PROFILE line in the logs")
    # TR lines
    n, per, marked, secs = tr_stats(mine)
    if n:
        rate = n / secs if secs else 0
        rep.add(sec, "TR lines", OK if rate >= TR_MIN_PER_SEC else WARN, "%d lines, %.0f/s (want %.0f/s or more); per sensor CS1-CS4 %s; %d marked s (sweep), f (CS4 fast) or b (CS4 burst)" % (n, rate, TR_MIN_PER_SEC, "/".join(str(p) for p in per), marked))
        rep.metric(pre + "tr_per_sec", rate)
    else:
        rep.add(sec, "TR lines", FAIL, "none: the TR lines (Mechanisms.TRACK_READ_LOG) did not reach the log")
    hdr = [t for r in mine for t, x in r.texts("TRACK READ log")]
    rep.add(sec, "TRACK READ log header line", OK if hdr else FAIL, "present" if hdr else "missing")
    # pinpoint
    pp = pp_stats(mine)
    if pp is None:
        rep.add(sec, "pp_* columns", FAIL, "the sample row has no pp_status column: the Pinpoint's own state was not logged")
    else:
        rows, status, hz, lus, lmax, notready, updates = pp
        ready = status.get("READY", 0) / max(1, sum(status.values()))
        rep.add(sec, "Pinpoint status (pp_status)", OK if ready >= PP_READY_MIN else WARN, ", ".join("%s %d" % (k, v) for k, v in sorted(status.items(), key=lambda kv: -kv[1])) + " | READY %.1f %% of %d rows" % (100 * ready, rows))
        rep.add(sec, "Pinpoint own loop", INFO, "rate median %s Hz, loop median %s us, longest %s us | updates that found it not READY: %d of %d" % (fmt(hz, 0), fmt(lus, 0), fmt(lmax, 0), notready, updates))
        rep.metric(pre + "pp_ready_pct", 100 * ready)
        rep.metric(pre + "pp_hz_median", hz)
        rep.metric(pre + "pp_loop_us_median", lus)
        rep.metric(pre + "pp_notready", notready)
    # beam thread and full
    bt = [x for r in mine for t, x in r.texts("BEAM THREAD")]
    on = [x for x in bt if x.startswith("BEAM THREAD on")]
    rep.add(sec, "beam thread", OK if on else (WARN if bt else NOTRUN), (on[0][:150] if on else (bt[0][:150] if bt else "no BEAM THREAD line")))
    bb = sum(len(r.texts("BEAM BREAK blocked")) for r in mine)
    rep.add(sec, "beam break blocked", INFO, "%d times" % bb)
    rep.metric(pre + "beam_blocked", bb)
    fit = [x for r in mine for t, x in r.texts("FULL by fit")]
    conf = sum(len(r.texts("FULL CONFIRMED")) for r in mine)
    rep.add(sec, "FULL by fit", OK if fit else NOTRUN, ("%d lines (%d over), FULL CONFIRMED %d" % (len([x for x in fit if "over" not in x[:14]]), len(fit) - len([x for x in fit if "over" not in x[:14]]), conf)) if fit else "no 'FULL by fit' line (the older 'TRACK FULL BY WIDTH' lines do not count)")
    salvo_checks(rep, sec, mine, pre)
    pusher_section(rep, sec, mine, pre)
    jam = sum(len(r.texts("FLYWHEEL JAM")) + len(r.texts("PUSHER JAM:")) for r in mine)
    ej = sum(len(r.texts("COMMAND eject:")) for r in mine)
    ej_over = sum(len(r.texts("EJECT over")) for r in mine)
    rj = sum(len(r.texts("COMMAND reject started")) for r in mine)
    rj_done = sum(len(r.texts("REJECT done")) for r in mine)
    rep.add(sec, "ejects and rejects", INFO if (ej or rj) else NOTRUN, "eject %d (over %d), reject %d (done %d)" % (ej, ej_over, rj, rj_done) if (ej or rj) else "no eject or reject command in these logs")
    rep.add(sec, "jams", INFO, "%d jam lines (a PUSHER JAM or FLYWHEEL JAM line each)" % jam)
    rep.metric(pre + "jam_lines", jam)
    hd = [x for r in mine for t, x in r.texts("HIVE DASH")]
    pd = [x for r in mine for t, x in r.texts("PARK DASH")]
    arrived = [x for x in hd + pd if "arriv" in x.lower()]
    rep.add(sec, "dashes", INFO if (hd or pd) else NOTRUN, "Hive Dash lines %d, Park Dash lines %d, arrival lines %d" % (len(hd), len(pd), len(arrived)) if (hd or pd) else "no dash in these logs")
    warnings_line(rep, sec, mine, pre)
    sl = sum(len(r.texts("SLOW LOOP")) for r in mine)
    rep.metric(pre + "slow_loop_events", sl)


def section_autos(rep, runs):
    sec = "6 Autos"
    mine = [r for r in runs if r.name.startswith("Auton")]
    if not mine:
        rep.add(sec, "autos", NOTRUN, "no auto log in these logs")
        return
    for r in mine:
        ends = [float(m.group(2)) for t, x in r.events for m in [INTO_AUTO.search(x)] if m]
        end = max(ends) if ends else None
        timed = [x for t, x in r.events if x.startswith("DRIVE TIMED OUT")]
        skip = [x for t, x in r.events if x.startswith("AUTO SKIP")]
        sv = salvos(r)
        done = [s for s in sv if s[1] is not None]
        status = FAIL if (r.crashed or not r.ended) else (WARN if (end and end > AUTO_END_WARN_SEC) or timed or skip else OK)
        rep.add(sec, r.name + " " + r.label(), status, "last timed step ends %s s | drives timed out %d | AUTO SKIP %d | salvos %d of %d done%s" % (fmt(end), len(timed), len(skip), len(done), len(sv), "" if r.ended else " | NO RUN ENDED"))
        key = "auto." + re.sub(r"[^a-z0-9]+", "_", r.name.lower()).strip("_") + "."
        rep.metric(key + "end_sec", end)
        rep.metric(key + "timed_out", len(timed))
        rep.metric(key + "salvos_done", len(done))
        li = loop_numbers(r)
        if li:
            rep.metric(key + "loop_mean_ms", li[0])
        pp = pp_stats([r])
        if pp is None:
            rep.add(sec, "pp_* columns (%s)" % r.label(), FAIL, "no pp_status column in the sample row")
        else:
            rows, status_c, hz, lus, lmax, notready, updates = pp
            ready = status_c.get("READY", 0) / max(1, sum(status_c.values()))
            rep.add(sec, "Pinpoint status (%s)" % r.label(), OK if ready >= PP_READY_MIN else WARN, "READY %.1f %% of %d rows, not-ready updates %d of %d" % (100 * ready, rows, notready, updates))
    pusher_section(rep, sec, mine, "auto.")
    warnings_line(rep, sec, mine, "auto.")


def section_builtnotrun(rep, runs):
    sec = "7 Built, not run"
    tele = [r for r in runs if "TeleOp" in r.name]
    n, per, marked, secs = tr_stats(runs)
    rep.add(sec, "TR lines", OK if n else NOTRUN, "%d lines in these logs" % n if n else "none seen")
    rep.add(sec, "sweep reading (TR lines marked s)", OK if marked else NOTRUN, "%d marked reads (s, f or b)" % marked if marked else "no marked TR line: no sweep ran with the TR log on")
    pos = [x for r in runs for t, x in r.texts("POSITION RATE")]
    rep.add(sec, "Position Study fast reading", OK if any("(fast reading)" in x for x in pos) else (WARN if pos else NOTRUN), "%d POSITION RATE lines" % len(pos) if pos else "the study is not in these logs")
    withpp = [r for r in runs if "pp_status" in r.header]
    rep.add(sec, "pp_* columns", OK if withpp else NOTRUN, "in %d of %d logs" % (len(withpp), len([r for r in runs if r.rows])) if withpp else "in no log")
    fit = [x for r in runs for t, x in r.texts("FULL by fit")]
    rep.add(sec, "FULL_BY_FIT", OK if fit else NOTRUN, "%d lines" % len(fit) if fit else "no 'FULL by fit' line")
    cs4 = [x for r in runs for t, x in r.texts("SWEEP READING: the colour rate of CS4 could not be set")]
    rep.add(sec, "CS4 colour rate in the sweep", WARN if cs4 else INFO, cs4[0][:160] if cs4 else "no complaint logged")
    loops = [loop_numbers(r) for r in tele]
    loops = [l for l in loops if l]
    rep.add(sec, "clock seam (timing still sane)", INFO if loops else NOTRUN, ("TeleOp loop %.1f ms, salvo and pusher timings are in sections 4 and 5" % med([l[0] for l in loops])) if loops else "no TeleOp loop number")


def build(files):
    runs = [Run(f) for f in files]
    runs.sort(key=lambda r: (r.opened or datetime.datetime.min, r.path))
    rep = Report()
    section_session(rep, runs)
    section_pitcheck(rep, runs)
    section_position(rep, runs)
    section_mixed(rep, runs)
    section_teleop(rep, runs)
    section_autos(rep, runs)
    section_builtnotrun(rep, runs)
    return runs, rep


def render(runs, rep, day):
    lines = ["BASELINE REPORT %s: %d logs, commit %s" % (day, len(runs), ", ".join(sorted(set(r.commit for r in runs))) or "?"), ""]
    sec = None
    counts = {}
    for s, name, status, detail in rep.checks:
        counts[status] = counts.get(status, 0) + 1
        if s != sec:
            lines.append("== " + s)
            sec = s
        lines.append("  %-7s %-34s %s" % (status, name[:34], detail))
    lines.append("")
    lines.append("TOTAL: " + ", ".join("%d %s" % (counts[k], k) for k in (OK, FAIL, WARN, INFO, NOTRUN) if k in counts))
    lines.append("NOT RUN means the opmode or feature is not in these logs: a gap in the session, not a failure.")
    return "\n".join(lines)


def pick_files(args):
    if args.logs:
        return args.logs, os.path.basename(os.path.dirname(os.path.abspath(args.logs[0])))
    days = sorted(d for d in os.listdir(args.root) if re.match(r"\d{4}-\d\d-\d\d$", d) and os.path.isdir(os.path.join(args.root, d)))
    files = []
    if args.since:
        t0 = datetime.datetime.strptime(args.since if " " in args.since else args.since + " 00:00", "%Y-%m-%d %H:%M")
        for d in days:
            if d >= args.since[:10]:
                for f in glob.glob(os.path.join(args.root, d, "*.log")):
                    r = Run(f)
                    if r.opened and r.opened >= t0:
                        files.append(f)
        return sorted(files), "since " + args.since.replace(" ", "_").replace(":", "")
    day = args.day or (days[-1] if days else None)
    if not day:
        return [], "none"
    return sorted(glob.glob(os.path.join(args.root, day, "*.log"))), day


def diff(a_path, b_path, tol):
    a, b = json.load(open(a_path)), json.load(open(b_path))
    print("DIFF: %s (%s) -> %s (%s), marking changes over %.0f %%" % (a.get("day"), a.get("commit"), b.get("day"), b.get("commit"), 100 * tol))
    keys = sorted(set(a["metrics"]) | set(b["metrics"]))
    print("\n%-40s %12s %12s  change" % ("number", "old", "new"))
    for k in keys:
        x, y = a["metrics"].get(k), b["metrics"].get(k)
        if x is None or y is None:
            print("%-40s %12s %12s  %s" % (k, "-" if x is None else x, "-" if y is None else y, "only in the " + ("new" if x is None else "old") + " report"))
            continue
        base = max(abs(x), 1e-9)
        rel = (y - x) / base if abs(x) > 1e-9 else (0.0 if y == x else 1.0)
        moved = abs(rel) > tol and abs(y - x) > 0.05
        worse = moved and any(w in k for w in LOWER_BETTER) and y > x
        print("%-40s %12s %12s  %s" % (k, x, y, ("%+.0f %% %s" % (100 * rel, "WORSE" if worse else "moved")) if moved else "same"))
    old = {(s, n): st for s, n, st, d in a["checks"]}
    new = {(s, n): st for s, n, st, d in b["checks"]}
    print("\nchecks whose status changed:")
    any_change = False
    for key in sorted(set(old) | set(new)):
        if old.get(key) != new.get(key) and not (key[1].startswith("run ") or key[0].startswith("6") and key[1].startswith("Auton")):
            print("  %-22s %-36s %s -> %s" % (key[0], key[1][:36], old.get(key, "(absent)"), new.get(key, "(absent)")))
            any_change = True
    if not any_change:
        print("  none")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--root", default="robot-logs")
    ap.add_argument("--day")
    ap.add_argument("--since", help='"YYYY-MM-DD" or "YYYY-MM-DD HH:MM" (hub clock)')
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--diff", nargs=2, metavar=("OLD_JSON", "NEW_JSON"))
    ap.add_argument("--tol", type=float, default=0.10)
    args = ap.parse_args()
    if args.diff:
        diff(args.diff[0], args.diff[1], args.tol)
        return
    files, day = pick_files(args)
    if not files:
        print("no logs found (looked under %s)" % args.root)
        sys.exit(1)
    runs, rep = build(files)
    text = render(runs, rep, day)
    print(text)
    if args.save:
        out = args.out or os.path.join(args.root, "baseline")
        os.makedirs(out, exist_ok=True)
        commit = sorted(set(r.commit for r in runs))[0] if runs else "x"
        stem = os.path.join(out, "%s_%s" % (day, commit))
        with open(stem + ".txt", "w", encoding="utf-8") as f:
            f.write(text + "\n")
        with open(stem + ".json", "w", encoding="utf-8") as f:
            json.dump({"day": day, "commit": commit, "metrics": rep.metrics, "checks": rep.checks}, f, indent=1)
        print("\nsaved %s.txt and %s.json" % (stem, stem))


if __name__ == "__main__":
    main()
