"""Compare the flywheel control modes of Model Flywheel Test logs and check the adoption rule (2026-12-09; specs/tools.md, specs/support-opmodes.md 3.5).

    python tools/logs/model_fly_compare.py robot-logs/<day>/<time>_bringup.log [more logs]
    python tools/logs/model_fly_compare.py --selftest        a made-up log of two modes, to check the script

EVERY MODE IS MEASURED THE SAME WAY: the speed at a moment T is the encoder count difference over one fixed window W_SEC (50 ms) centred on T, the counts interpolated in time.
The counts come from the main loop's rows (t_rd, ticks) in the loop modes and from the thread's FT samples in the THREAD modes; the robot's own speed numbers are not used, so a mode
sampled faster does not look worse for seeing deeper dips.

Per mode, and per mode and target:
  MET        each LOADED pollen's speed when the arm reaches its predicted exit less MEAS_PRE_DEG (the loaded ones are the last n of the four windows): median, sd, the share outside +-WINDOW_PCT
  SPREAD     the largest less the smallest met speed in a salvo (points of the target)
  LOWEST     the lowest speed from the start of the sweep to 0.1 s after it
  OVERSHOOT  the highest speed in the 0.6 s after the sweep, above the target
  RECOVERY   from the end of the sweep until the speed holds within BAND_PCT for 0.2 s
  READY      the wait from the press to the start of the salvo (the robot's own number)
  SPIN-UP    from a wheel ON (B) until within BAND_PCT for 0.3 s
  IDLE       between salvos (2 s into the mode, not within 1 s of a salvo): the speed's sd and its mean error
  LOOP       the main loop's work before the padding, and the thread's late share
  SCORED     the operator's count (A per pollen), with a 95 % interval
  JAMS
Then the ADOPTION RULE (specs/support-opmodes.md 3.5) for each mode against SEEDED.
"""
import bisect
import math
import re
import statistics as st
import sys
from collections import defaultdict

W_SEC = 0.05
WINDOW_PCT = 1.8
BAND_PCT = 1.5
MIN_SALVOS = 12

START = re.compile(r"MFT SALVO #(\d+) start: mode (\S+), speed [\d.]+ of (\d+), ready wait ([\d.]+) s")
DONE = re.compile(r"MFT SALVO #(\d+) done: mode (\S+), (\d) pollen, target (\d+),.*?met at the predicted exits - (\d+) deg")
SCORED = re.compile(r"MFT SCORED #(\d+): mode (\S+), (\d+|not entered) of (\d)")
MODE_START = re.compile(r"MFT MODE (\S+) start")
MODE_END = re.compile(r"MFT MODE (\S+) end after .*?main loop mean ([\d.]+) ms, worst ([\d.]+) ms(?: \| thread asked [\d.]+ ms: \d+ periods, mean ([\d.]+) ms, worst ([\d.]+) ms, \d+ late \(over 1.5 x, ([\d.]+) %\))?.*?work before the padding mean ([\d.]+) ms")
EXITS = re.compile(r"four pollen exits ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+)")
JAM = re.compile(r"MFT JAM #(\d+)")


def parse(path):
    cols, rows, events, ft = None, [], [], []
    for line in open(path, encoding="utf-8", errors="replace"):
        p = line.rstrip("\n").split(",")
        if p[0] == "H":
            cols = p[1:]
        elif p[0] == "S" and cols:
            rows.append(dict(zip(cols, p[1:])))
        elif p[0] == "E" and len(p) > 2:
            t, text = float(p[1]), ",".join(p[2:])
            if text.startswith("FT "):
                for smp in text[3:].split(";"):
                    f = smp.split(",")
                    try:
                        ft.append((float(f[0]), int(f[1])))
                    except (ValueError, IndexError):
                        pass
            else:
                events.append((t, text))
    for r in rows:
        r["t"] = float(r["t"])
    return rows, events, ft


class Counts:
    """(time, count) samples of one mode stretch; speed over a centred window."""

    def __init__(self, samples):
        samples = sorted(set(samples))
        self.t = [s[0] for s in samples]
        self.c = [s[1] for s in samples]

    def count_at(self, T):
        i = bisect.bisect_left(self.t, T)
        if i == 0 or i >= len(self.t):
            return None
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > 0.2:
            return None
        return self.c[i - 1] + (self.c[i] - self.c[i - 1]) * (T - t0) / (t1 - t0)

    def speed(self, T):
        a, b = self.count_at(T - W_SEC / 2), self.count_at(T + W_SEC / 2)
        return None if a is None or b is None else (b - a) / W_SEC


def held_in_band(cnt, t0, t1, target, hold):
    """The first time from t0 (to t1) after which the speed stays within BAND_PCT for `hold` s; None if never."""
    since = None
    T = t0
    while T <= t1:
        v = cnt.speed(T)
        if v is not None and abs(v / target - 1) * 100 <= BAND_PCT:
            if since is None:
                since = T
            if T - since >= hold:
                return since - t0
        else:
            since = None
        T += 0.01
    return None


def wilson(k, n):
    if n == 0:
        return (float("nan"), float("nan"))
    p, z = k / n, 1.96
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def analyse(paths_or_logs, out=print):
    R = defaultdict(lambda: defaultdict(list))   # mode -> measure -> values
    RT = defaultdict(lambda: defaultdict(list))  # (mode, target) -> measure -> values
    for item in paths_or_logs:
        rows, events, ft = parse(item) if isinstance(item, str) else item
        end_t = max([r["t"] for r in rows] + [e[0] for e in events] + [0.0])
        exits = None
        for t, e in events:
            m = EXITS.search(e)
            if m:
                exits = [float(x) for x in m.groups()]
        if exits is None:
            exits = [176.0, 234.0, 291.0, 338.0]
        # mode stretches and their counts
        starts = [(t, MODE_START.search(e).group(1)) for t, e in events if MODE_START.search(e)]
        stretches = []
        for i, (t, mode) in enumerate(starts):
            t1 = starts[i + 1][0] if i + 1 < len(starts) else end_t
            if mode.startswith("THREAD"):
                smp = [(a, b) for a, b in ft if t <= a < t1]
            else:
                smp = []
                for r in rows:
                    if t <= r["t"] < t1 and r.get("t_rd"):
                        try:
                            smp.append((float(r["t_rd"]), int(r["ticks"])))
                        except ValueError:
                            pass
            stretches.append((t, t1, mode, Counts(smp)))

        def stretch_at(T):
            for a, b, mode, cnt in stretches:
                if a <= T < b:
                    return mode, cnt
            return None, None

        salvo_start = {int(m.group(1)): (t, m.group(2), float(m.group(3)), float(m.group(4))) for t, e in events for m in [START.search(e)] if m}
        after_spinup = {int(m.group(1)) for t, e in events for m in [START.search(e)] if m and "after a spin-up test" in e}   # their ready wait includes the spin-up: left out of "ready"
        pulses_of = {int(m.group(1)): int(m.group(2)) for t, e in events for m in [re.search(r"MFT SALVO #(\d+) done: .*; pulses (\d+);", e)] if m}
        salvo_done = {int(m.group(1)): (t, m.group(2), int(m.group(3)), float(m.group(4)), float(m.group(5))) for t, e in events for m in [DONE.search(e)] if m}
        jams = {int(m.group(1)) for t, e in events for m in [JAM.search(e)] if m}
        by_salvo = defaultdict(list)
        for r in rows:
            try:
                by_salvo[int(r["salvo"])].append(r)
            except (KeyError, ValueError):
                pass
        busy = []
        for n, (t0, mode, target, ready) in salvo_start.items():
            if n not in salvo_done:
                if n in jams:
                    R[mode]["jams"].append(1)
                continue
            td, _, loaded, target, pre = salvo_done[n]
            busy.append((t0, td + 1.0))
            mode2, cnt = stretch_at(t0)
            if cnt is None:
                continue
            srows = [r for r in by_salvo[n] if t0 - 0.05 <= r["t"] <= td]
            sweep = [r for r in srows if r.get("flow") == "SWEEP"]
            if not sweep:
                continue
            sweep_end = sweep[-1]["t"]
            mets = []
            for k in range(4 - loaded, 4):
                T = next((r["t"] for r in sweep if r.get("salvo_deg") and float(r["salvo_deg"]) >= exits[k] - pre), None)
                v = cnt.speed(T) if T is not None else None
                if v is not None:
                    mets.append(100 * (v / target - 1))
            vs = [cnt.speed(t0 + i * 0.005) for i in range(int((sweep_end + 0.1 - t0) / 0.005))]
            vs = [v for v in vs if v is not None]
            after = [cnt.speed(sweep_end + i * 0.005) for i in range(120)]
            after = [v for v in after if v is not None]
            rec = held_in_band(cnt, sweep_end, sweep_end + 3.0, target, 0.2)
            volts = [float(r["volt"]) for r in srows if r.get("volt")]
            for D in (R[mode], RT[(mode, int(target))]):
                D["met"].extend(mets)
                if len(mets) >= 2:
                    D["spread"].append(max(mets) - min(mets))
                if vs:
                    D["lowest"].append(100 * (min(vs) / target - 1))
                if after:
                    D["overshoot"].append(100 * (max(after) / target - 1))
                if rec is not None:
                    D["recovery"].append(rec)
                if n not in after_spinup:
                    D["ready"].append(ready)
                if n in pulses_of:
                    D["pulses"].append(pulses_of[n])
                D["salvos"].append(loaded)
                if volts:
                    D["volts"].append(st.median(volts))
                    D["met_low_bat" if st.median(volts) < 11.5 else "met_high_bat"].extend(mets)
        # spin-ups
        for t, e in events:
            if e.startswith("MFT WHEEL ON"):
                mode, cnt = stretch_at(t)
                tg = next((float(r["target"]) for r in rows if r["t"] > t and r.get("target") and float(r["target"]) > 0), None)
                if cnt and tg:
                    s = held_in_band(cnt, t, t + 8.0, tg, 0.3)
                    if s is not None:
                        R[mode]["spinup"].append(s)
        # idle steadiness
        for a, b, mode, cnt in stretches:
            errs = []
            T = a + 2.0
            while T < b:
                if not any(x0 - 0.2 <= T <= x1 for x0, x1 in busy):
                    r = rows[min(len(rows) - 1, bisect.bisect_left([x["t"] for x in rows], T))] if rows else None
                    v = cnt.speed(T)
                    if v is not None and r is not None and r.get("flow") == "IDLE" and r.get("target") and float(r["target"]) > 0:
                        errs.append(100 * (v / float(r["target"]) - 1))
                T += 0.02
            if len(errs) > 20:
                R[mode]["idle_sd"].append(st.pstdev(errs))
                R[mode]["idle_mean"].append(st.mean(errs))
        for t, e in events:
            m = MODE_END.search(e)
            if m:
                R[m.group(1)]["work"].append(float(m.group(7)))
                if m.group(6):
                    R[m.group(1)]["late"].append(float(m.group(6)))
            m = SCORED.search(e)
            if m and m.group(3) != "not entered":
                R[m.group(2)]["scored"].append((int(m.group(3)), int(m.group(4))))
            m = JAM.search(e)
            if m:
                mode, _ = stretch_at(t)
                if mode:
                    R[mode]["jams"].append(1)

    def med(v):
        return st.median(v) if v else float("nan")

    def outside(v):
        return 100.0 * sum(1 for x in v if abs(x) > WINDOW_PCT) / len(v) if v else float("nan")

    out("PER MODE (every mode measured from the encoder counts over %.0f ms)" % (1000 * W_SEC))
    out("mode          salvos  met median  met sd  outside +-%.1f%%  spread  lowest  overshoot  recovery  ready  spin-up  idle sd  loop work  thread late  scored" % WINDOW_PCT)
    for mode, D in sorted(R.items()):
        sc = D["scored"]
        k, n = sum(a for a, b in sc), sum(b for a, b in sc)
        lo, hi = wilson(k, n)
        out("%-13s %5d   %+6.2f %%   %5.2f   %6.1f %% of %3d   %5.2f   %+5.1f %%  %+5.1f %%   %5.2f s  %4.2f s  %5.2f s   %5.2f %%  %6.1f ms   %5.1f %%    %s" % (
            mode, len(D["salvos"]), med(D["met"]), st.pstdev(D["met"]) if len(D["met"]) > 1 else float("nan"), outside(D["met"]), len(D["met"]), med(D["spread"]),
            med(D["lowest"]), med(D["overshoot"]), med(D["recovery"]), med(D["ready"]), med(D["spinup"]), med(D["idle_sd"]), med(D["work"]), med(D["late"]),
            "%d of %d (%.0f %%, 95 %% %.0f..%.0f)" % (k, n, 100 * k / n, 100 * lo, 100 * hi) if n else "-") + ("   JAMS %d" % len(D["jams"]) if D["jams"] else ""))
        if D["pulses"]:
            out("%-13s pulses per salvo: mean %.2f, 0 in %d, 1 to 4 in %d, more than 4 in %d (four pollen should give about 4; more = false pulses, see the MFT PULSE lines)" % (
                "", st.mean(D["pulses"]), sum(1 for x in D["pulses"] if x == 0), sum(1 for x in D["pulses"] if 1 <= x <= 4), sum(1 for x in D["pulses"] if x > 4)))
        if D["met_low_bat"]:
            out("              battery under 11.5 V: met median %+.2f %%, outside %.1f %% (%d); 11.5 V and up: %+.2f %%, outside %.1f %% (%d)" % (
                med(D["met_low_bat"]), outside(D["met_low_bat"]), len(D["met_low_bat"]), med(D["met_high_bat"]), outside(D["met_high_bat"]), len(D["met_high_bat"])))
    out("\nPER MODE AND TARGET (met median / outside the window / spread)")
    for (mode, tg), D in sorted(RT.items()):
        out("  %-13s %5d: %3d salvos, met %+.2f %%, outside %.1f %%, spread %.2f" % (mode, tg, len(D["salvos"]), med(D["met"]), outside(D["met"]), med(D["spread"])))

    out("\nADOPTION RULE (each mode against SEEDED; specs/support-opmodes.md 3.5)")
    base = R.get("SEEDED")
    if not base:
        out("  no SEEDED salvos: nothing to compare against")
        return
    for mode, D in sorted(R.items()):
        if mode == "SEEDED":
            continue
        checks = []

        def chk(name, ok, text):
            if "nan" in text:
                out("  %-13s %-4s %-26s %s" % (mode, "----", name, "no data (" + text + ")"))
                return
            checks.append(ok)
            out("  %-13s %-4s %-26s %s" % (mode, "PASS" if ok else "FAIL", name, text))
        n_ok = len(D["salvos"]) >= MIN_SALVOS and len(base["salvos"]) >= MIN_SALVOS
        chk("enough salvos", n_ok, "%d and SEEDED %d (at least %d each)" % (len(D["salvos"]), len(base["salvos"]), MIN_SALVOS))
        chk("fewer outside the window", outside(D["met"]) < outside(base["met"]), "%.1f %% against %.1f %%" % (outside(D["met"]), outside(base["met"])))
        ma = med([abs(x) for x in D["met"]])
        mb = med([abs(x) for x in base["met"]])
        chk("closer to the target", ma < mb, "median |met error| %.2f %% against %.2f %%" % (ma, mb))
        chk("spread no larger", med(D["spread"]) <= med(base["spread"]) + 0.1, "%.2f against %.2f points" % (med(D["spread"]), med(base["spread"])))
        chk("recovery no slower", not (med(D["recovery"]) > 1.1 * med(base["recovery"]) + 0.02), "%.2f against %.2f s" % (med(D["recovery"]), med(base["recovery"])))
        chk("ready wait no longer", not (med(D["ready"]) > 1.1 * med(base["ready"]) + 0.05), "%.2f against %.2f s" % (med(D["ready"]), med(base["ready"])))
        if D["spinup"] and base["spinup"]:
            chk("spin-up no slower", not (med(D["spinup"]) > 1.1 * med(base["spinup"]) + 0.05), "%.2f against %.2f s" % (med(D["spinup"]), med(base["spinup"])))
        chk("steady at idle", med(D["idle_sd"]) <= max(0.5, 1.5 * med(base["idle_sd"])), "sd %.2f %% against %.2f %% (at most 0.5 or 1.5 x)" % (med(D["idle_sd"]), med(base["idle_sd"])))
        chk("no overshoot", med(D["overshoot"]) <= max(WINDOW_PCT, med(base["overshoot"]) + 0.5), "%+.1f %% against %+.1f %%" % (med(D["overshoot"]), med(base["overshoot"])))
        chk("main loop no slower", not (med(D["work"]) > med(base["work"]) + 2.0), "%.1f against %.1f ms of work" % (med(D["work"]), med(base["work"])))
        if D["late"]:
            chk("thread on time", med(D["late"]) < 5.0, "%.1f %% of periods late" % med(D["late"]))
        chk("no more jams", len(D["jams"]) <= len(base["jams"]), "%d against %d" % (len(D["jams"]), len(base["jams"])))
        out("  %-13s => %s (speed and timing; next, a TeleOp practice comparison)" % (mode, "ADOPT CANDIDATE" if all(checks) else "NOT YET"))


def selftest():
    """Two modes on a model wheel: SEEDED (a band law in a 40 ms loop, 1 % sag per pollen) and THREAD10 (pulses, 10 ms). Writes the log lines this script reads."""
    import random
    random.seed(2)
    rows, events, ft = [], [], []
    exits = [176.0, 234.0, 291.0, 338.0]
    events.append((0.0, "MFT SETUP: ... (four pollen exits 176 234 291 338)"))
    t, ticks, v, salvo = 1.0, 0.0, 1400.0, 0
    for cycle in range(14):
        for mode in ("SEEDED", "THREAD10"):
            events.append((t, "MFT MODE %s start" % mode))
            dt = 0.04 if mode == "SEEDED" else 0.01
            t_mode = t
            for phase in ("settle", "salvo", "after"):
                dur = {"settle": 4.5, "salvo": 1.2, "after": 0.6}[phase]
                if phase == "salvo":
                    salvo += 1
                    events.append((t, "MFT SALVO #%d start: mode %s, speed %.1f of 1400, ready wait 0.6%d s (since the mode began 2.5 s), x" % (salvo, mode, v, 4 if mode == "SEEDED" else 1)))
                tt, ang = 0.0, 0.0
                while tt < dur:
                    sag = 0.0
                    if phase == "salvo":
                        new = min(400.0, ang + 340 * dt)
                        for k, e in enumerate(exits):
                            if ang < e + 20 <= new:
                                sag = 14.0 if mode == "SEEDED" else 1.0
                        ang = new
                    target = 1400.0
                    v += -sag + (target - v) * (0.3 if mode == "THREAD10" else 0.12) + random.gauss(0, 3 if mode == "SEEDED" else 2)
                    ticks += v * dt
                    t += dt
                    tt += dt
                    flow = "SWEEP" if phase == "salvo" else ("AFTER" if phase == "after" else "IDLE")
                    r = {"t": t, "volt": "12.1", "t_rd": "%.4f" % (t - 0.002) if mode == "SEEDED" else "", "ticks": "%d" % ticks, "mode": mode, "flow": flow,
                         "salvo": str(salvo), "salvo_deg": "%.1f" % ang if phase == "salvo" else "", "target": "1400"}
                    rows.append(r)
                    if mode == "THREAD10":
                        ft.append((t - 0.002, int(ticks)))
            events.append((t, "MFT SALVO #%d done: mode %s, 4 pollen, target 1400, before 1400 (+0.0 %%), lowest 1350 (-3.6 %%), met at the predicted exits - 25 deg: x; spread 0; pulses %s; ok" % (salvo, mode, "-" if mode == "SEEDED" else str(random.choice([3, 4, 4, 4, 5])))))
            events.append((t + 0.01, "MFT SCORED #%d: mode %s, %d of 4" % (salvo, mode, random.choice([3, 4, 4]) if mode == "SEEDED" else random.choice([4, 4, 4, 3]))))
            events.append((t + 0.02, "MFT MODE %s end after %.1f s, 1 salvos: main loop mean 40.3 ms, worst 61.0 ms%s; work before the padding mean %.1f ms (pad to 40 ms, hub reads)" % (
                mode, t - t_mode, " | thread asked 10.0 ms: 400 periods, mean 10.20 ms, worst 22.0 ms, 3 late (over 1.5 x, 0.8 %); encoder read mean 1.10 ms, worst 4.0 ms" if mode == "THREAD10" else "", 13.0 if mode == "SEEDED" else 14.2)))
    print("SELFTEST: SEEDED sags 1 % per pollen and is noisier; THREAD10 holds the speed; both 14 salvos\n")
    analyse([(rows, events, ft)])


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) > 1:
        analyse(sys.argv[1:])
    else:
        print(__doc__)
