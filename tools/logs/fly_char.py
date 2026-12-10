"""Fit the flywheel model and the energy per element from a Flywheel Characterization log (2026-12-09; specs/tools.md).

    python tools/logs/fly_char.py robot-logs/<day>/<time>_bringup.log      a log of the opmode
    python tools/logs/fly_char.py --selftest                                 a made-up log from a known model: the fit must find it again

The model is first order in the drive volts (power x battery):
    dv/dt = (kV x (Vd - dead) - v) / tau  -  element losses
where v is the wheel speed in ticks/s from the encoder COUNTS and their own read times (column t_rd), not the hub's 20 ticks/s velocity steps.

What it prints:
  1. the STEADY MAP (the opmode's MAP steps): kV and dead volts, and each step's residual;
  2. TAU: the time constant that makes the model follow the measured speed through the MAP and SQUARE stages (all of it, and SQUARE alone: the launch speeds);
  3. COAST: the deceleration with no drive (FLOAT) against speed: friction, a + b x v;
  4. SHOTS: with the power frozen, the model is run from the speed before the sweep; the speed the elements took out is the deficit d = model - measured, and the LOSS RATE
     L = d' + d / tau (an element's loss stays in d and decays with tau, so L is where the energy went). Per shot: the total loss (the integral of L over the sweep and 0.3 s after),
     per element (divided by the count the operator set), as a share of the wheel's energy (2 dv / v), and the VOLT-SECONDS a controller must add to put it back (loss x tau / kV);
  5. PER KIND AND SPEED: the mean and spread per element, and the loss rate against the arm's angle past the HOLD (WHEN the wheel loses speed in the sweep);
  6. LOOP: the time between reads in the busy stages.
"""
import math
import statistics as st
import sys
from collections import defaultdict

W_SEC = 0.04   # the speed is the count difference over about this much time, centred


def read(path):
    cols, rows, events = None, [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            p = line.rstrip("\n").split(",")
            if p[0] == "H":
                cols = p[1:]
            elif p[0] == "S" and cols:
                rows.append(dict(zip(cols, p[1:])))
            elif p[0] == "E" and len(p) > 2:
                events.append((float(p[1]), ",".join(p[2:])))
    out = []
    for r in rows:
        try:
            d = {"t": float(r["t_rd"]), "c": int(r["ticks"]), "p": float(r["power"]), "bat": float(r["bat_v"]),
                 "amps": float(r["fly_amps"]) if r.get("fly_amps") else float("nan"),
                 "arm": float(r["arm_ticks"]), "sdeg": float(r["salvo_deg"]) if r.get("salvo_deg") else float("nan"),
                 "phase": r["phase"], "step": int(r["step"]), "shot": int(r["shot"]), "kind": r["kind"], "n": int(r["n"]),
                 "rd_ms": float(r["rd_ms"]) if r.get("rd_ms") else float("nan"), "hub_v": float(r["hub_v"]) if r.get("hub_v") else float("nan")}
        except (KeyError, ValueError):
            continue
        if out and d["t"] <= out[-1]["t"]:
            continue   # the same read written twice
        out.append(d)
    return out, events


def speeds(rows):
    """Centred count differences over about W_SEC."""
    n = len(rows)
    v = [float("nan")] * n
    j0 = j1 = 0
    for i in range(n):
        t = rows[i]["t"]
        while j0 < i and t - rows[j0 + 1]["t"] >= W_SEC / 2:
            j0 += 1
        j1 = max(j1, i)
        while j1 + 1 < n and rows[j1]["t"] - t < W_SEC / 2:
            j1 += 1
        a, b = rows[j0], rows[j1]
        if b["t"] - a["t"] > 0.005 and b["t"] - a["t"] < 4 * W_SEC:
            v[i] = (b["c"] - a["c"]) / (b["t"] - a["t"])
    return v


def segments(rows, phases):
    """Runs of rows in the given phases with no gap over 0.1 s."""
    segs, cur = [], []
    for i, r in enumerate(rows):
        if r["phase"] in phases and (not cur or r["t"] - rows[cur[-1]]["t"] < 0.1):
            cur.append(i)
        else:
            if len(cur) > 20:
                segs.append(cur)
            cur = [i] if r["phase"] in phases else []
    if len(cur) > 20:
        segs.append(cur)
    return segs


def simulate(rows, v, idx, kv, dead, tau):
    """The model from the measured speed at idx[0], driven by the measured drive volts."""
    m = [v[idx[0]]]
    for a, b in zip(idx, idx[1:]):
        dt = rows[b]["t"] - rows[a]["t"]
        vd = rows[a]["p"] * rows[a]["bat"]
        vinf = kv * (vd - dead) if vd > dead else 0.0
        m.append(vinf + (m[-1] - vinf) * math.exp(-dt / tau))
    return m


def fit_tau(rows, v, segs, kv, dead):
    best = None
    for k in range(5, 400):
        tau = k * 0.01
        err, cnt = 0.0, 0
        for idx in segs:
            good = [i for i in idx if not math.isnan(v[i])]
            if len(good) < 20:
                continue
            m = simulate(rows, v, good, kv, dead, tau)
            for i, mm in zip(good, m):
                err += (mm - v[i]) ** 2
                cnt += 1
        if cnt and (best is None or err / cnt < best[1]):
            best = (tau, err / cnt)
    return best


def linfit(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    k = sxy / sxx
    return k, my - k * mx


def analyse(rows, events, out=print):
    v = speeds(rows)
    # 1. steady map: the last MAP_MEASURE second of each MAP step (from the events) or, failing that, the last 1 s of the step's rows
    pts = []
    by_step = defaultdict(list)
    for i, r in enumerate(rows):
        if r["phase"] == "MAP":
            by_step[r["step"]].append(i)
    for s, idx in sorted(by_step.items()):
        tail = [i for i in idx if rows[i]["t"] >= rows[idx[-1]]["t"] - 1.0 and not math.isnan(v[i])]
        if len(tail) < 5:
            continue
        vd = st.mean(rows[i]["p"] * rows[i]["bat"] for i in tail)
        pts.append((vd, st.mean(v[i] for i in tail), st.mean(rows[i]["amps"] for i in tail) if not any(math.isnan(rows[i]["amps"]) for i in tail) else float("nan")))
    out("1. STEADY MAP (drive volts -> ticks/s, the last second of each step)")
    use = [p for p in pts if p[0] >= 4.0]
    if len(use) < 3:
        out("   too few MAP steps; was part 1 run?")
        return
    kv, b = linfit([p[0] for p in use], [p[1] for p in use])
    dead = -b / kv
    for vd, sp, am in pts:
        out("   %5.2f V  %7.1f ticks/s  %5.2f A   residual %+6.1f" % (vd, sp, am, sp - kv * (vd - dead)))
    out("   speed = %.2f x (volts - %.3f)    [Flywheel seed: 235.2 x (volts - 1.56)]" % (kv, dead))
    # the noise of the count-based speed at a steady speed: what a drop trigger has to see through (ModelFlywheelLaw.SPEED_WINDOW_SEC, DROP_TRIGGER, DROP_CONFIRM)
    for s_, idx in sorted(by_step.items()):
        tail = [i for i in idx if rows[i]["t"] >= rows[idx[-1]]["t"] - 1.0]
        if len(tail) < 30:
            continue
        sp = st.mean(rows[i]["p"] * rows[i]["bat"] for i in tail)
        if kv * (sp - dead) < 1250:
            continue   # the noise near the launch speeds only
        sub = [rows[i] for i in tail]
        for w in (0.03, 0.05, 0.10):
            vals = []
            for k in range(len(sub)):
                j = next((jj for jj in range(k - 1, -1, -1) if sub[k]["t"] - sub[jj]["t"] >= w), None)
                if j is not None:
                    vals.append((sub[k]["c"] - sub[j]["c"]) / (sub[k]["t"] - sub[j]["t"]))
            if len(vals) > 10:
                out("   noise at %.1f V: the speed over %.0f ms has sd %.1f ticks/s " % (sp, 1000 * w, st.pstdev(vals)))
        break

    # 2. tau
    drv = segments(rows, ("MAP", "SQUARE"))
    sq = segments(rows, ("SQUARE",))
    t_all = fit_tau(rows, v, drv, kv, dead)
    t_sq = fit_tau(rows, v, sq, kv, dead) if sq else None
    out("\n2. TIME CONSTANT (first-order model through the driven stages)")
    out("   MAP + SQUARE: tau %.2f s (rms %.1f ticks/s)" % (t_all[0], math.sqrt(t_all[1])))
    if t_sq:
        out("   SQUARE only (the launch speeds): tau %.2f s (rms %.1f ticks/s)" % (t_sq[0], math.sqrt(t_sq[1])))
    tau = t_sq[0] if t_sq else t_all[0]
    out("   => the wheel's response to the drive: %.0f ticks/s per second per extra volt (kV / tau)" % (kv / tau))

    # 3. coast
    out("\n3. COAST (power 0, FLOAT)")
    co = [i for i, r in enumerate(rows) if r["phase"] == "COAST" and r["step"] == 1 and r["p"] == 0.0 and not math.isnan(v[i])]
    if len(co) > 20:
        xs, ys = [], []
        for a, bb in zip(co, co[5:]):
            dt = rows[bb]["t"] - rows[a]["t"]
            if 0.02 < dt < 0.3:
                xs.append((v[a] + v[bb]) / 2)
                ys.append(-(v[bb] - v[a]) / dt)
        if len(xs) > 5:
            k1, k0 = linfit(xs, ys)
            out("   deceleration = %.1f + %.4f x speed ticks/s per s (from %.0f down to %.0f ticks/s; coast time constant at 1400: %.1f s)" % (k0, k1, max(xs), min(xs), 1400 / (k0 + k1 * 1400)))
    else:
        out("   no coast rows")

    # 4. shots
    shots = defaultdict(list)
    for i, r in enumerate(rows):
        if r["phase"] in ("SHOT_SWEEP", "SHOT_AFTER") and r["shot"] > 0:
            shots[r["shot"]].append(i)
    out("\n4. SHOTS (power frozen; loss = the integral of the loss rate over the sweep and 0.3 s after)")
    out("   shot kind n  speed  loss total  per element  energy share  volt-seconds per element")
    summ = defaultdict(list)
    prof = defaultdict(lambda: defaultdict(float))
    jams = {t for t, e in events if e.startswith("CHAR JAM")}
    for s, idx in sorted(shots.items()):
        good = [i for i in idx if not math.isnan(v[i])]
        if len(good) < 20:
            continue
        r0 = rows[good[0]]
        pre = [i for i in range(max(0, good[0] - 60), good[0]) if not math.isnan(v[i]) and rows[good[0]]["t"] - rows[i]["t"] <= 0.3]
        v0 = st.mean(v[i] for i in pre) if pre else v[good[0]]
        m = simulate(rows, v, good, kv, dead, tau)
        m = [mm - m[0] + v0 for mm in m]   # start the model at the mean before the sweep
        d = [mm - v[i] for mm, i in zip(m, good)]
        sweep_end = max((k for k, i in enumerate(good) if rows[i]["phase"] == "SHOT_SWEEP"), default=len(good) - 1)
        t_end = rows[good[sweep_end]]["t"] + 0.3
        total = 0.0
        for k in range(1, len(good)):
            if rows[good[k]]["t"] > t_end:
                break
            dt = rows[good[k]]["t"] - rows[good[k - 1]]["t"]
            L = (d[k] - d[k - 1]) / dt + d[k] / tau
            total += L * dt
            ang = rows[good[k]]["sdeg"]
            if not math.isnan(ang):
                prof[r0["kind"]][int(ang // 10 * 10)] += L * dt
        n = max(1, r0["n"])
        per = total / n
        share = 2 * per / v0
        vs = per * tau / kv
        jam = any(rows[good[0]]["t"] - 1 < t < rows[good[-1]]["t"] + 1 for t in jams)
        out("   %4d  %s  %d  %5.0f  %8.1f  %9.1f  %9.1f %%  %8.3f V s%s" % (s, r0["kind"], n, v0, total, per, 100 * share, vs, "  JAM" if jam else ""))
        if not jam:
            summ[(r0["kind"], int(round(v0 / 100.0) * 100))].append((per, share, vs))

    out("\n5. PER KIND AND SPEED (per element)")
    for (k, sp), lst in sorted(summ.items()):
        pe = [x[0] for x in lst]
        out("   %s at about %4d: %2d shots, loss %.1f ticks/s per element (sd %.1f), %.2f %% of the energy, %.3f V s to put back" % (
            k, sp, len(lst), st.mean(pe), st.pstdev(pe), 100 * st.mean(x[1] for x in lst), st.mean(x[2] for x in lst)))
    for k, pr in prof.items():
        tot = sum(pr.values())
        if tot <= 0:
            continue
        out("   %s: share of the loss by arm angle past the HOLD (10 deg bins): %s" % (k, "  ".join("%d:%.0f%%" % (a, 100 * x / tot) for a, x in sorted(pr.items()) if abs(x / tot) >= 0.02)))

    busy = [rows[i + 1]["t"] - rows[i]["t"] for i in range(len(rows) - 1) if rows[i]["phase"] != "IDLE" and rows[i + 1]["phase"] != "IDLE"]
    if busy:
        busy.sort()
        out("\n6. LOOP: %d reads in the busy stages, %.1f ms between reads (median), 90th %.1f ms" % (len(busy), 1000 * busy[len(busy) // 2], 1000 * busy[9 * len(busy) // 10]))
    rd = sorted(r.get("rd_ms", float("nan")) for r in rows if not math.isnan(r.get("rd_ms", float("nan"))))
    if rd:
        # the read's own time is the uncertainty of t_rd (its midpoint): the model law's drop trigger was designed for about 1 ms (ModelFlywheelLaw.DROP_CONFIRM, DROP_TRIGGER)
        out("   the encoder read took %.2f ms (median), 90th %.2f, 99th %.2f, worst %.2f; t_rd is its midpoint, so the time of a count is known to about half of this (the trigger design assumed about 1 ms)" % (
            rd[len(rd) // 2], rd[9 * len(rd) // 10], rd[99 * len(rd) // 100], rd[-1]))
    pairs = []
    for s_, idx in sorted(by_step.items()):
        tail = [i for i in idx if rows[i]["t"] >= rows[idx[-1]]["t"] - 1.0 and not math.isnan(rows[i].get("hub_v", float("nan"))) and v[i] is not None and not math.isnan(v[i])]
        if len(tail) > 10:
            pairs.append((st.mean(v[i] for i in tail), st.mean(rows[i]["hub_v"] for i in tail), st.pstdev(rows[i]["hub_v"] for i in tail), st.pstdev(v[i] for i in tail),
                          len(set(round(rows[i]["hub_v"]) for i in tail))))
    if pairs:
        out("\n7. HUB VELOCITY against the count-based speed (%.0f ms), the MAP's steady seconds:" % (1000 * W_SEC))
        for a, b, sdh, sdc, distinct in pairs:
            out("   counts %7.1f   hub %7.1f (%+.1f)   sd: hub %.1f, counts %.1f   distinct hub values %d" % (a, b, b - a, sdh, sdc, distinct))


def selftest():
    """A made-up run: kV 240, dead 1.5 V, tau 0.6 s, 8 ms loops with jitter, encoder counts; shots of pollen (loss 45 ticks/s each) at the angles 195/255/315/360."""
    import random
    random.seed(1)
    KV, DEAD, TAU = 240.0, 1.5, 0.6
    rows, t, v, c, bat = [], 0.0, 0.0, 0.0, 12.3

    def push(phase, step, p, shot=0, sdeg=float("nan"), n=1):
        rows.append({"t": t, "c": int(c), "p": p, "bat": bat, "amps": float("nan"), "arm": 0.0, "sdeg": sdeg, "phase": phase, "step": step, "shot": shot, "kind": "P", "n": n,
                     "rd_ms": random.uniform(1.2, 2.6), "hub_v": round(v / 20.0) * 20.0})

    def advance(p, dt, loss=0.0):
        nonlocal v, c, t
        vinf = KV * (p * bat - DEAD) if p * bat > DEAD else 0.0
        v = vinf + (v - vinf) * math.exp(-dt / TAU) - loss
        if p == 0.0:
            v = max(0.0, v - (20 + 0.02 * v) * dt)
        c += v * dt
        t += dt

    for s, volts in enumerate([3, 4, 5, 6, 7, 8, 9, 10, 11]):
        for _ in range(500):
            advance(volts / bat, 0.008 + random.uniform(-0.002, 0.004))
            push("MAP", s, volts / bat)
    center = 1400 / KV + DEAD
    for h in range(9):
        vd = center if h == 0 else center + (1 if h % 2 else -1)
        for _ in range(180):
            advance(vd / bat, 0.008 + random.uniform(-0.002, 0.004))
            push("SQUARE", h, vd / bat)
    for _ in range(400):
        advance(10 / bat, 0.008)
        push("COAST", 0, 10 / bat)
    for _ in range(900):
        advance(0.0, 0.008)
        push("COAST", 1, 0.0)
    for shot, sp in enumerate([1200, 1400, 1600, 1400], 1):
        p = (sp / KV + DEAD) / bat
        for _ in range(500):
            advance(p, 0.008 + random.uniform(-0.002, 0.004))
            push("IDLE", 0, p, shot - 1)
        ang, n = 0.0, 4
        while ang < 400:
            dt = 0.008 + random.uniform(-0.002, 0.004)
            new = ang + 320 * dt
            loss = sum(45.0 for e in (195, 255, 315, 360) if ang < e <= new)
            ang = new
            advance(p, dt, loss)
            push("SHOT_SWEEP", 0, p, shot, ang, n)
        for _ in range(180):
            advance(p, 0.008 + random.uniform(-0.002, 0.004))
            push("SHOT_AFTER", 0, p, shot, float("nan"), n)
    print("SELFTEST: true kV 240, dead 1.5 V, tau 0.60 s, coast 20 + 0.02 v, loss 45 ticks/s per element at 195/255/315/360 deg\n")
    analyse(rows, [])


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) > 1:
        r, e = read(sys.argv[1])
        analyse(r, e)
    else:
        print(__doc__)
