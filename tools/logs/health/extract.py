"""Health numbers of one run log (prototype). Each number is defined so that it means the same thing in every run.

extract(path) -> dict with
  meta    : name, kind (teleop / auto / None), opened, build, run_sec, file
  m       : metric name -> number (only the ones this run could give: enough samples, the column exists)
  facts   : counts and texts for the fixed rules (hub loss, jams, timed-out drive legs ...)
"""
import re
import statistics as st

from logparse import Run, fnum

EXTRACT_VERSION = 4    # raise it when a definition below changes: the cache of health_watch.py is rebuilt
MIN_ROWS = 30          # rows a per-loop number needs before it is trusted
IN_SETTLE_SEC = 0.6    # the intake's start-up current is left out for this long after it turns IN


def q(a, p):
    a = sorted(a)
    if not a:
        return None
    return a[int(round(p * (len(a) - 1)))]


def med(a):
    return st.median(a) if a else None


RX_EMPTY = re.compile(r"COUNTER EMPTY shift ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) \| alpha ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) \| dist ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) \| arm (near CS4|clear)")
RX_BASE = re.compile(r"COUNTER baselines: (.*?) \| presence ON")
RX_BEAM_T = re.compile(r"^BEAM THREAD clear after ([\d.]+) ms")
RX_BEAM_L = re.compile(r"^BEAM BREAK clear after ([\d.]+) ms")
RX_SALVO_START = re.compile(r"^SALVO started: flywheel (\d+) of (\d+) ticks/s")
RX_SALVO_DONE = re.compile(r"^SALVO done: lowest flywheel speed (\d+) ticks/s")
RX_SWEEP = re.compile(r"SALVO cut off by threshold after ([\d.]+) s: travelled (\d+) deg")
RX_PP_REC = re.compile(r"^PINPOINT recovered after ([\d.]+) s")
RX_PP_END = re.compile(r"^PINPOINT HEALTH (?:at the end|last minute).*?hub IMU minus Pinpoint heading ([-+][\d.]+) deg")
RX_ADOPT = re.compile(r"^HEADING ADOPTED .*?\(([-+][\d.]+)\)")
RX_ZERO = re.compile(r"^PUSHER CHECK: zero corrected by ([-+][\d.]+) deg")
RX_PROFILE = re.compile(r"^LOOP PROFILE RUN ([\d.]+) s (\d+) loops")
RX_TIMING = re.compile(r"^AUTO TIMING (drive|aim|launch[^:]*): (.*?)\s+([\d.]+) s\s+\(")
RX_TOTAL = re.compile(r"^AUTO TIMING total ([\d.]+) s")
RX_FLYSTART = re.compile(r"^LAUNCH released: the flywheel is inside the band after ([\d.]+) s")


def kind_of(name):
    if not name:
        return None
    if name.startswith("TeleOp - Competition"):
        return "teleop"
    if name.startswith("Auton - "):
        return "auto"
    return None


def extract(path):
    r = Run(path)
    kind = kind_of(r.name)
    meta = dict(name=r.name, kind=kind, opened=r.opened, build=r.build, run_sec=round(r.run_sec, 1), file=path, header_shift=r.header_shift)
    m, facts = {}, {}
    if kind is None or not r.rows or r.t_start is None:
        return dict(meta=meta, m=m, facts=facts)
    t0 = r.t_start
    rows = []
    for x in r.rows:
        t = fnum(x.get("t"))
        if t is not None and t >= t0:
            x["_t"] = t
            rows.append(x)
    if not rows:
        return dict(meta=meta, m=m, facts=facts)
    ev = [(t, x) for t, x in r.events if t >= t0 - 0.001]
    minutes = max(r.run_sec, 1.0) / 60.0

    # ---------------- battery ----------------
    for t, x in r.events:   # the battery at rest at Start (logged from 2026-12-12 evening)
        if x.startswith("BATTERY AT START "):
            try:
                m["bat_rest_v"] = float(x.split()[3])
            except ValueError:
                pass
            break
    volts = [fnum(x.get("volt")) for x in rows]
    volts = [v for v in volts if v is not None and v > 3.0]
    if len(volts) >= 10:
        m["bat_top_v"] = q(volts, 0.95)            # what the battery reads when little is running: its state of charge
        m["bat_min_v"] = min(volts)
        if len(volts) >= MIN_ROWS:
            m["bat_sag_v"] = q(volts, 0.95) - q(volts, 0.05)   # how far it drops under the run's load: the battery's and the wiring's resistance

    # ---------------- intake ----------------
    last_not_in = t0
    run = []
    for x in rows:
        t = x["_t"]
        if x.get("intake_mode") != "IN":
            last_not_in = t
            continue
        if t - last_not_in < IN_SETTLE_SEC or t - t0 < 1.0:
            continue
        if x.get("beam_blocked") == "1":
            continue
        a = fnum(x.get("intake_amps"))
        if a is not None:
            run.append(a)
    if len(run) >= 20:
        m["intake_run_amps"] = med(run)            # intake running IN, settled, nothing in the beam: what the mechanism itself costs (the median ignores the short peaks of elements)
        if len(run) >= 120:
            m["intake_rise_amps"] = med(run[-40:]) - med(run[:40])   # change inside the run: the last 40 such rows against the first 40

    beam = [float(mm.group(1)) for t, mm in ((t, RX_BEAM_T.match(x)) for t, x in ev) if mm]
    if len(beam) < 5:
        b2 = [float(mm.group(1)) for t, mm in ((t, RX_BEAM_L.match(x)) for t, x in ev) if mm]
        if len(b2) > len(beam):
            beam = b2
    if len(beam) >= 6:
        m["beam_block_ms"] = med(beam)             # how long one element blocks the beam on its way in
        m["beam_long_pct"] = 100.0 * sum(1 for b in beam if b > 300.0) / len(beam)   # blocks that last over 0.3 s: an element that sits in the intake

    # ---------------- flywheel ----------------
    hold_a, hold_eff, hold_err = [], [], []
    for x in rows:
        if x.get("fly_ready") != "true":
            continue
        if x.get("launch", "idle") not in ("idle", ""):
            continue
        if x.get("pusher_state") in ("SALVO",):
            continue
        tgt, vel = fnum(x.get("fly_target")), fnum(x.get("fly_vel"))
        if tgt is None or vel is None or tgt < 1000 or abs(vel - tgt) > 0.06 * tgt:
            continue
        a, p, v = fnum(x.get("fly_amps")), fnum(x.get("fly_power")), fnum(x.get("volt"))
        if a is not None:
            hold_a.append(a)
        if p is not None and v is not None and v > 6:
            hold_eff.append(p * v / tgt * 1000.0)
        hold_err.append(abs(vel - tgt))
    if len(hold_a) >= 100:
        m["fly_hold_amps"] = st.mean(hold_a)       # current to keep the wheel at speed with nothing in it: bearing and belt drag
    if len(hold_eff) >= 100:
        m["fly_hold_effort"] = st.mean(hold_eff)   # volts per 1000 ticks/s to keep the wheel at speed
    if len(hold_err) >= MIN_ROWS:
        m["fly_hold_err"] = st.mean(hold_err)      # how far the speed sits from its target while waiting (ticks/s)

    # spin-up from rest: the first time the wheel is asked for a launch speed while it stands still
    spin_t0 = None
    for x in rows:
        tgt, vel = fnum(x.get("fly_target")), fnum(x.get("fly_vel"))
        if tgt is None or vel is None:
            continue
        if spin_t0 is None:
            if tgt >= 1000:
                if vel < 0.15 * tgt:
                    spin_t0 = (x["_t"], tgt)
                else:
                    break       # already turning: no spin-up to time
        else:
            if vel >= 0.9 * spin_t0[1]:
                m["fly_spinup_s"] = x["_t"] - spin_t0[0]
                break
            if x["_t"] - spin_t0[0] > 6.0:
                m["fly_spinup_s"] = 6.0
                break

    dips, target = [], None
    for t, x in ev:
        mm = RX_SALVO_START.match(x)
        if mm:
            target = float(mm.group(2))
            continue
        mm = RX_SALVO_DONE.match(x)
        if mm and target:
            low = float(mm.group(1))
            if target > 1000:
                dips.append(100.0 * (target - low) / target)
            target = None
    facts["salvos"] = len(dips)
    if len(dips) >= 3:
        m["fly_salvo_dip_pct"] = med(dips)         # how far the wheel falls below its target in a salvo (%)

    # ---------------- pusher ----------------
    sweep_a = [fnum(x.get("pusher_amps")) for x in rows if x.get("pusher_state") == "SALVO"]
    sweep_a = [a for a in sweep_a if a is not None and a > 0.05]
    if len(sweep_a) >= 30:
        m["pusher_sweep_amps"] = med(sweep_a)      # arm current while it sweeps a salvo
    sweeps = []
    for t, x in ev:
        if x.startswith("SALVO done") or x.startswith("LAUNCH SUMMARY"):
            mm = RX_SWEEP.search(x)
            if mm and x.startswith("SALVO done"):
                sec, deg = float(mm.group(1)), float(mm.group(2))
                if sec > 0.2 and deg > 150:
                    sweeps.append(deg / sec)
    if len(sweeps) >= 3:
        m["pusher_sweep_dps"] = med(sweeps)        # average arm speed over a salvo sweep (deg/s)
    facts["pusher_jams"] = sum(1 for t, x in ev if x.startswith("PUSHER JAM:"))
    facts["pusher_jammed_for_good"] = sum(1 for t, x in ev if x.startswith("WARNING Pusher JAMMED"))
    facts["pusher_timeouts"] = sum(1 for t, x in ev if "PID move TIMED OUT" in x)
    facts["pusher_check_lost"] = sum(1 for t, x in ev if x.startswith("PUSHER CHECK LOST"))
    zero = [abs(float(mm.group(1))) for t, mm in ((t, RX_ZERO.match(x)) for t, x in ev) if mm]
    facts["pusher_zero_fix_deg"] = max(zero) if zero else 0.0
    facts["pusher_zero_fixes"] = len(zero)
    facts["fly_jams"] = sum(1 for t, x in ev if x.startswith("FLYWHEEL JAM: the speed"))
    facts["fly_encoder_lost"] = sum(1 for t, x in ev if x.startswith("WARNING FLYWHEEL ENCODER LOST"))

    # ---------------- track colour sensors, at an empty track ----------------
    sh, al, di = [[], [], [], []], [[], [], [], []], [[], [], [], []]
    for t, x in r.events:       # also the lines before the start: the track is as empty there
        mm = RX_EMPTY.search(x)
        if mm:
            g = [float(v) for v in mm.groups()[:12]]
            clear = mm.group(13) == "clear"
            if max(g[0:3]) >= 0.05:
                continue            # a line logged while something was in the track after all (autos: the assumed preload): not an empty reading
            for i in range(4):
                if i == 3 and not clear:
                    continue        # CS4 sees the pusher arm when it rests near: only the 'arm clear' lines count for it
                sh[i].append(g[i])
                al[i].append(g[4 + i])
                di[i].append(g[8 + i])
        b = RX_BASE.search(x)
        if b:
            facts["cs_baselines"] = b.group(1)
    for i in range(4):
        if len(sh[i]) >= 5:
            m["cs%d_empty_shift" % (i + 1)] = med(sh[i])   # colour distance from the stored empty baseline (an element is 'seen' at 0.05)
            m["cs%d_empty_alpha" % (i + 1)] = med(al[i])   # brightness at empty
            m["cs%d_empty_dist" % (i + 1)] = med(di[i])    # distance reading at empty (cm)
    if r.has("count"):
        cz = [x.get("count") for x in rows if x.get("count") not in ("", None)]
        facts["count_rows"] = len(cz)
        facts["count_zero_rows"] = sum(1 for c in cz if c == "0")
    # the counter's 'not reading' warning: how long it stood
    t_on, not_reading = None, 0.0
    for t, x in ev:
        if x.startswith("WARNING ELEMENT COUNTER NOT READING"):
            t_on = t
        elif x.startswith("WARNING cleared: ELEMENT COUNTER NOT READING") and t_on is not None:
            not_reading += t - t_on
            t_on = None
    if t_on is not None and r.t_end is not None:
        not_reading += r.t_end - t_on
    facts["counter_not_reading_sec"] = round(not_reading, 2)

    # ---------------- Pinpoint ----------------
    faults = sum(1 for t, x in ev if x.startswith("PINPOINT fault:"))
    facts["pp_faults"] = faults
    rec = [float(mm.group(1)) for t, mm in ((t, RX_PP_REC.match(x)) for t, x in ev) if mm]
    facts["pp_fault_longest_s"] = max(rec) if rec else 0.0
    facts["pp_backup"] = sum(1 for t, x in ev if "BACKUP MODE" in x.upper() and "if it lasts" not in x and "no backup mode" not in x and not x.startswith("CONFIG"))
    if r.run_sec >= 20:
        m["pp_faults_per_min"] = faults / minutes  # bad reads of the Pinpoint per minute
    jumps = sum(1 for t, x in ev if x.startswith("HEADING JUMP flagged"))
    facts["heading_jumps"] = jumps
    ad = [abs(float(mm.group(1))) for t, mm in ((t, RX_ADOPT.match(x)) for t, x in ev) if mm]
    facts["heading_adopt_max_deg"] = max(ad) if ad else 0.0
    for t, x in ev:
        mm = RX_PP_END.match(x)
        if mm:
            facts["imu_vs_pp_end_deg"] = float(mm.group(1))
    if r.has("pp_hz"):
        hz = [fnum(x.get("pp_hz")) for x in rows]
        hz = [v for v in hz if v is not None and 200 < v < 5000]
        if len(hz) >= MIN_ROWS:
            m["pp_hz"] = med(hz)                   # the Pinpoint's own loop rate

    # ---------------- loop time ----------------
    lp = [fnum(x.get("loop_ms")) for x in rows]
    lp = [v for v in lp if v is not None]
    if len(lp) >= MIN_ROWS:
        m["loop_ms"] = med(lp)
        m["loop_p95_ms"] = q(lp, 0.95)
    for t, x in ev:
        if RX_PROFILE.match(x):
            for part in x.split(" | "):
                w = part.split()
                if len(w) >= 3 and w[0] in ("pose", "mech.counter", "mech.flywheel", "mech.pusher", "mech.intake"):
                    v = fnum(w[1])
                    if v is not None:
                        m["io_" + w[0].replace("mech.", "") + "_ms"] = v   # mean time the loop spends talking to that device: a bad cable shows here
    if r.run_sec >= 20:
        m["slow_loops_per_min"] = sum(1 for t, x in ev if x.startswith("SLOW LOOP")) / minutes

    # ---------------- autos: the drive legs ----------------
    if kind == "auto":
        legs, timed_out, pending_to = [], [], False
        for t, x in ev:
            if x.startswith("DRIVE TIMED OUT"):
                pending_to = True
                continue
            mm = RX_TIMING.match(x)
            if mm and mm.group(1) == "drive":
                leg = re.sub(r"\s*\(.*$", "", mm.group(2)).strip()
                legs.append(leg)
                if pending_to:
                    timed_out.append(leg)
                pending_to = False
            mm = RX_TOTAL.match(x)
            if mm:
                facts["auto_total_s"] = float(mm.group(1))
        facts["legs"] = legs
        facts["legs_timed_out"] = timed_out
        facts["auto_stopped_early"] = any(x.startswith("AUTO stopped before it finished") for t, x in ev)
        waits = [float(mm.group(1)) for t, mm in ((t, RX_FLYSTART.match(x)) for t, x in ev) if mm]
        if waits:
            facts["fly_wait_first_s"] = waits[0]

    law = None
    for t, x in r.events:
        if x.startswith("FLYWHEEL control law:"):
            law = x[len("FLYWHEEL control law:"):].split("|")[0].split("(")[0].strip()
        elif law is None and x.startswith("CONFIG Flywheel ") and "CONTROL_MODE=" in x:
            law = x.split("CONTROL_MODE=")[1].split(",")[0].strip()
    facts["fly_law"] = law
    facts["ended_normally"] = any(x.startswith("RUN ENDED (normal)") or x.startswith("STOPPED by the driver station") for t, x in r.events) or None
    facts["crash"] = [x[:160] for t, x in r.events if x.startswith("CRASH") or "Exception" in x and not x.startswith("CONFIG")][:2]
    return dict(meta=meta, m={k: round(v, 4) for k, v in m.items() if v is not None}, facts=facts)
