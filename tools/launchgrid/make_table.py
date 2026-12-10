"""Builds TeamCode/.../drive/LaunchGridData.java (the 2-D launch grid: flywheel speed and aim residual per launching spot) from the Launch Grid Tuner CSVs.

    python tools/launchgrid/make_table.py            # writes the generated source and prints the leave-one-out check
    python tools/launchgrid/make_table.py --out FILE  # writes the source to FILE instead (a trial: the robot's LaunchGridData.java is not touched)

Input: the CSVs the Launch Grid Tuner runs were tabulated into (tools/launchgrid/data/*_BLUE_REAR_*.csv, made by log_to_csv.py from the runs' GRID POINT log lines; read in name order and a
later file REPLACES an earlier one's row for the same spot number, so a retest corrects the first run; spot numbers 101 and up are extra spots and are added as they are; a spot MARKED by hand in the tuner is numbered 201, 202, ... in its run and log_to_csv.py renumbers it
from its position to 100000 + ..., also 101 or more, so a marked spot of one run never replaces another run's: see log_to_csv.py spot_number and LaunchGridTuner.MARK_NUMBER_BASE). The
spot is where the robot ACTUALLY stood (pose_x, pose_y, pose_heading_deg at the moment the operator accepted it), not the lattice point it was sent to.

For each spot the table holds: x, y, the flywheel speed (ticks/s), the aim RESIDUAL (deg: the heading flown minus the bearing from the robot to the cell's center; it
contains the launcher offset and whatever the aim needed besides, so the runtime aim is bearing + residual and does not depend on TargetLock's constants) and the status
(1 = a shot works, 0 = no shot possible). The triangulation (Delaunay) is stored too, so the robot code needs no triangulation.

Spots dropped as not evidence: a GOOD spot where no salvo was fired (unverified) and a NO SHOT spot where no salvo was fired out in the wall column (the robot was stopped
short of it there, not tested). A NO SHOT spot at the hive side where no salvo was fired stays (the operator judged it).

ESTIMATES (2026-11-13): the launching spots the Launch Grid Tuner would visit (tools/launchgrid/data/lattice_<CELL>.csv, from DumpLattice.java) that nobody measured (the spots in the
wall columns the robot could not reach or that were not tested, the corners) get an ESTIMATE from the nearest measured good spots: a distance-weighted local plane through the 6
nearest (value = a + b dx + c dy, Gaussian weights of 16 in), clamped to the range of those neighbors plus a margin. They are marked estimated in the data, so the grid covers the
launching region up to the walls and the robot never falls back to the formula.

SEED for the pre-angle-change speeds (2026-12-05, user: "seed the other unmeasured values so they are closer to our expected final"): the robot's launch angle changed on 2026-12-04, so every
speed measured before ANGLE_CHANGE_DATE is low. Where a spot has been re-measured (a newer file replaces an older row) the pair gives that spot's speed shift (new - old); a straight line
of the shift against the distance to the cell is fitted through the pairs (flat mean with fewer than 3 pairs), kept between 0 and the largest shift seen, and added to every spot that
still holds only an OLD speed (both cells: the angle is the robot's). Those spots are marked estimated in the data (a seed, replaced as the tuner re-measures them). Aim residuals are not shifted
(the six re-measured aims did not move together). Nothing is deleted: the old CSVs stay in the data folder.

THE OTHER BLUE HIVE CELL (BLUE_AUDIENCE), AUDIENCE_MIRROR (2026-12-07, the user, the chosen default): the cell is the MIRROR of the rear cell about X = 0 (x -> -x), made from the rear
data at the present angle, and the same BALL PATH is kept: the flown launch line (the launcher sits TargetLock.LAUNCHER_OFFSET_LEFT_IN to the left of the pose point) crosses the
opening face at some y; the mirrored robot aims its launcher line at that point of the mirrored face. The speed (a function of distance) is kept. The table is flagged seeded
(BLUE_AUDIENCE_SEEDED true). The audience CSVs from before the angle change (ANGLE_CHANGE_DATE, 2026-12-04) are at the old angle and are NOT used; an audience CSV from after it (for example
the one verification spot 23 at Solo's launch spot) replaces the mirrored spots within MIRROR_REPLACE_IN (8 in) of its spots and prints a MIRROR CHECK line with how far the mirror was from it.
With AUDIENCE_MIRROR False the cell is made from its own CSVs again (the 2026-11-18 state, BLUE_AUDIENCE_SEEDED false). The mirror had not been written into the robot's table on 2026-12-07:
regenerate after the next robot runs, then run tools/launchgrid/run-check.cmd and spot-audit.cmd.
"""
import csv
import math
import os
import sys

import numpy as np
from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator
from scipy.spatial import Delaunay

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
DATA_DIR = os.path.join(ROOT, "tools", "launchgrid", "data")
OUT = os.path.join(ROOT, "TeamCode", "src", "main", "java", "org", "firstinspires", "ftc", "teamcode", "drive", "LaunchGridData.java")

LAUNCHER_OFFSET_LEFT_IN = -2.5   # TargetLock.LAUNCHER_OFFSET_LEFT_IN
CELLS = {"BLUE_REAR": (-21.5, 12.75), "BLUE_AUDIENCE": (21.5, 12.75)}


def norm_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# Spots the user ruled NO SHOT without firing (kept as no shot even in the wall column where an untested no shot is otherwise dropped): BLUE_REAR 10 (2026-12-05, "definitely a no shot").
USER_NO_SHOT = {"BLUE_REAR": {10}, "BLUE_AUDIENCE": set()}
# Spots the user says CAN be shot from although the data holds an old no-shot row (2026-12-05: BLUE_REAR 16): the row is dropped, so the spot is ESTIMATED from the good neighbours until it is measured.
USER_SHOOTABLE = {"BLUE_REAR": {16}, "BLUE_AUDIENCE": set()}
ANGLE_CHANGE_DATE = "2026-12-04"   # data files named before this date were measured at the old launch angle
# (2026-12-08 late, user) The launch angle was changed again (by hand, no setting changed) between the tuner runs of 2026-12-08 22:49 and 23:23 (hub clock). A data file whose name (date and time,
# 2026-12-08_BLUE_REAR_232324.csv -> "2026-12-08_232324") sorts before this key was measured at an OLD angle: its speeds are SEEDED with the shift the re-measured spots give, and it is marked estimated.
ANGLE_CHANGE_AT = "2026-12-08_232000"
# A new-angle spot is paired with the nearest old-angle GOOD spot within this many inches when they do not share a number (the old speed is moved along the old spots' speed-vs-distance line to the new
# spot's distance); an old-angle row within REPLACE_NEAR_IN of a new-angle row is dropped (the new measurement stands there: a no shot at the old angle can be a shot at the new one).
PAIR_RADIUS_IN = 6.0
REPLACE_NEAR_IN = 6.0
AIM_PAIRS = []                      # (distance, new residual - old residual) of the pairs, reported (the aims are not shifted)
# (2026-12-07, user) The blue audience cell is the MIRROR of the blue rear cell: no far-cell sweep is run. True: the audience table is seed_mirror of the rear table made from the data at the present
# angle; audience CSVs from before ANGLE_CHANGE_DATE are not used (they are the old angle's); an audience CSV from after it (for example one verification spot at Solo's launch spot) REPLACES the
# mirrored spots within MIRROR_REPLACE_IN of its spots and prints how far the mirror was from it (MIRROR CHECK). False: the audience cell is made from its own CSVs as before.
AUDIENCE_MIRROR = True    # 2026-12-09 late (the audience retune run of 23:38, 10 spots): the rear mirror with the measured audience spots replacing it within MIRROR_REPLACE_IN; the 10 alone have no no-shot spot and leave the x = 36 column extrapolated (MIRROR CHECK: speeds within 16 ticks/s at 8 of 10, aims within 3.2 deg). Was False (2026-12-08 late: measured on its own)
# (2026-12-08 late, user: back to the 2-D map, RETUNED with the Launch Grid Tuner's free mode) Only the CSVs named on or after this date are read; the older ones stay in the data folder unused.
# "" reads every file again (the state before the retune).
RETUNE_FROM = "2026-12-08"
MIRROR_REPLACE_IN = 8.0
PAIRS = []                          # (distance to the cell, new speed - old speed) of each spot re-measured after the angle change
FILE_DATES = {}                     # cell name -> the dates (from the file names) of the CSVs read for it, in name order


def file_key(path):
    """"2026-12-08_232324" from .../2026-12-08_BLUE_REAR_232324.csv (the date and the run's time; a name with no time gives just the date)."""
    base = os.path.splitext(os.path.basename(path))[0]
    tail = base.split("_")[-1]
    return base[:10] + ("_" + tail if tail.isdigit() and len(tail) == 6 else "")


BANG_STEP, BANG_ABOVE_FLOOR = 20.0, 21.5   # LaunchLaw.BANG_STEP / BANG_ABOVE_FLOOR: keep the same


def bang_to_true(speed):
    """LaunchLaw.bangToTrue: the true wheel speed the bang-bang held for this setpoint (the step below it plus BANG_ABOVE_FLOOR), rounded to a whole tick/s."""
    return int(math.floor(math.floor(speed / BANG_STEP) * BANG_STEP + BANG_ABOVE_FLOOR + 0.5))


def table_law():
    """The law the generated table is in (2026-12-10, LaunchLaw): SEEDED_V2 (true speeds) when any CSV row was tuned under it, the bang-bang rows then converted; else BANG_BANG (setpoints, as tuned)."""
    import glob
    for path in glob.glob(os.path.join(DATA_DIR, "*.csv")):
        with open(path, newline="") as fh:
            for r in csv.DictReader(fh):
                if (r.get("law") or "BANG_BANG") == "SEEDED_V2":
                    return "SEEDED_V2"
    return "BANG_BANG"


TABLE_LAW = None


def load(cell_name="BLUE_REAR"):
    global TABLE_LAW
    if TABLE_LAW is None:
        TABLE_LAW = table_law()
        print("table law: %s%s" % (TABLE_LAW, " (bang-bang rows converted to true speeds)" if TABLE_LAW == "SEEDED_V2" else ""))
    import glob
    by_spot = {}
    old_speed = {}
    pairs = {}
    files = sorted(glob.glob(os.path.join(DATA_DIR, "*_%s_*.csv" % cell_name)))
    if RETUNE_FROM:
        skipped = [f for f in files if os.path.basename(f)[:10] < RETUNE_FROM]
        files = [f for f in files if os.path.basename(f)[:10] >= RETUNE_FROM]
        if skipped:
            print("RETUNE_FROM %s: %d older %s files not used" % (RETUNE_FROM, len(skipped), cell_name))
    for path in files:
        new_file = file_key(path) >= ANGLE_CHANGE_AT
        with open(path, newline="") as fh:
            for r in csv.DictReader(fh):
                if TABLE_LAW == "SEEDED_V2" and (r.get("law") or "BANG_BANG") != "SEEDED_V2":
                    for col in ("speed_ticks_s", "nectar_speed_ticks_s"):
                        if (r.get(col) or "").strip():
                            r[col] = str(bang_to_true(float(r[col])))
                n = int(r["spot"])
                if new_file and r["status"] == "GOOD" and n in old_speed:
                    pairs[n] = (float(r["distance_in"]), int(r["speed_ticks_s"]) - old_speed[n])      # the last GOOD row of the spot in the new files
                if not new_file and r["status"] == "GOOD":
                    old_speed[n] = int(r["speed_ticks_s"])
                r["_new"] = new_file
                prev = by_spot.get(n)
                if (r["status"] == "GOOD" and int(r["salvos_fired"]) == 0 and prev is not None and prev["status"] == "GOOD"
                        and int(prev["salvos_fired"]) > 0):
                    continue            # 2026-12-09: a revisit that fired only nectar (no pollen salvo) keeps the earlier verified pollen row
                by_spot[n] = r          # a later file replaces an earlier one's row
    FILE_DATES[cell_name] = [os.path.basename(f)[:10] for f in files]
    print("%s data files: " % cell_name + (", ".join(os.path.basename(f) for f in files) or "none"))
    PAIRS.extend(pairs.values())
    spots = []
    dropped = []
    if True:
        for n in sorted(by_spot):
            r = by_spot[n]
            x, y, h = float(r["pose_x"]), float(r["pose_y"]), float(r["pose_heading_deg"])
            salvos = int(r["salvos_fired"])
            good = r["status"] == "GOOD"
            if not good and n in USER_SHOOTABLE.get(cell_name, set()):
                dropped.append((n, "an old NO SHOT row that the user says can be shot from: estimated instead"))
                continue
            if good and salvos == 0:
                dropped.append((n, "GOOD but no salvo was fired (unverified)"))
                continue
            if not good and salvos == 0 and abs(x) > 50.0 and n not in USER_NO_SHOT.get(cell_name, set()):
                dropped.append((n, "NO SHOT with no salvo fired in the wall column (the robot was stopped short, not tested)"))
                continue
            spots.append(dict(n=n, x=x, y=y, heading=h, good=good, speed=int(r["speed_ticks_s"]) if good else None, old=not r["_new"], dist=float(r["distance_in"])))
    # pairs by place (2026-12-08 late): marked spots are numbered by their rounded position, so a re-measurement a few inches away has a number of its own
    cell = CELLS[cell_name]
    olds = [s for s in spots if s["old"]]
    news = [s for s in spots if not s["old"]]
    og = [s for s in olds if s["good"]]
    slope = float(np.polyfit([s["dist"] for s in og], [s["speed"] for s in og], 1)[0]) if len(og) >= 2 and np.ptp([s["dist"] for s in og]) > 1.0 else 0.0
    for nw in news:
        if not nw["good"]:
            continue
        cand = [o for o in og if math.hypot(o["x"] - nw["x"], o["y"] - nw["y"]) <= PAIR_RADIUS_IN]
        if nw["n"] in old_speed and nw["n"] in pairs:
            o = None
        elif cand:
            o = min(cand, key=lambda o: math.hypot(o["x"] - nw["x"], o["y"] - nw["y"]))
            adj = o["speed"] + slope * (nw["dist"] - o["dist"])
            PAIRS.append((nw["dist"], nw["speed"] - adj))
            print("PAIR %s new spot %d (%.1f, %.1f) %d ticks/s with old spot %d (%.1f, %.1f) %d, %.1f in away (moved to %.1f in: %.0f): shift %+.0f" % (
                cell_name, nw["n"], nw["x"], nw["y"], nw["speed"], o["n"], o["x"], o["y"], o["speed"], math.hypot(o["x"] - nw["x"], o["y"] - nw["y"]), nw["dist"], adj, nw["speed"] - adj))
        else:
            continue
        if o is not None:
            AIM_PAIRS.append((nw["dist"], norm_deg(residual(nw["x"], nw["y"], nw["heading"], cell) - residual(o["x"], o["y"], o["heading"], cell))))
    keep = []
    for s in spots:
        near = [nw for nw in news if math.hypot(nw["x"] - s["x"], nw["y"] - s["y"]) <= REPLACE_NEAR_IN]
        if s["old"] and near:
            dropped.append((s["n"], "an old-angle %s row %.1f in from new-angle spot %d, which replaces it" % ("GOOD" if s["good"] else "NO SHOT", min(math.hypot(nw["x"] - s["x"], nw["y"] - s["y"]) for nw in near), near[0]["n"])))
            continue
        keep.append(s)
    return keep, dropped


def seed_shift_model():
    """shift(distance): a straight line through the (distance, shift) pairs of the re-measured spots, kept between 0 and the largest shift seen; flat mean with fewer than 3 pairs; 0 with none."""
    pairs = sorted(set(PAIRS))
    if not pairs:
        return lambda d: 0.0, "no re-measured spots: no seed shift"
    ds = np.array([p[0] for p in pairs]); ss = np.array([p[1] for p in pairs], float)
    # kept between 0 and the furthest shift seen on its side (2026-12-08 late: the shift can be negative, the angle change of that night lowered the speeds; it was clamped to 0 and up before)
    lo, hi = min(0.0, float(ss.min())), max(0.0, float(ss.max()))
    if len(pairs) < 3 or np.ptp(ds) < 1.0:
        m = float(ss.mean())
        return (lambda d: max(lo, min(hi, m))), "shift %+.0f ticks/s flat (mean of %d pairs)" % (m, len(pairs))
    b, a = np.polyfit(ds, ss, 1)
    return (lambda d: max(lo, min(hi, a + b * d))), "shift = %+.1f %+.2f x distance(in), kept between %+.0f and %+.0f, fitted on %d re-measured spots (%s)" % (a, b, lo, hi, len(pairs),
                                                                                                                      ", ".join("%.0f in %+d" % p for p in pairs))


def apply_seed(spots, cell, shift, label):
    """Adds the seed shift to every GOOD spot that still holds only an old speed, and marks it estimated."""
    n = 0
    for s in spots:
        if s["good"] and s.get("old"):
            s["speed"] = int(round(s["speed"] + shift(math.hypot(s["x"] - cell[0], s["y"] - cell[1]))))
            s["est"] = True
            n += 1
    print("%s: %d old-angle speeds seeded" % (label, n))


def residual(x, y, heading_deg, cell):
    bearing = math.degrees(math.atan2(cell[1] - y, cell[0] - x))
    return norm_deg(heading_deg - bearing)


def seed_mirror(spots, src_cell, dst_cell):
    """The same spots mirrored about X = 0, aiming the launcher line at the mirrored crossing of the opening face."""
    out = []
    for s in spots:
        mx = -s["x"]
        if not s["good"]:
            out.append(dict(n=s["n"], x=mx, y=s["y"], good=False, speed=None, resid=None, mirror=True))
            continue
        h = math.radians(s["heading"])
        ox = s["x"] + LAUNCHER_OFFSET_LEFT_IN * (-math.sin(h))
        oy = s["y"] + LAUNCHER_OFFSET_LEFT_IN * math.cos(h)
        face_y = oy + (src_cell[0] - ox) * math.tan(h)          # where the flown launch line crosses the opening face
        tx, ty = dst_cell[0], face_y                              # the mirrored crossing point
        dx, dy = tx - mx, ty - s["y"]
        dist = math.hypot(dx, dy)
        par = math.asin(max(-0.9, min(0.9, LAUNCHER_OFFSET_LEFT_IN / dist)))
        h2 = math.degrees(math.atan2(dy, dx) - par)
        out.append(dict(n=s["n"], x=mx, y=s["y"], good=True, speed=s["speed"], resid=residual(mx, s["y"], h2, dst_cell), mirror=True, est=bool(s.get("est"))))
    return out


def local_plane(pts, vals_list, at, k=6, sigma=16.0, margins=None):
    """Weighted local linear fit through the k nearest points, evaluated at `at`; each value list is clamped to the range of the neighbors plus its margin."""
    d = np.hypot(pts[:, 0] - at[0], pts[:, 1] - at[1])
    idx = np.argsort(d)[:k]
    w = np.exp(-(d[idx] / sigma) ** 2) + 1e-3
    A = np.column_stack([np.ones(len(idx)), pts[idx, 0] - at[0], pts[idx, 1] - at[1]])
    W = np.sqrt(w)[:, None]
    out = []
    for j, vals in enumerate(vals_list):
        coef, *_ = np.linalg.lstsq(A * W, np.asarray(vals)[idx] * W[:, 0], rcond=None)
        v = float(coef[0])
        m = (margins or [0.0] * len(vals_list))[j]
        v = min(max(v, float(np.min(np.asarray(vals)[idx])) - m), float(np.max(np.asarray(vals)[idx])) + m)
        out.append(v)
    return out


SPEED_MARGIN, RESID_MARGIN = 30.0, 3.0


def estimate_missing(spots, lattice_csv, near_in=8.0):
    """Estimated spots for the lattice spots with no recorded spot (good or no shot) within near_in."""
    good = [s for s in spots if s["good"]]
    pts = np.array([(s["x"], s["y"]) for s in good])
    sp = [s["speed"] for s in good]
    rs = [s["resid"] for s in good]
    known = np.array([(s["x"], s["y"]) for s in spots])
    out = []
    with open(lattice_csv, newline="") as fh:
        for r in csv.DictReader(fh):
            x, y = float(r["x"]), float(r["y"])
            if np.min(np.hypot(known[:, 0] - x, known[:, 1] - y)) <= near_in:
                continue
            speed, resid = local_plane(pts, [sp, rs], (x, y), margins=[SPEED_MARGIN, RESID_MARGIN])
            out.append(dict(n=0, x=x, y=y, good=True, speed=int(round(speed)), resid=resid, est=True))
    return out


def extrapolation_test(spots):
    """How good is the estimator at the EDGE: leave out each good spot on the outline of the good spots, estimate it from the rest, report the errors."""
    good = [s for s in spots if s["good"]]
    pts = np.array([(s["x"], s["y"]) for s in good])
    hull = set(Delaunay(pts).convex_hull.ravel().tolist())
    es, er = [], []
    for i in sorted(hull):
        keep = [j for j in range(len(good)) if j != i]
        sp, rs = local_plane(pts[keep], [[good[j]["speed"] for j in keep], [good[j]["resid"] for j in keep]], pts[i], margins=[SPEED_MARGIN, RESID_MARGIN])
        es.append(sp - good[i]["speed"])
        er.append(rs - good[i]["resid"])
    return np.array(es), np.array(er)


def prepare(spots, cell):
    for s in spots:
        if "resid" not in s:
            s["resid"] = residual(s["x"], s["y"], s["heading"], cell) if s["good"] else None
    return spots


def loo(spots):
    """Leave one GOOD spot out, predict it from the other GOOD spots (linear on the triangles, nearest outside), report the errors."""
    good = [s for s in spots if s["good"]]
    pts = np.array([(s["x"], s["y"]) for s in good])
    sp = np.array([s["speed"] for s in good], float)
    rs = np.array([s["resid"] for s in good], float)
    es, er, inside = [], [], 0
    for i in range(len(good)):
        keep = [j for j in range(len(good)) if j != i]
        lin_s = LinearNDInterpolator(pts[keep], sp[keep])
        lin_r = LinearNDInterpolator(pts[keep], rs[keep])
        near_s = NearestNDInterpolator(pts[keep], sp[keep])
        near_r = NearestNDInterpolator(pts[keep], rs[keep])
        ps, pr = float(lin_s(pts[i])[0]), float(lin_r(pts[i])[0])
        if np.isnan(ps):
            ps, pr = float(np.ravel(near_s(pts[i]))[0]), float(np.ravel(near_r(pts[i]))[0])
        else:
            inside += 1
        es.append(ps - sp[i])
        er.append(pr - rs[i])
    return np.array(es), np.array(er), inside, len(good)


def run_dates_text():
    """The dates of the tuner runs the table was made from, for the generated header: the rear cell's CSVs, and the audience cell's (only those at the present angle when the audience is the mirror)."""
    dates = list(FILE_DATES.get("BLUE_REAR", []))
    dates += [d for d in FILE_DATES.get("BLUE_AUDIENCE", []) if not (AUDIENCE_MIRROR and d < ANGLE_CHANGE_DATE)]
    dates = sorted(set(dates))
    if not dates:
        return "no tuner runs"
    return ", ".join(dates[:-1]) + " and " + dates[-1] if len(dates) > 1 else dates[0]


def java_table(name, spots, seeded):
    lines = ["    /** %s: x, y (in), flywheel speed (ticks/s), aim residual (deg), status (1 a shot works, 0 no shot), estimated (1 = estimated from the nearest measured spots, not measured). %s */" % (name, "the MIRROR of BLUE_REAR (the cells are mirrors, 2026-12-07) with the spots MEASURED on this side in place of the mirrored ones within MIRROR_REPLACE_IN: rows marked 'spot N' are measured, 'mirror of rear spot N' mirrored" if seeded else "MEASURED with the Launch Grid Tuner (tools/launchgrid/data)"),
             "    public static final double[][] %s = {" % name]
    for s in spots:
        if s["good"]:
            lines.append("            {%.1f, %.1f, %d, %.2f, 1, %d},  // %s" % (s["x"], s["y"], s["speed"], s["resid"], 1 if s.get("est") else 0, (("mirror of rear spot %d, old-angle speed + shift" if s.get("mirror") else "spot %d SEEDED (old-angle speed + shift)") % s["n"] if s["n"] else "ESTIMATED") if s.get("est") else ("mirror of rear spot %d" % s["n"] if s.get("mirror") else "spot %d" % s["n"])))
        else:
            lines.append("            {%.1f, %.1f, 0, 0.00, 0, 0},  // %s no shot" % (s["x"], s["y"], ("mirror of rear spot %d" % s["n"]) if s.get("mirror") else "spot %d" % s["n"]))
    lines.append("    };")
    pts = np.array([(s["x"], s["y"]) for s in spots])
    tri = Delaunay(pts)
    lines.append("    /** The Delaunay triangles of %s (indexes into the table above). */" % name)
    lines.append("    public static final int[][] %s_TRI = {" % name)
    for t in tri.simplices:
        lines.append("            {%d, %d, %d}," % tuple(int(i) for i in t))
    lines.append("    };")
    return "\n".join(lines)


def report_cell(label, spots, cell):
    """The leave-one-out and the extrapolation checks of one measured cell."""
    spots = prepare(spots, cell)
    es, er, inside, n = loo(spots)
    print("%s leave-one-out over the %d GOOD spots (%d predicted inside the triangles of the rest, the others from the nearest spot):" % (label, n, inside))
    print("  speed error  mean abs %.1f ticks/s, rms %.1f, worst %.0f" % (np.mean(np.abs(es)), np.sqrt(np.mean(es ** 2)), np.max(np.abs(es))))
    print("  aim residual error  mean abs %.2f deg, rms %.2f, worst %.1f" % (np.mean(np.abs(er)), np.sqrt(np.mean(er ** 2)), np.max(np.abs(er))))
    good = [s for s in spots if s["good"]]
    print("  (the residuals themselves range %.1f to %.1f deg; speeds %d to %d)" % (min(s["resid"] for s in good), max(s["resid"] for s in good), min(s["speed"] for s in good), max(s["speed"] for s in good)))
    es_, er_ = extrapolation_test(spots)
    print("%s extrapolation test (%d outline spots): speed error mean abs %.1f ticks/s, worst %.0f; aim residual mean abs %.2f deg, worst %.1f" % (
        label, len(es_), np.mean(np.abs(es_)), np.max(np.abs(es_)), np.mean(np.abs(er_)), np.max(np.abs(er_))))
    return spots


def main():
    spots, dropped = load("BLUE_REAR")
    aud_spots, aud_dropped = load("BLUE_AUDIENCE")      # both loaded first: the re-measured pairs fit the seed shift for both cells
    if AUDIENCE_MIRROR:
        n_old = sum(1 for a in aud_spots if a["old"])
        aud_spots = [a for a in aud_spots if not a["old"]]
        print("AUDIENCE_MIRROR: the audience cell is the mirror of the rear cell; %d old-angle audience spots not used, %d spots measured at the present angle" % (n_old, len(aud_spots)))
    if not [s for s in spots if s["good"]]:
        sys.exit("No GOOD rear-cell spots in the data%s: run the Launch Grid Tuner on the NEAR cell, then log_to_csv.py. Nothing written." % (" from " + RETUNE_FROM if RETUNE_FROM else ""))
    if not aud_spots and not AUDIENCE_MIRROR:
        print("WARNING: no audience-cell data%s: the audience table is the MIRROR of the rear cell until the FAR cell is measured" % (" from " + RETUNE_FROM if RETUNE_FROM else ""))
    shift, shift_text = seed_shift_model()
    print("SEED " + shift_text)
    if AIM_PAIRS:
        print("AIM PAIRS (new - old residual, not applied): " + ", ".join("%.0f in %+.1f deg" % p for p in AIM_PAIRS) + " | mean %+.2f deg" % (sum(p[1] for p in AIM_PAIRS) / len(AIM_PAIRS)))
    apply_seed(spots, CELLS["BLUE_REAR"], shift, "blue rear")
    apply_seed(aud_spots, CELLS["BLUE_AUDIENCE"], shift, "blue audience")
    print("blue rear: %d spots used (%d GOOD, %d NO SHOT); dropped: %s" % (len(spots), sum(s["good"] for s in spots), sum(not s["good"] for s in spots),
                                                                             "; ".join("spot %d (%s)" % d for d in dropped) or "none"))
    spots = prepare(spots, CELLS["BLUE_REAR"])
    es, er, inside, n = loo(spots)
    print("leave-one-out over the %d GOOD spots (%d predicted inside the triangles of the rest, the others from the nearest spot):" % (n, inside))
    print("  speed error  mean abs %.1f ticks/s, rms %.1f, worst %.0f" % (np.mean(np.abs(es)), np.sqrt(np.mean(es ** 2)), np.max(np.abs(es))))
    print("  aim residual error  mean abs %.2f deg, rms %.2f, worst %.1f" % (np.mean(np.abs(er)), np.sqrt(np.mean(er ** 2)), np.max(np.abs(er))))
    good = [s for s in spots if s["good"]]
    print("  (the residuals themselves range %.1f to %.1f deg; speeds %d to %d)" % (min(s["resid"] for s in good), max(s["resid"] for s in good), min(s["speed"] for s in good), max(s["speed"] for s in good)))
    es_, er_ = extrapolation_test(spots)
    print("extrapolation test (each good spot on the outline left out and estimated from the rest, %d spots): speed error mean abs %.1f ticks/s, worst %.0f; aim residual mean abs %.2f deg, worst %.1f" % (
        len(es_), np.mean(np.abs(es_)), np.max(np.abs(es_)), np.mean(np.abs(er_)), np.max(np.abs(er_))))
    data_dir = os.path.join(ROOT, "tools", "launchgrid", "data")
    est_rear = estimate_missing(spots, os.path.join(data_dir, "lattice_BLUE_REAR.csv"))
    print("blue rear: %d missing lattice spots estimated: %s" % (len(est_rear), "; ".join("(%.0f, %.0f) speed %d residual %+.1f" % (e["x"], e["y"], e["speed"], e["resid"]) for e in est_rear)))
    if AUDIENCE_MIRROR:
        aud = seed_mirror(spots, CELLS["BLUE_REAR"], CELLS["BLUE_AUDIENCE"])
        if aud_spots:
            meas = prepare(aud_spots, CELLS["BLUE_AUDIENCE"])
            for m in meas:
                cand = [a for a in aud if a["good"]]
                near = min(cand, key=lambda a: math.hypot(a["x"] - m["x"], a["y"] - m["y"])) if cand else None
                if m["good"] and near is not None:
                    print("MIRROR CHECK audience spot %d at (%.1f, %.1f): measured speed %d, aim residual %+.1f deg | the mirror of the rear cell says speed %d, aim residual %+.1f deg (%.1f in away) | difference %+d ticks/s, %+.1f deg" % (
                        m["n"], m["x"], m["y"], m["speed"], m["resid"], near["speed"], near["resid"], math.hypot(near["x"] - m["x"], near["y"] - m["y"]), m["speed"] - near["speed"], m["resid"] - near["resid"]))
                else:
                    print("MIRROR CHECK audience spot %d at (%.1f, %.1f): %s" % (m["n"], m["x"], m["y"], "NO SHOT measured" if not m["good"] else "no mirrored spot to compare"))
            n_mirrored = len(aud)
            aud = [a for a in aud if all(math.hypot(a["x"] - m["x"], a["y"] - m["y"]) > MIRROR_REPLACE_IN for m in meas)] + meas
            print("blue audience: the mirror of the rear cell with %d mirrored spots replaced by the %d measured ones" % (n_mirrored - (len(aud) - len(meas)), len(meas)))
        est_aud = estimate_missing(aud, os.path.join(data_dir, "lattice_BLUE_AUDIENCE.csv"))
        print("blue audience (mirrored): %d missing lattice spots estimated" % len(est_aud))
        aud_seeded = True
    elif aud_spots:
        # (2026-11-18) the far cell is measured: its own spots, not the mirror of the near cell. A far spot the tuner could not test is estimated from the nearest measured ones.
        print("blue audience (MEASURED): %d spots (%d GOOD, %d NO SHOT); dropped: %s" % (len(aud_spots), sum(s["good"] for s in aud_spots), sum(not s["good"] for s in aud_spots),
                                                                                  "; ".join("spot %d (%s)" % d for d in aud_dropped) or "none"))
        aud = report_cell("blue audience", aud_spots, CELLS["BLUE_AUDIENCE"])
        est_aud = estimate_missing(aud, os.path.join(data_dir, "lattice_BLUE_AUDIENCE.csv"))
        print("blue audience: %d missing lattice spots estimated: %s" % (len(est_aud), "; ".join("(%.0f, %.0f) speed %d residual %+.1f" % (e["x"], e["y"], e["speed"], e["resid"]) for e in est_aud)))
        aud_seeded = False
    else:
        aud = seed_mirror(spots, CELLS["BLUE_REAR"], CELLS["BLUE_AUDIENCE"])
        est_aud = estimate_missing(aud, os.path.join(data_dir, "lattice_BLUE_AUDIENCE.csv"))
        print("blue audience (seeded): %d missing lattice spots estimated" % len(est_aud))
        aud_seeded = True
    spots = spots + est_rear
    aud = aud + est_aud
    ag = [s for s in aud if s["good"]]
    print("blue audience %s: %d spots, residuals %.1f to %.1f deg" % ("seed (mirrored)" if aud_seeded else "(measured)", len(aud), min(s["resid"] for s in ag), max(s["resid"] for s in ag)))

    src = ["package org.firstinspires.ftc.teamcode.drive;", "",
           "/**",
           " * GENERATED by tools/launchgrid/make_table.py from tools/launchgrid/data/*.csv (the Launch Grid Tuner runs of %s; speeds from before 2026-12-04 are seeded with a shift). Do not edit by hand: run the script again." % run_dates_text(),
           " * Read by {@link LaunchGridMap}.",
           " */",
           "public final class LaunchGridData {", "",
           "    private LaunchGridData() {}", "",
           java_table("BLUE_REAR", spots, False), "",
           java_table("BLUE_AUDIENCE", aud, aud_seeded), "",
           "    /** True while BLUE_AUDIENCE is the mirror of BLUE_REAR (a guess), false once the far cell is measured. */",
           "    public static final boolean BLUE_AUDIENCE_SEEDED = %s;" % ("true" if aud_seeded else "false"), "",
           "    /** The flywheel law the speeds above were tuned under: BANG_BANG (setpoints; LaunchLaw converts them to true speeds under SEEDED_V2) or SEEDED_V2 (true speeds). */",
           "    public static final String TUNED_LAW = \"%s\";" % TABLE_LAW, "", "}", ""]
    with open(OUT, "w", newline="\n", encoding="utf-8") as fh:
        fh.write("\n".join(src))
    print("wrote", os.path.normpath(OUT))


if __name__ == "__main__":
    if "--out" in sys.argv:
        OUT = sys.argv[sys.argv.index("--out") + 1]   # write the table somewhere else (a trial; the robot's LaunchGridData.java is not touched)
    main()
