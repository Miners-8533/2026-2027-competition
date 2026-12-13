"""Analyse the human salvo review of one event: robot accuracy, wasted (empty) salvos, launch map.

Inputs
  - the CSV exported by index.html (launched / scored per clip = per burst of back-to-back salvos)
  - note_labels_novi.py: the review notes turned into structure (empty salvos, shots into a down cell, per-cycle splits, miss tags)
  - the fused match records and RunLogs (cycles, launch pose, DRIVE HELD time)

Definitions
  unit     one log cycle (back-to-back salvos with no target lock between them, as tools/logs/cycle_times.py), or for AUTO
           one review clip. Accuracy per unit = scored / launched.
  accuracy scored / launched over pollen launched at an UP cell. Shots into a cell that was already down / tipping / tipped
           are a driver (or auto-timing) choice, not an aim result: reported separately and left out of the rate.
  empty    a salvo that fired no pollen (from the notes). Cost = the DRIVE HELD time of that salvo: the drivetrain is held
           still (driver input ignored) while the pusher sweeps (TeleOpCompetition 'DRIVE HELD ended after X s').

  python analyze_scores.py --csv C:/Users/.../salvo_review_Novi_Qualifier_2026.csv
Outputs go to robot-logs/events/<event>/review/ : report.md, units.csv, salvos.csv, clips.csv, launch_map.png
"""
import argparse, bisect, csv, glob, json, math, os, re, sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(HERE))
from note_labels_novi import LABELS  # noqa: E402

# the log frame: rear cells at x < 0, audience cells at x > 0, blue at y > 0, red at y < 0 (see 'target ... (x, y)' in the logs)
CELL_XY = {"BLUE_REAR": (-21.5, 12.75), "BLUE_AUDIENCE": (21.5, 12.75), "RED_REAR": (-21.5, -12.75), "RED_AUDIENCE": (21.5, -12.75)}
FLIP_NAME = {"RED_AUDIENCE": "BLUE_REAR", "RED_REAR": "BLUE_AUDIENCE", "BLUE_REAR": "RED_AUDIENCE", "BLUE_AUDIENCE": "RED_REAR"}  # 180 deg turn


# ---------------------------------------------------------------- logs
RE_LAUNCH = re.compile(r"LAUNCH requested: (\w+), pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\), target (\w+) \(([-\d.]+), ([-\d.]+)\) ([\d.]+) in, bearing ([-\d.]+) deg")
RE_SET = re.compile(r"setpoint (\d+)")
RE_ZONE = re.compile(r"GRID \(([^)]*)\) (\w+)")


def parse_log(path):
    """Salvos of one RunLog: start/done (log s), pose at the start, the launch request just before it, DRIVE HELD seconds."""
    S, ev = [], []
    for line in open(path, encoding="utf-8", errors="replace"):
        if line.startswith("S,"):
            p = line.split(",")
            try:
                S.append((float(p[1]), float(p[5]), float(p[6]), float(p[7])))
            except (ValueError, IndexError):
                pass
        elif line.startswith("E,"):
            p = line.rstrip("\n").split(",", 2)
            try:
                ev.append((float(p[1]), p[2]))
            except (ValueError, IndexError):
                pass
    st = [s[0] for s in S]
    out, last_launch = [], None
    for t, m in ev:
        if m.startswith("LAUNCH requested"):
            mm = RE_LAUNCH.search(m)
            if mm:
                z = RE_ZONE.search(m)
                sp = RE_SET.search(m)
                last_launch = dict(t=t, alliance=mm.group(1), target=mm.group(5), tx=float(mm.group(6)), ty=float(mm.group(7)),
                                   dist=float(mm.group(8)), bearing=float(mm.group(9)), setpoint=int(sp.group(1)) if sp else None,
                                   grid=(z.group(2) if z else None))
        elif m.startswith("SALVO started"):
            i = max(0, bisect.bisect_right(st, t) - 1)
            ll = last_launch if last_launch and t - last_launch["t"] <= 3.0 else None
            out.append(dict(t=t, done=None, x=S[i][1] if S else None, y=S[i][2] if S else None, h=S[i][3] if S else None,
                            launch=ll, drive_held=None))
        elif m.startswith("SALVO done") and out and out[-1]["done"] is None:
            out[-1]["done"] = t
        elif m.startswith("DRIVE HELD ended") and out and out[-1]["drive_held"] is None:
            out[-1]["drive_held"] = float(re.search(r"after ([\d.]+) s", m).group(1))
    return out


def run_logs(event_dir):
    """{label: {'auto': path, 'teleop': path}} from labels.csv."""
    res = defaultdict(dict)
    for r in csv.DictReader(open(event_dir / "labels.csv", encoding="utf-8")):
        lab = r["label"].replace(" tiebreaker", "TB")
        kind = "auto" if r["log"].endswith("_auto") else "teleop"
        res[lab][kind] = REPO / "robot-logs" / (r["log"] + ".log")
    return res


# ---------------------------------------------------------------- stats
def boot_ci(units, n=4000, seed=1):
    """95% interval of scored/launched resampling whole cycles (balls in a cycle are not independent)."""
    rng = np.random.default_rng(seed)
    L = np.array([u["L"] for u in units], float)
    S = np.array([u["S"] for u in units], float)
    if L.sum() == 0:
        return (float("nan"),) * 2
    idx = rng.integers(0, len(L), (n, len(L)))
    r = S[idx].sum(1) / np.maximum(L[idx].sum(1), 1)
    return float(np.percentile(r, 2.5)), float(np.percentile(r, 97.5))


def rate(units):
    L = sum(u["L"] for u in units)
    S = sum(u["S"] for u in units)
    return S, L, (S / L if L else float("nan"))


def pct(x):
    return "n/a" if x != x else f"{100 * x:.1f}%"


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--event", default="Novi Qualifier 2026")
    a = ap.parse_args()
    event_dir = REPO / "robot-logs" / "events" / a.event
    vdir = event_dir / "video"
    odir = event_dir / "review"
    odir.mkdir(exist_ok=True)
    man = json.loads((HERE / "manifest.js").read_text(encoding="utf-8").split("=", 1)[1].rstrip().rstrip(";"))
    reviews = {r["clip_id"]: r for r in csv.DictReader(open(a.csv, encoding="utf-8"))}
    logs = run_logs(event_dir)
    fused = {m: json.loads((vdir / f"{m}_fused.json").read_text(encoding="utf-8")) for m in {c["match"] for c in man["clips"]}}
    loglist = {}
    for m in fused:
        loglist[m] = {k: parse_log(p) for k, p in logs[m].items()}

    problems = []       # things the person should look at
    salvo_rows, units, clip_rows = [], {}, []
    for c in man["clips"]:
        m, cid = c["match"], c["id"]
        rv = reviews.get(cid)
        lab = LABELS.get(cid, {})
        f = fused[m]
        # find each of this clip's salvos in the fused list, the cycle (unit), and the RunLog salvo
        cyc = {}
        for i, cy in enumerate(f["cycles"]):
            for s in cy["salvos"]:
                cyc[round(s[0], 2)] = i
        per = {"auto": 0, "teleop": 0}
        fidx = {}
        for k, s in enumerate(f["salvos"]):
            fidx[k] = (s["period"], per[s["period"]])
            per[s["period"]] += 1
        recs = []
        for s in c["salvos"]:
            t = c["src_start"] + s["t"]
            k = min(range(len(f["salvos"])), key=lambda j: abs(f["salvos"][j]["start"] - t))
            fs = f["salvos"][k]
            period, pi = fidx[k]
            lg = None
            ls = loglist[m].get(period, [])
            if len(ls) == sum(1 for x in f["salvos"] if x["period"] == period):
                lg = ls[pi]
            else:
                problems.append(f"{m} {period}: {len(ls)} salvos in the RunLog but {sum(1 for x in f['salvos'] if x['period'] == period)} in the fused record; log details skipped")
            if lg and fs["done"] is not None and lg["done"] is not None and abs((fs["done"] - fs["start"]) - (lg["done"] - lg["t"])) > 0.2:
                problems.append(f"{cid} salvo {s['n']}: duration {fs['done'] - fs['start']:.2f} s in the video record vs {lg['done'] - lg['t']:.2f} s in the log (matching may be off)")
            if period == "teleop":
                key = (m, "T", cyc.get(round(fs["start"], 2), cyc.get(min(cyc, key=lambda q: abs(q - fs["start"])) if cyc else None)))
            else:
                key = (m, "A", cid)
            recs.append(dict(n=s["n"], period=period, key=key, fs=fs, lg=lg, t_clip=t))
        keys = []
        for r in recs:
            if r["key"] not in keys:
                keys.append(r["key"])
        empty = set(lab.get("empty", []))
        down = lab.get("down")
        ps = lab.get("ps")
        excluded = bool(lab.get("exclude"))
        L = int(rv["launched"]) if rv and rv["launched"] != "" else None
        S = int(rv["scored"]) if rv and rv["scored"] != "" else None
        if "override" in lab and L is not None:
            L, S = lab["override"]      # the reviewer's notes outrank the entered numbers where they disagree
        if rv is None or L is None or S is None:
            problems.append(f"{cid}: no launched/scored entered; left out")
            excluded = True
        # units of this clip
        if "units" in lab:
            if len(lab["units"]) != len(keys):
                sys.exit(f"{cid}: units has {len(lab['units'])} entries but the log has {len(keys)} cycles in this clip")
            ulist = list(zip(keys, lab["units"]))
        else:
            if len(keys) != 1:
                sys.exit(f"{cid}: salvos in {len(keys)} cycles but no 'units' split in the labels")
            if down == "all":
                Ld = L
            elif down:
                Ld = sum(ps[i - 1][0] for i in down)
            else:
                Ld = 0
            ulist = [(keys[0], (L, S, Ld))] if not excluded else []
        if "units" in lab and not excluded:
            tot = [sum(u[i] for u in lab["units"]) for i in range(3)]
            if (tot[0], tot[1]) != (L, S):
                problems.append(f"{cid}: the units split sums to launched {tot[0]} / scored {tot[1]} but you entered {L} / {S}; the notes' numbers are used")
        if ps and not excluded:
            sl = sum(p[0] for p in ps)
            ss = sum(p[1] for p in ps if p[1] is not None)
            if sl != L:
                problems.append(f"{cid}: note adds to {sl} launched, entered {L}")
            if all(p[1] is not None for p in ps) and ss != S:
                problems.append(f"{cid}: note adds to {ss} scored, entered {S}")
        if len(empty) and not excluded and L is not None and False:
            pass
        for key, (ul, us, ud) in ulist:
            u = units.setdefault(key, dict(key=key, match=m, period="auto" if key[1] == "A" else "teleop", L=0, S=0, Ldown=0, n_salvos=0,
                                           n_empty=0, clips=[], tags=set(), first=None, alliance=f["alliance"], held=0.0, held_empty=0.0))
            u["L"] += ul - ud
            u["S"] += us
            u["Ldown"] += ud
            u["clips"].append(cid)
            u["tags"].update(lab.get("tags", []))
        for r in recs:
            u = units.get(r["key"])
            is_empty = r["n"] in empty and not excluded
            is_down = bool(down == "all" or (down and r["n"] in down)) and not excluded
            lg = r["lg"]
            dh = lg["drive_held"] if lg else None
            if u is not None and not excluded:
                u["n_salvos"] += 1
                if is_empty:
                    u["n_empty"] += 1
                if dh:
                    u["held"] += dh
                    if is_empty:
                        u["held_empty"] += dh
                if u["first"] is None and lg:
                    u["first"] = lg
            ll = lg["launch"] if lg else None
            salvo_rows.append(dict(clip=cid, match=m, salvo=r["n"], period=r["period"], cycle=r["key"][2], clip_s=round(r["t_clip"], 2),
                                   empty=int(is_empty), into_down_cell=int(is_down), excluded=int(excluded), drive_held_s=dh,
                                   ps_launched=(ps[r["n"] - 1][0] if ps and len(ps) >= r["n"] else ""),
                                   ps_scored=(ps[r["n"] - 1][1] if ps and len(ps) >= r["n"] and ps[r["n"] - 1][1] is not None else ""),
                                   x=lg["x"] if lg else "", y=lg["y"] if lg else "", heading=lg["h"] if lg else "",
                                   target=ll["target"] if ll else r["fs"].get("target") or r["fs"].get("up_cell"),
                                   dist_in=ll["dist"] if ll else "", bearing_deg=ll["bearing"] if ll else "",
                                   setpoint=ll["setpoint"] if ll else "", grid=ll["grid"] if ll else ""))
        clip_rows.append(dict(clip=cid, match=m, salvos=len(c["salvos"]), launched=L, scored=S, excluded=int(excluded),
                              empty_salvos=len(empty) if not excluded else 0, down=("all" if down == "all" else (len(down) if down else 0)),
                              tags=" ".join(lab.get("tags", [])), note=(rv or {}).get("note", "")))

    # ---------------------------------------------------------------- unit table + target cells
    urows = []
    for key, u in units.items():
        lg = u["first"]
        ll = lg["launch"] if lg else None
        tname = ll["target"] if ll else None
        if tname is None:   # AUTO has no launch request line: take the video record's up cell
            fs = next((s for s in fused[u["match"]]["salvos"] if s["period"] == u["period"] and (s["target"] or s["up_cell"])), None)
            tname = (fs["target"] or fs["up_cell"]) if fs else None
            if tname and fused[u["match"]]["log_flipped"]:
                tname = FLIP_NAME[tname]
        u["target"] = tname
        if lg and tname:
            x, y, h = lg["x"], lg["y"], lg["h"]
            if tname.startswith("RED"):
                y, h = -y, -h
                cname = "BLUE" + tname[3:]
            else:
                cname = tname
            u["fx"], u["fy"], u["fh"], u["fcell"] = x, y, h, cname
            cx, cy = CELL_XY[cname]
            u["dist"] = math.hypot(x - cx, y - cy)
        urows.append(dict(match=u["match"], period=u["period"], cycle=key[2], clips=" ".join(u["clips"]), launched=u["L"], scored=u["S"],
                          launched_into_down_cell=u["Ldown"], accuracy=(u["S"] / u["L"] if u["L"] else ""), salvos=u["n_salvos"],
                          empty_salvos=u["n_empty"], drive_held_s=round(u["held"], 2), drive_held_empty_s=round(u["held_empty"], 2),
                          target=u.get("target", ""), x=u.get("x", u.get("fx", "")), y=u.get("fy", ""), heading=u.get("fh", ""),
                          dist_in=round(u["dist"], 1) if "dist" in u else "", tags=" ".join(sorted(u["tags"])), note_clips=""))

    def wr(name, rows):
        with open(odir / name, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    wr("units.csv", urows)
    wr("salvos.csv", salvo_rows)
    wr("clips.csv", clip_rows)

    # ---------------------------------------------------------------- numbers
    matches = [m for m in dict.fromkeys(c["match"] for c in man["clips"])]
    U = [u for u in units.values() if u["L"] > 0]
    allU = list(units.values())
    S0, L0, r0 = rate(U)
    lo, hi = boot_ci(U)
    md = []
    md.append(f"# Salvo review, {a.event}\n")
    md.append(f"Human review of {len(man['clips'])} clips ({sum(len(c['salvos']) for c in man['clips'])} logged salvos), scored by one reviewer. "
              f"Unit = log cycle (AUTO: one clip). Shots into a down / tipping / tipped cell are not in the accuracy rate.\n")
    md.append("## Robot accuracy\n")
    md.append(f"**Overall: {S0} of {L0} pollen scored in the intended cell = {pct(r0)}** (95% interval {pct(lo)} to {pct(hi)}, resampling whole cycles), "
              f"{len(U)} cycles with a shot at an up cell.\n")
    cyc_acc = [u["S"] / u["L"] for u in U]
    full = sum(1 for u in U if u["S"] == u["L"])
    zero = sum(1 for u in U if u["S"] == 0)
    md.append(f"Per cycle: mean {pct(float(np.mean(cyc_acc)))}, median {pct(float(np.median(cyc_acc)))}; {full} of {len(U)} cycles scored every ball, "
              f"{zero} scored none, {len(U) - full - zero} partial.\n")
    md.append("### Per match\n")
    md.append("| match | alliance | cycles | launched | scored | accuracy | 95% interval | into a down cell | empty salvos |")
    md.append("|---|---|---|---|---|---|---|---|---|")
    for m in matches:
        Um = [u for u in units.values() if u["match"] == m and u["L"] > 0]
        al = [u for u in units.values() if u["match"] == m]
        s, l, r = rate(Um)
        l_, h_ = boot_ci(Um)
        md.append(f"| {m} | {fused[m]['alliance']} | {len(Um)} | {l} | {s} | {pct(r)} | {pct(l_)} to {pct(h_)} | {sum(u['Ldown'] for u in al)} | {sum(u['n_empty'] for u in al)} |")
    md.append("")
    md.append("### By period and cell\n")
    md.append("| group | cycles | launched | scored | accuracy |")
    md.append("|---|---|---|---|---|")
    for nm, sel in [("AUTO", lambda u: u["period"] == "auto"), ("TeleOp", lambda u: u["period"] == "teleop"),
                    ("rear cell", lambda u: u.get("fcell", "").endswith("REAR")), ("audience cell", lambda u: u.get("fcell", "").endswith("AUDIENCE"))]:
        g = [u for u in U if sel(u)]
        s, l, r = rate(g)
        md.append(f"| {nm} | {len(g)} | {l} | {s} | {pct(r)} |")
    md.append("")
    # down cell
    Ld = sum(u["Ldown"] for u in allU)
    dn = [u for u in allU if u["Ldown"] > 0]
    md.append("## Shots into a cell that was already down, tipping or tipped (separate statistic)\n")
    md.append(f"{Ld} pollen in {len(dn)} cycles, {pct(Ld / (Ld + L0))} of everything launched. Scored 0 by definition. "
              "AUTO is its own line: it is the autonomous program's timing, not a driver choice.\n")
    md.append("| period | cycles | pollen into a down cell | share of that period's launches | by match |")
    md.append("|---|---|---|---|---|")
    for pn, pk in (("AUTO", "auto"), ("TeleOp (driver choice)", "teleop")):
        ld = sum(u["Ldown"] for u in allU if u["period"] == pk)
        lu = sum(u["L"] for u in allU if u["period"] == pk)
        nc = sum(1 for u in allU if u["period"] == pk and u["Ldown"] > 0)
        bm = ", ".join(f"{m} {n}" for m in matches if (n := sum(u["Ldown"] for u in allU if u["match"] == m and u["period"] == pk)))
        md.append(f"| {pn} | {nc} | {ld} | {pct(ld / (ld + lu))} | {bm or 'none'} |")
    md.append("")
    # empty salvos
    es = [r for r in salvo_rows if r["empty"]]
    tel_es = [r for r in es if r["period"] == "teleop" and r["drive_held_s"] not in ("", None)]
    all_tel = [r for r in salvo_rows if r["period"] == "teleop" and not r["excluded"] and r["drive_held_s"] not in ("", None)]
    non_es = [r for r in all_tel if not r["empty"]]
    tot_empty = sum(r["drive_held_s"] for r in tel_es)
    md.append("## Empty salvos (fired no pollen) and driver control\n")
    md.append(f"{len(es)} empty salvos of {sum(1 for r in salvo_rows if not r['excluded'])} salvos reviewed "
              f"({pct(len(es) / max(1, sum(1 for r in salvo_rows if not r['excluded'])))}); all in TeleOp.\n")
    md.append(f"While an empty salvo ran, the drivetrain was held and the driver could not move the robot for **{tot_empty:.1f} s in total** "
              f"(mean {tot_empty / max(1, len(tel_es)):.2f} s each, over {len(tel_es)} empty salvos with a logged DRIVE HELD). "
              f"A salvo that fired pollen holds the drive {np.mean([r['drive_held_s'] for r in non_es]):.2f} s on average.\n")
    md.append("| match | empty salvos | drive held during them (s) | all salvos drive held (s) | TeleOp length (s) | share of TeleOp |")
    md.append("|---|---|---|---|---|---|")
    TEL = 120.0
    for m in matches:
        e = [r for r in tel_es if r["match"] == m]
        al = [r for r in all_tel if r["match"] == m]
        te = sum(r["drive_held_s"] for r in e)
        md.append(f"| {m} | {len(e)} | {te:.1f} | {sum(r['drive_held_s'] for r in al):.1f} | {TEL:.0f} | {pct(te / TEL)} |")
    md.append(f"\nAcross {len(matches)} matches that is {tot_empty / len(matches):.1f} s of driver control lost per match to empty salvos "
              f"({pct(tot_empty / (len(matches) * TEL))} of a {TEL:.0f} s TeleOp). Empty salvos are the salvo after the last pollen was already gone "
              f"(the 'last salvo was nothing' pattern); {sum(1 for u in allU if u['n_salvos'] > 0 and u['n_empty'] == u['n_salvos'])} cycles consisted only of empty salvos.\n")
    # launch map checks
    md.append("## Accuracy by launch position (is the launch map the problem?)\n")
    md.append("| group | cycles | launched | scored | accuracy |")
    md.append("|---|---|---|---|---|")
    for lo_, hi_ in [(0, 40), (40, 45), (45, 50), (50, 60), (60, 200)]:
        g = [u for u in U if "dist" in u and lo_ <= u["dist"] < hi_]
        s, l, r = rate(g)
        md.append(f"| distance to cell {lo_}-{hi_} in | {len(g)} | {l} | {s} | {pct(r)} |")
    for zname in ("INTERPOLATED", "EXTRAPOLATED"):
        g = [u for u in U if u["first"] and u["first"]["launch"] and u["first"]["launch"]["grid"] == zname]
        s, l, r = rate(g)
        md.append(f"| TeleOp, launch map zone {zname.lower()} | {len(g)} | {l} | {s} | {pct(r)} |")
    g = [u for u in U if u["period"] == "auto"]
    s, l, r = rate(g)
    md.append(f"| AUTO (no launch-map line in the log) | {len(g)} | {l} | {s} | {pct(r)} |")
    for lo_, hi_ in [(-80, -20), (-20, 15), (15, 30), (30, 45), (45, 80)]:
        g = [u for u in U if u["period"] == "teleop" and "fy" in u and lo_ <= u["fy"] < hi_]
        s, l, r = rate(g)
        md.append(f"| TeleOp, launch y {lo_} to {hi_} in (blue frame) | {len(g)} | {l} | {s} | {pct(r)} |")
    md.append("")
    zc = [u for u in U if u["S"] == 0]
    md.append("Cycles where nothing scored: " + "; ".join(f"{u['match']} {','.join(u['clips'])} at ({u.get('fx', float('nan')):.0f}, {u.get('fy', float('nan')):.0f}) {u.get('dist', float('nan')):.0f} in" for u in zc) + ".\n")
    # problems
    md.append("## Things to check\n")
    if problems:
        for p in problems:
            md.append(f"- {p}")
    else:
        md.append("- none")
    md.append("")
    (odir / "report.md").write_text("\n".join(md), encoding="utf-8")
    print("\n".join(md))

    # ---------------------------------------------------------------- launch map
    grid_dir = REPO / "robot-logs" / "launch-grid"
    # panels: the cell shot at x the wall the robot stood at (rear shots come from the rear wall in TeleOp, from the far wall in some autos)
    panels = [("BLUE_REAR", -1, "rear cell, shot from the rear-side wall"), ("BLUE_REAR", 1, "rear cell, shot from the audience-side wall (AUTO)"),
              ("BLUE_AUDIENCE", 1, "audience cell, shot from the audience-side wall"), ("BLUE_AUDIENCE", -1, "audience cell, shot from the rear-side wall (AUTO)")]
    cmap = plt.get_cmap("RdYlGn")
    fig, axes = plt.subplots(1, 4, figsize=(17, 8.2), sharey=True)
    for ax, (cname, wall, title) in zip(axes, panels):
        rows = list(csv.DictReader(open(grid_dir / f"map_{cname}.csv")))
        xs = sorted({float(r["x"]) for r in rows})
        ys = sorted({float(r["y"]) for r in rows})
        ix = {v: i for i, v in enumerate(xs)}
        iy = {v: i for i, v in enumerate(ys)}
        Z = np.zeros((len(ys), len(xs)))
        for r in rows:
            Z[iy[float(r["y"])], ix[float(r["x"])]] = {"NO_SHOT": 0, "EXTRAPOLATED": 1, "INTERPOLATED": 2}[r["zone"]]
        ext = (xs[0] - .5, xs[-1] + .5, ys[0] - .5, ys[-1] + .5)
        ax.imshow(Z, origin="lower", extent=ext, cmap=matplotlib.colors.ListedColormap(["#c9c9c9", "#e8f0fa", "#cfe3f7"]), vmin=0, vmax=2, aspect="equal")
        ax.contour(xs, ys, Z == 0, levels=[0.5], colors="#777777", linewidths=0.8)
        pts = [u for u in allU if u.get("fcell") == cname and "fx" in u and (u["fx"] < 0) == (wall < 0)]
        for u in pts:
            if u["L"] == 0 and u["Ldown"] > 0:
                ax.plot(u["fx"], u["fy"], "x", color="#444444", ms=9, mew=2, zorder=3)
            elif u["L"] > 0:
                ax.scatter(u["fx"], u["fy"], s=45 + 30 * u["L"], c=[cmap(u["S"] / u["L"])], edgecolors="k", linewidths=0.7, alpha=0.9, zorder=4)
        ax.set_xlim((-72, -38) if wall < 0 else (38, 72))
        ax.set_ylim(-42, 66)
        g = [u for u in U if u in pts]
        s, l, r = rate(g)
        ax.set_title(f"{title}\n{s} of {l} scored ({pct(r)}), {len(g)} cycles", fontsize=10)
        ax.set_xlabel("field x (in)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("field y (in)   (red-alliance shots mirrored onto the blue side)")
    sm = matplotlib.cm.ScalarMappable(cmap=cmap, norm=matplotlib.colors.Normalize(0, 1))
    cb = fig.colorbar(sm, ax=axes, orientation="horizontal", fraction=0.035, pad=0.09, aspect=40)
    cb.set_label("share of the cycle's pollen that scored (dot size = pollen launched; x = cell was down, not counted; grey = launch map allows no shot)")
    fig.suptitle(f"{a.event}: where our launches scored, one dot per cycle (target cell is at x = +-21.5, y = 12.75, off to the side of each panel)", fontsize=12)
    fig.savefig(odir / "launch_map.png", dpi=140, bbox_inches="tight")
    print("wrote", odir)


if __name__ == "__main__":
    main()
