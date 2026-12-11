"""Fit each tracked pollen's arc from tools/video/shot_study_video.py's points.csv and compare the laws.

Each track's free flight (x >= X_FIT, right of the hive, reference-frame pixels) is fitted with y = a x^2 + b x + c;
broken tracks of one pollen (same arc, one after the other) are joined; each pollen's arc is then read at X_EVAL
(just right of the cell mouth): y_at_cell, in pixels, y down (smaller = higher). Usage: python shot_study_fit.py <points.csv>
"""
import csv, sys, collections
import numpy as np

X_FIT, X_EVAL, MIN_PTS = 260.0, 200.0, 10

def fit(pts):
    x = np.array([p[1] for p in pts]); y = np.array([p[2] for p in pts])
    k = x >= X_FIT
    if k.sum() < MIN_PTS or np.ptp(x[k]) < 80: return None
    c = np.polyfit(x[k], y[k], 2)
    res = np.sqrt(np.mean((np.polyval(c, x[k]) - y[k]) ** 2))
    return c, res

rows = list(csv.DictReader(open(sys.argv[1])))
by = collections.defaultdict(lambda: collections.defaultdict(list))
mode = {}
for r in rows:
    by[int(r["salvo"])][int(r["track"])].append((float(r["log_s"]), float(r["x"]), float(r["y"])))
    mode[int(r["salvo"])] = r["mode"]
out = []
for s in sorted(by):
    trs = [sorted(v) for v in by[s].values()]
    trs.sort(key=lambda t: t[0][0])
    # join: B after A in time and B's points lie on A's arc (or the joined fit is good)
    joined = True
    while joined:
        joined = False
        for i in range(len(trs)):
            for j in range(len(trs)):
                if i == j: continue
                A, B = trs[i], trs[j]
                if B[0][0] < A[-1][0] - 0.005 or B[0][0] - A[-1][0] > 0.25: continue
                f = fit(A + B)
                if f and f[1] < 4.0 and (fit(A) is None or fit(B) is None or True):
                    # require the joined arc to be smooth and B to continue A's direction
                    trs[i] = sorted(A + B); trs.pop(j); joined = True; break
            if joined: break
    # split a track the tracker carried from one pollen onto another (they cross): grow a fit from the track's start
    # and keep the points within 8 px; what is left over is fitted the same way as another pollen
    split = []
    for t in trs:
        rest = [p for p in t if p[1] >= X_FIT]
        while len(rest) >= MIN_PTS:
            seed = rest[:MIN_PTS + 2]
            if np.ptp([p[1] for p in seed]) < 20: rest = rest[1:]; continue
            c = np.polyfit([p[1] for p in seed], [p[2] for p in seed], 2)
            for _ in range(6):
                keep = [p for p in rest if abs(np.polyval(c, p[1]) - p[2]) < 8.0]
                if len(keep) < MIN_PTS: break
                c = np.polyfit([p[1] for p in keep], [p[2] for p in keep], 2)
            keep = [p for p in rest if abs(np.polyval(c, p[1]) - p[2]) < 8.0]
            if len(keep) >= MIN_PTS and np.ptp([p[1] for p in keep]) >= 80: split.append(keep)
            rest = [p for p in rest if p not in keep] if len(keep) >= MIN_PTS else rest[MIN_PTS:]
    # one pollen seen as two pieces: the same arc (each piece within 6 px of the joined fit)
    joined = True
    while joined:
        joined = False
        for i in range(len(split)):
            for j in range(i + 1, len(split)):
                f = fit(split[i] + split[j])
                if f and f[1] < 4.0:
                    split[i] = sorted(split[i] + split[j]); split.pop(j); joined = True; break
            if joined: break
    # a launched pollen flies right to left from the launcher (a rebound off the hive flies the other way)
    trs = [t for t in split if t[0][1] - t[-1][1] > 80 and t[0][1] > 450]
    pol = []
    for t in trs:
        f = fit(t)
        if f is None: continue
        c, res = f
        pol.append(dict(t0=t[0][0], y_cell=float(np.polyval(c, X_EVAL)), apex_x=float(-c[1] / (2 * c[0])) if c[0] > 0 else float("nan"),
                        apex_y=float(np.polyval(c, -c[1] / (2 * c[0]))) if c[0] > 0 else float("nan"), res=res, n=len(t)))
    pol.sort(key=lambda d: d["t0"])
    for e, d in enumerate(pol, 1):
        out.append(dict(salvo=s, mode=mode[s], element=e, **{k: round(v, 3) if isinstance(v, float) else v for k, v in d.items()}))
    print(f"salvo {s:2d} {mode[s]:7s} n={len(pol)}  y_at_cell " + " ".join(f"{d['y_cell']:.0f}" for d in pol) +
          "   apex " + " ".join(f"{d['apex_y']:.0f}" for d in pol) + "   fit rms " + " ".join(f"{d['res']:.1f}" for d in pol))
with open(sys.argv[1].replace("points.csv", "arcs.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
print()
for m in sorted({o["mode"] for o in out}):   # the laws (v2, bang, seeded) or the pusher powers (push0.22 ...), 2026-12-10 late
    d = [o for o in out if o["mode"] == m]
    y = np.array([o["y_cell"] for o in d])
    per = collections.defaultdict(list)
    for o in d: per[o["element"]].append(o["y_cell"])
    sal = collections.defaultdict(list)
    for o in d: sal[o["salvo"]].append(o["y_cell"])
    within = np.mean([np.std(v) for v in sal.values() if len(v) > 1])
    means = [np.mean(v) for v in sal.values()]
    print(f"{m:7s} pollen {len(y):2d}  y_at_cell mean {y.mean():.0f}  sd all {y.std():.1f}  within-salvo sd {within:.1f}  salvo-mean sd {np.std(means):.1f}  | by element " +
          "  ".join(f"{e}:{np.mean(v):.0f}(n{len(v)})" for e, v in sorted(per.items())))
