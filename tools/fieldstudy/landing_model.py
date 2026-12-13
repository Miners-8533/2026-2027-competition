#!/usr/bin/env python3
"""
Hive-tip landing model and open-loop sweep-path tool (PC only, nothing runs on the robot).

WHAT IT DOES
  1. Reads landing points (one row per element seen on the floor after a hive tip) and folds every tip
     into ONE canonical frame: "the blue hive's REAR cell was scored and tipped".
  2. Per moment (tip+1.5, auto_end) and kind (pollen, nectar): polar summaries from the tipped cell,
     a wall-reflected Gaussian kernel density (bandwidth by leave-one-TIP-out cross-validation), a
     Gaussian-mixture alternative (K by BIC, compared with the KDE on held-out tips), counts per grid
     cell sized to the intake width, and bootstrap bands made by resampling TIPS (points inside one
     tip are correlated, so tips are the unit of resampling).
  3. Stability: m-out-of-N tip bootstrap -> how far a map made from n tips is from the full map, and
     how much the best path's expected count moves, against n.
  4. Path tool: from a start pose, searches open-loop paths of 1 to 3 waypoints (turn in place, then
     drive front-first with the intake leading, trapezoid speed profile, stop at the time budget),
     avoiding walls, hive foot bars, hive legs and flower stands (optionally staying on our half), that
     maximize the expected pollen swept = intensity integrated over the intake's swept area.
     Reports expected count with bootstrap 5-95 %, the per-tip counts (raw and capped at the hold
     capacity), and draws the best paths on the density.

FIELD FRAME (specs/field.md section 1)
  Origin field centre, +x audience wall, +y Blue Wall, walls at +-71 in (FieldGeometry.HALF_IN).
  Red is blue rotated 180 deg about the origin. Hive cells: blue rear (-21.5, 12.75), blue audience
  (21.5, 12.75), red rear (-21.5, -12.75), red audience (21.5, -12.75). The blue hive is the rocker
  carrying the two blue cells (centre (0, 12.75)); scoring one cell tips it and turns the other up.

FOLD (actual field point -> canonical point), per tip:
  a) hive == red:  (x, y) -> (-x, -y)            (the red hive becomes the blue hive; exact by the
                                                   field's 180 deg symmetry)
  b) after (a), if the scored cell sits at x > 0 (blue audience, or red rear): (x, y) -> (-x, y)
                                                   (mirror about x = 0; assumes the field is mirror
                                                   symmetric about the hive's long axis, true for the
                                                   walls and hive, not for the flower stands)
  Result: every tip is "blue hive, rear cell (-21.5, 12.75) scored and tipped". Canonical coordinates
  ARE blue field coordinates for that case, so walls stay at +-71 and paths come out directly as
  blue-frame waypoints. Inverse: mirror (b) first, then rotate (a). Paths for a blue AUDIENCE-cell tip
  are the canonical paths with x -> -x, heading -> 180 - heading; red autos apply their usual 180 deg
  rotation on top.
  Polar coordinates are from the scored cell point C = (-21.5, 12.75): distance, and bearing in deg
  with 0 = straight out of the cell away from the hive centre (-x) and positive toward our own wall (+y).
  "cell" in the CSV must be the cell that was SCORED INTO (the one that went down). If the data are
  labelled with the cell that came up, pass --cell-is-up.

CSV INPUT columns: event, match, alliance, hive, cell, moment, kind, x_in, y_in, confidence
  (optional: tip  -> a tip id when one match has more than one tip of the same hive and cell).
  hive: blue/red (empty -> alliance). cell: rear/audience. moment: tip+1.5 / auto_end.
  kind: pollen/nectar. confidence 0..1 weights the SHAPE of the map (bandwidth CV, KDE, GMM, polar
  summaries); every kept point still counts as one element in counts and intensities (0 rows dropped).
  A tip that has rows for a moment but none of a kind counts as a zero for that kind (to record a tip
  with no elements at all, add a row with kind 'none').

RUN
  python tools/fieldstudy/landing_model.py synthetic                 # self-test, 30 synthetic tips
  python tools/fieldstudy/landing_model.py fit --csv landings.csv --out robot-logs/field-study/model_real
  options: --start -55.6,26.2,auto  --budgets 2,3,4  --speed 30 --accel 60 --turn-rate 180
           --intake-width 13.7 --capacity 4 --boot 200 --allow-red-half --path-moment tip+1.5
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np
from scipy.optimize import minimize

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle, Polygon  # noqa: E402

# ---------------------------------------------------------------- geometry (specs/field.md, robot_design/chassis.md)
HALF = 71.0
CELL_X, CELL_Y = 21.5, 12.75
CANON_CELL = np.array([-CELL_X, CELL_Y])
HIVE_CENTER = np.array([0.0, CELL_Y])
ROBOT_DEPTH, ROBOT_WIDTH, ORIGIN_FROM_BACK = 17.48, 13.70, 7.598
ROBOT_FRONT = ROBOT_DEPTH - ORIGIN_FROM_BACK  # 9.88
BALL_R = 2.5  # assumed element radius for the synthetic wall bounce only

RES = 1.0  # density grid, inches
NG = int(round(2 * HALF / RES))
GC = -HALF + RES * (np.arange(NG) + 0.5)  # cell centres, same for x and y

COLORS = ["#f47230", "#6a4ce2", "#008a17", "#ec4647", "#f2a600"]  # categorical slots 2,7,6,8,4
MOMENTS = ["tip+1.5", "auto_end"]
KINDS = ["pollen", "nectar"]


# ---------------------------------------------------------------- fold
def scored_cell_side(hive, cell):
    """+1 if the scored cell is at x > 0 after the red->blue rotation, else -1."""
    blue_x = -1 if cell == "rear" else +1
    return blue_x if hive == "blue" else -blue_x


def fold(x, y, hive, cell):
    x, y = np.asarray(x, float), np.asarray(y, float)
    if hive == "red":
        x, y = -x, -y
    if scored_cell_side(hive, cell) > 0:
        x = -x
    return x, y


def unfold(x, y, hive, cell):
    x, y = np.asarray(x, float), np.asarray(y, float)
    if scored_cell_side(hive, cell) > 0:
        x = -x
    if hive == "red":
        x, y = -x, -y
    return x, y


def polar(pts):
    d = pts - CANON_CELL
    dist = np.hypot(d[:, 0], d[:, 1])
    bearing = np.degrees(np.arctan2(d[:, 1], -d[:, 0]))  # 0 = -x, + toward +y
    return dist, bearing


# ---------------------------------------------------------------- data
class Data:
    """Points per (moment, kind) with weights and tip index; tips listed per moment."""

    def __init__(self, rows, cell_is_up=False):
        self.tip_keys = []
        key_idx = {}
        self.recs = []
        for r in rows:
            hive = (r.get("hive") or r.get("alliance") or "").strip().lower()
            hive = {"b": "blue", "r": "red"}.get(hive, hive)
            cell = (r.get("cell") or "").strip().lower()
            if cell.startswith("aud"):
                cell = "audience"
            if hive not in ("blue", "red") or cell not in ("rear", "audience"):
                raise ValueError(f"bad hive/cell in row {r}")
            if cell_is_up:
                cell = "rear" if cell == "audience" else "audience"
            key = (r.get("event", ""), r.get("match", ""), r.get("alliance", ""), hive, cell, r.get("tip", ""))
            if key not in key_idx:
                key_idx[key] = len(self.tip_keys)
                self.tip_keys.append(key)
            moment = r["moment"].strip().lower().replace(" ", "")
            kind = r["kind"].strip().lower()
            conf = float(r.get("confidence") or 1.0)
            if kind == "none" or r.get("x_in", "") == "":
                self.recs.append((key_idx[key], moment, kind, np.nan, np.nan, 0.0))
                continue
            if conf <= 0:
                continue
            fx, fy = fold(float(r["x_in"]), float(r["y_in"]), hive, cell)
            self.recs.append((key_idx[key], moment, kind, float(fx), float(fy), conf))

    def tips_at(self, moment):
        return sorted({t for (t, m, *_rest) in self.recs if m == moment})

    def subset(self, moment, kind):
        tips = self.tips_at(moment)
        sel = [r for r in self.recs if r[1] == moment and r[2] == kind and r[5] > 0]
        pts = np.array([[r[3], r[4]] for r in sel]).reshape(-1, 2)
        w = np.array([r[5] for r in sel])
        tip_global = np.array([r[0] for r in sel], int)
        remap = {t: i for i, t in enumerate(tips)}
        tip = np.array([remap[t] for t in tip_global], int)
        return S(pts, w, tip, len(tips))


class S:
    def __init__(self, pts, w, tip, n_tips):
        self.pts, self.w, self.tip, self.n_tips = pts, w, tip, n_tips

    def resample(self, rng, n=None):
        n = self.n_tips if n is None else n
        pick = rng.integers(0, self.n_tips, n)
        P, W, T = [], [], []
        for j, t in enumerate(pick):
            m = self.tip == t
            P.append(self.pts[m]); W.append(self.w[m]); T.append(np.full(m.sum(), j))
        return S(np.concatenate(P) if P else np.zeros((0, 2)), np.concatenate(W) if W else np.zeros(0),
                 np.concatenate(T).astype(int) if T else np.zeros(0, int), n)

    def per_tip_counts(self, cell_mask_fn=None):
        c = np.zeros(self.n_tips)
        np.add.at(c, self.tip, 1.0)
        return c


def read_csv(path):
    with open(path, newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- KDE (separable Gaussian with wall reflection)
def k1d(grid, p, h):
    g = grid[:, None]
    k = np.exp(-0.5 * ((g - p[None, :]) / h) ** 2)
    k += np.exp(-0.5 * ((g - (2 * HALF - p[None, :])) / h) ** 2)
    k += np.exp(-0.5 * ((g - (-2 * HALF - p[None, :])) / h) ** 2)
    return k / (h * math.sqrt(2 * math.pi))


def kde_intensity(s, h):
    """Expected elements per square inch per tip on the grid, [iy, ix]."""
    if len(s.pts) == 0:
        return np.zeros((NG, NG))
    gx = k1d(GC, s.pts[:, 0], h)
    gy = k1d(GC, s.pts[:, 1], h)
    w = s.w * (len(s.w) / s.w.sum())  # confidence shapes the map; each point still counts as one element
    return (gy * w[None, :]) @ gx.T / s.n_tips


def kde_points(train_pts, train_w, at, h):
    kx = k1d(at[:, 0], train_pts[:, 0], h)
    ky = k1d(at[:, 1], train_pts[:, 1], h)
    return (kx * ky) @ train_w / train_w.sum()


def kde_cv_bandwidth(s, hs=None):
    hs = np.arange(1.5, 20.01, 0.5) if hs is None else hs
    best, scores = None, []
    for h in hs:
        kx = k1d(s.pts[:, 0], s.pts[:, 0], h)
        ky = k1d(s.pts[:, 1], s.pts[:, 1], h)
        K = kx * ky
        same = s.tip[:, None] == s.tip[None, :]
        K = np.where(same, 0.0, K)
        wo = np.where(same, 0.0, s.w[None, :])
        f = (K * s.w[None, :]).sum(1) / np.maximum(wo.sum(1), 1e-12)
        ll = float((s.w * np.log(np.maximum(f, 1e-300))).sum() / s.w.sum())
        scores.append(ll)
        if best is None or ll > best[1]:
            best = (h, ll)
    return best[0], list(zip(hs.tolist(), scores))


# ---------------------------------------------------------------- GMM (weighted EM, full covariance)
def mvn(X, mu, Sg):
    d = X - mu
    inv = np.linalg.inv(Sg)
    q = np.einsum("ni,ij,nj->n", d, inv, d)
    return np.exp(-0.5 * q) / (2 * math.pi * math.sqrt(np.linalg.det(Sg)))


def gmm_fit(X, w, K, rng, n_init=6, iters=300):
    best = None
    N = len(X)
    for _ in range(n_init):
        mu = X[rng.choice(N, K, replace=False, p=w / w.sum())]
        C0 = np.cov(X.T, aweights=w) + np.eye(2)
        Sg = np.array([C0] * K)
        pi = np.ones(K) / K
        prev = -np.inf
        for _ in range(iters):
            P = np.stack([pi[k] * mvn(X, mu[k], Sg[k]) for k in range(K)], 1) + 1e-300
            ll = float((w * np.log(P.sum(1))).sum())
            R = P / P.sum(1, keepdims=True) * w[:, None]
            Nk = R.sum(0) + 1e-9
            pi = Nk / Nk.sum()
            mu = (R.T @ X) / Nk[:, None]
            for k in range(K):
                d = X - mu[k]
                Sg[k] = (R[:, k, None] * d).T @ d / Nk[k] + np.eye(2) * 1.0
            if ll - prev < 1e-6 * abs(ll):
                break
            prev = ll
        if best is None or ll > best["ll"]:
            best = {"K": K, "pi": pi.copy(), "mu": mu.copy(), "S": Sg.copy(), "ll": ll}
    p = 6 * K - 1
    best["bic"] = -2 * best["ll"] + p * math.log(w.sum())
    return best


def gmm_grid_pdf(g):
    XX, YY = np.meshgrid(GC, GC)
    X = np.c_[XX.ravel(), YY.ravel()]
    f = sum(g["pi"][k] * mvn(X, g["mu"][k], g["S"][k]) for k in range(g["K"]))
    f = f.reshape(NG, NG)
    return f / (f.sum() * RES * RES)  # renormalized inside the field


def gmm_select(s, rng, kmax=4):
    fits = [gmm_fit(s.pts, s.w, K, rng) for K in range(1, kmax + 1) if K <= max(1, len(s.pts) // 8)]
    return min(fits, key=lambda g: g["bic"]), fits


def heldout_compare(s, h, K, rng, folds=5):
    """Mean held-out log density per point (folds of whole tips): KDE vs GMM."""
    tips = rng.permutation(s.n_tips)
    out = {"kde": [], "gmm": []}
    for f in range(folds):
        test_t = set(tips[f::folds].tolist())
        te = np.array([t in test_t for t in s.tip])
        if te.sum() == 0 or (~te).sum() < 10:
            continue
        Xtr, wtr, Xte, wte = s.pts[~te], s.w[~te], s.pts[te], s.w[te]
        fk = kde_points(Xtr, wtr, Xte, h)
        out["kde"].append(float((wte * np.log(np.maximum(fk, 1e-300))).sum() / wte.sum()))
        g = gmm_fit(Xtr, wtr, K, rng)
        gp = gmm_grid_pdf(g)
        ix = np.clip(((Xte[:, 0] + HALF) / RES).astype(int), 0, NG - 1)
        iy = np.clip(((Xte[:, 1] + HALF) / RES).astype(int), 0, NG - 1)
        out["gmm"].append(float((wte * np.log(np.maximum(gp[iy, ix], 1e-300))).sum() / wte.sum()))
    return {k: (float(np.mean(v)) if v else None) for k, v in out.items()}


# ---------------------------------------------------------------- obstacles and robot
def build_obstacle_raster(own_half=True, margin=0.5, res=0.5):
    n = int(round(2 * (HALF + 1) / res))
    c = -(HALF + 1) + res * (np.arange(n) + 0.5)
    XX, YY = np.meshgrid(c, c)
    bad = (np.abs(XX) > HALF - margin) | (np.abs(YY) > HALF - margin)
    # foot bars (both hives)
    bad |= (np.abs(XX) <= 19.47 + margin) & (np.abs(YY) >= 22.75 - margin) & (np.abs(YY) <= 24.73 + margin)
    # A-frame legs, plan view at robot height 18 in: foot (18.56, 23.81) to (10.78, 19.04), 1.14 in thick
    for sx in (-1, 1):
        for sy in (-1, 1):
            a = np.array([sx * 18.56, sy * 23.81]); b = np.array([sx * 10.78, sy * 19.04])
            ab = b - a
            t = np.clip(((XX - a[0]) * ab[0] + (YY - a[1]) * ab[1]) / (ab @ ab), 0, 1)
            dx = XX - (a[0] + t * ab[0]); dy = YY - (a[1] + t * ab[1])
            bad |= np.hypot(dx, dy) <= 0.57 + margin
    # flower stands: audience (x 66.05..70.85, y 20.5..26.3) and its three images
    stands = [(66.05, 70.85, 20.5, 26.3), (-26.3, -20.5, 66.05, 70.85), (-70.85, -66.05, -26.3, -20.5),
              (20.5, 26.3, -70.85, -66.05)]
    for x0, x1, y0, y1 in stands:
        bad |= (XX >= x0 - margin) & (XX <= x1 + margin) & (YY >= y0 - margin) & (YY <= y1 + margin)
    if own_half:
        bad |= YY < 0
    return {"bad": bad, "res": res, "lo": -(HALF + 1), "n": n, "stands": stands}


def outline_points(step=0.5):
    xs = np.arange(-ORIGIN_FROM_BACK, ROBOT_FRONT + 1e-9, step)
    ys = np.arange(-ROBOT_WIDTH / 2, ROBOT_WIDTH / 2 + 1e-9, step)
    pts = [np.c_[xs, np.full_like(xs, -ROBOT_WIDTH / 2)], np.c_[xs, np.full_like(xs, ROBOT_WIDTH / 2)],
           np.c_[np.full_like(ys, -ORIGIN_FROM_BACK), ys], np.c_[np.full_like(ys, ROBOT_FRONT), ys],
           np.c_[xs, np.zeros_like(xs)]]
    return np.concatenate(pts)


class Robot:
    def __init__(self, a):
        self.v, self.acc, self.omega = a.speed, a.accel, math.radians(a.turn_rate)
        self.iw = a.intake_width
        self.outline = outline_points()
        lat = np.linspace(-self.iw / 2, self.iw / 2, int(math.ceil(self.iw / 0.5)) + 1)
        self.intake = np.c_[np.full_like(lat, ROBOT_FRONT), lat]

    def t_leg(self, d):
        v, a = self.v, self.acc
        return d / v + v / a if d >= v * v / a else 2 * math.sqrt(d / a)

    def s_at(self, d, t):
        v, a = self.v, self.acc
        if d >= v * v / a:
            ta, da = v / a, v * v / (2 * a)
            tc = (d - 2 * da) / v
            if t <= ta:
                return 0.5 * a * t * t
            if t <= ta + tc:
                return da + v * (t - ta)
            u = t - ta - tc
            return min(d, da + v * tc + v * u - 0.5 * a * u * u)
        vp = math.sqrt(a * d); ta = vp / a
        if t <= ta:
            return 0.5 * a * t * t
        u = t - ta
        return min(d, d / 2 + vp * u - 0.5 * a * u * u)

    def simulate(self, start, wps, T, step=1.0):
        x, y, h = start
        t = 0.0
        poses = [np.array([[x, y, h]])]
        reached = []
        for wx, wy in wps:
            if t >= T - 1e-9:
                break
            dx, dy = wx - x, wy - y
            d = math.hypot(dx, dy)
            if d < 0.5:
                continue
            hb = math.atan2(dy, dx)
            dh = (hb - h + math.pi) % (2 * math.pi) - math.pi
            tt = abs(dh) / self.omega
            if t + tt > T:
                frac = (T - t) / tt
                a_ = h + dh * np.linspace(0, frac, max(2, int(abs(math.degrees(dh * frac)) / 5) + 2))
                poses.append(np.c_[np.full_like(a_, x), np.full_like(a_, y), a_])
                h += dh * frac; t = T
                break
            a_ = h + dh * np.linspace(0, 1, max(2, int(abs(math.degrees(dh)) / 5) + 2))
            poses.append(np.c_[np.full_like(a_, x), np.full_like(a_, y), a_])
            h = hb; t += tt
            td = self.t_leg(d)
            s = d if t + td <= T else self.s_at(d, T - t)
            ss = np.linspace(0, s, max(2, int(math.ceil(s / step)) + 1))
            poses.append(np.c_[x + ss * math.cos(h), y + ss * math.sin(h), np.full_like(ss, h)])
            x += s * math.cos(h); y += s * math.sin(h)
            t = min(T, t + td)
            reached.append((x, y, math.degrees(h), t))
            if s < d - 1e-6:
                break
        return np.concatenate(poses), reached, t

    @staticmethod
    def to_world(poses, local):
        c, s_ = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        X = poses[:, 0:1] + c * local[None, :, 0] - s_ * local[None, :, 1]
        Y = poses[:, 1:2] + s_ * local[None, :, 0] + c * local[None, :, 1]
        return X.ravel(), Y.ravel()

    def collides(self, poses, obs):
        X, Y = self.to_world(poses, self.outline)
        ix = np.floor((X - obs["lo"]) / obs["res"]).astype(int)
        iy = np.floor((Y - obs["lo"]) / obs["res"]).astype(int)
        if (ix < 0).any() or (iy < 0).any() or (ix >= obs["n"]).any() or (iy >= obs["n"]).any():
            return True
        return bool(obs["bad"][iy, ix].any())

    def swept_cells(self, poses):
        X, Y = self.to_world(poses, self.intake)
        ix = np.clip(np.floor((X + HALF) / RES).astype(int), 0, NG - 1)
        iy = np.clip(np.floor((Y + HALF) / RES).astype(int), 0, NG - 1)
        return np.unique(iy * NG + ix)


# ---------------------------------------------------------------- path search
def path_value(robot, obs, lam_flat, start, wps, T):
    poses, reached, _ = robot.simulate(start, wps, T)
    if robot.collides(poses, obs):
        return -1e3, None, poses, reached
    cells = robot.swept_cells(poses)
    return float(lam_flat[cells].sum() * RES * RES), cells, poses, reached


def search_paths(robot, obs, lam, start, T, rng, n_rand=500, n_refine=8, kmax=3, n_keep=4):
    lam_flat = lam.ravel()
    p = lam_flat / lam_flat.sum()
    reach = robot.v * T + 10

    def draw(k):
        w = []
        for _ in range(k):
            if rng.random() < 0.7:
                c = rng.choice(lam_flat.size, p=p)
                w.append((GC[c % NG] + rng.uniform(-3, 3), GC[c // NG] + rng.uniform(-3, 3)))
            else:
                w.append((start[0] + rng.uniform(-reach, reach), start[1] + rng.uniform(-reach, reach)))
        return np.clip(np.array(w), -HALF + 2, HALF - 2)

    cands = []
    for k in range(1, kmax + 1):
        pool = []
        for _ in range(n_rand):
            wps = draw(k)
            val = path_value(robot, obs, lam_flat, start, wps, T)[0]
            pool.append((val, wps))
        pool.sort(key=lambda z: -z[0])
        for val, wps in pool[:n_refine]:
            if val <= 0:
                continue
            f = lambda v_: -path_value(robot, obs, lam_flat, start, v_.reshape(-1, 2), T)[0]
            x0 = wps.ravel()
            simplex = np.vstack([x0] + [x0 + 6.0 * np.eye(len(x0))[i] for i in range(len(x0))])
            r = minimize(f, x0, method="Nelder-Mead",
                         options={"initial_simplex": simplex, "maxiter": 250, "xatol": 0.3, "fatol": 1e-3})
            best = r.x.reshape(-1, 2) if -r.fun >= val else wps
            v, cells, poses, reached = path_value(robot, obs, lam_flat, start, best, T)
            if cells is not None:
                cands.append({"k": k, "value": v, "wps": best, "cells": cells, "poses": poses, "reached": reached})
    cands.sort(key=lambda c: -c["value"])
    keep = []
    for c in cands:
        cs = set(c["cells"].tolist())
        if all(len(cs & set(o["cells"].tolist())) / len(cs | set(o["cells"].tolist())) < 0.6 for o in keep):
            keep.append(c)
        if len(keep) >= n_keep:
            break
    return keep


def tip_counts_in_cells(s, cells, cap):
    """Per-tip weighted count of points whose grid cell is swept; raw and capped at the hold capacity."""
    if len(s.pts) == 0:
        z = np.zeros(s.n_tips)
        return z, z
    ix = np.clip(((s.pts[:, 0] + HALF) / RES).astype(int), 0, NG - 1)
    iy = np.clip(((s.pts[:, 1] + HALF) / RES).astype(int), 0, NG - 1)
    hit = np.isin(iy * NG + ix, cells)
    c = np.zeros(s.n_tips)
    np.add.at(c, s.tip[hit], 1.0)
    return c, np.minimum(c, cap)


# ---------------------------------------------------------------- summaries
def polar_summary(s, rng, nboot):
    if len(s.pts) == 0:
        return {}
    dist, br = polar(s.pts)

    def stats(dd, bb, ww):
        o = np.argsort(dd); cw = np.cumsum(ww[o]) / ww.sum()
        q = lambda p_: float(dd[o][np.searchsorted(cw, p_)])
        mb = math.degrees(math.atan2((ww * np.sin(np.radians(bb))).sum(), (ww * np.cos(np.radians(bb))).sum()))
        R = math.hypot((ww * np.sin(np.radians(bb))).sum(), (ww * np.cos(np.radians(bb))).sum()) / ww.sum()
        return q(0.1), q(0.5), q(0.9), mb, math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-9)))))

    d10, d50, d90, mb, csd = stats(dist, br, s.w)
    bs = []
    for _ in range(nboot):
        r = s.resample(rng)
        if len(r.pts) > 3:
            dd, bb = polar(r.pts); bs.append(stats(dd, bb, r.w))
    bs = np.array(bs)
    pt = s.per_tip_counts()
    return {"n_points": int(len(s.pts)), "n_tips": s.n_tips,
            "per_tip_count_mean": float(pt.mean()), "per_tip_count_sd": float(pt.std(ddof=1)) if s.n_tips > 1 else None,
            "dist_p10": d10, "dist_median": d50, "dist_p90": d90,
            "dist_median_ci90": [float(np.percentile(bs[:, 1], 5)), float(np.percentile(bs[:, 1], 95))],
            "bearing_mean_deg": mb,
            "bearing_mean_ci90": [float(np.percentile(bs[:, 3], 5)), float(np.percentile(bs[:, 3], 95))],
            "bearing_circ_sd_deg": csd}


def region_counts(s, boots_tips, width, rng, nboot):
    edges = np.arange(-HALF, HALF + width - 1e-9, width)
    edges[-1] = HALF
    nb = len(edges) - 1

    def counts(ss):
        if len(ss.pts) == 0:
            return np.zeros((nb, nb)), np.zeros((nb, nb))
        ix = np.clip(np.searchsorted(edges, ss.pts[:, 0]) - 1, 0, nb - 1)
        iy = np.clip(np.searchsorted(edges, ss.pts[:, 1]) - 1, 0, nb - 1)
        c = np.zeros((nb, nb)); np.add.at(c, (iy, ix), 1.0)
        anyt = np.zeros((ss.n_tips, nb, nb)); anyt[ss.tip, iy, ix] = 1
        return c / ss.n_tips, anyt.mean(0)

    mean, frac = counts(s)
    bs = np.array([counts(s.resample(rng))[0] for _ in range(nboot)])
    rows = []
    for iy in range(nb):
        for ix in range(nb):
            if mean[iy, ix] > 0:
                rows.append({"x0": edges[ix], "x1": edges[ix + 1], "y0": edges[iy], "y1": edges[iy + 1],
                             "mean_per_tip": mean[iy, ix], "ci05": np.percentile(bs[:, iy, ix], 5),
                             "ci95": np.percentile(bs[:, iy, ix], 95), "frac_tips_with_any": frac[iy, ix]})
    rows.sort(key=lambda r: -r["mean_per_tip"])
    return rows


def l1_shape(a, b):
    sa, sb = a.sum(), b.sum()
    if sa <= 0 or sb <= 0:
        return 2.0
    return float(np.abs(a / sa - b / sb).sum())


# ---------------------------------------------------------------- plotting
def draw_field(ax, obs, start=None, zoom=None):
    ax.add_patch(Rectangle((-HALF, -HALF), 2 * HALF, 2 * HALF, fill=False, lw=1.0, ec="#666666"))
    for sy in (-1, 1):
        ax.add_patch(Rectangle((-19.47, min(sy * 22.75, sy * 24.73)), 38.94, 1.98, fc="#666666", ec="none"))
        for sx in (-1, 1):
            ax.plot([sx * 18.56, sx * 10.78], [sy * 23.81, sy * 19.04], color="#666666", lw=1.5)
    for x0, x1, y0, y1 in obs["stands"]:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#666666", ec="none"))
    ax.axhline(0, color="#999999", lw=0.6, ls="--")
    for cx, cy in [(-CELL_X, CELL_Y), (CELL_X, CELL_Y)]:
        ax.plot(cx, cy, marker="s", ms=5, mfc="white", mec="#191919")
    ax.annotate("scored cell", CANON_CELL, xytext=(4, 6), textcoords="offset points", fontsize=7, color="#191919")
    if start is not None:
        draw_robot(ax, start, ec="#191919", lw=1.2)
    ax.set_aspect("equal")
    lim = zoom or (-HALF - 1, HALF + 1, -HALF - 1, HALF + 1)
    ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3])
    ax.tick_params(labelsize=7, colors="#666666")
    for sp in ax.spines.values():
        sp.set_visible(False)


def draw_robot(ax, pose, ec, lw=1.0, ls="-"):
    x, y, h = pose
    loc = np.array([[-ORIGIN_FROM_BACK, -ROBOT_WIDTH / 2], [ROBOT_FRONT, -ROBOT_WIDTH / 2],
                    [ROBOT_FRONT, ROBOT_WIDTH / 2], [-ORIGIN_FROM_BACK, ROBOT_WIDTH / 2]])
    c, s_ = math.cos(h), math.sin(h)
    P = np.c_[x + c * loc[:, 0] - s_ * loc[:, 1], y + s_ * loc[:, 0] + c * loc[:, 1]]
    ax.add_patch(Polygon(P, closed=True, fill=False, ec=ec, lw=lw, ls=ls))
    ax.plot([x + c * ROBOT_FRONT - s_ * 4, x + c * ROBOT_FRONT + s_ * 4],
            [y + s_ * ROBOT_FRONT + c * 4, y + s_ * ROBOT_FRONT - c * 4], color=ec, lw=2.5)


def zoom_box(lams, start):
    m = sum(lams)
    ys, xs = np.nonzero(m > m.max() * 0.02)
    x0, x1 = min(GC[xs].min(), start[0]) - 18, max(GC[xs].max(), start[0]) + 18
    y0, y1 = min(GC[ys].min(), start[1]) - 18, max(GC[ys].max(), start[1]) + 18
    return (max(x0, -HALF - 1), min(x1, HALF + 1), max(y0, -HALF - 1), min(y1, HALF + 1))


def show_density(ax, lam, vmax=None):
    return ax.imshow(lam, origin="lower", extent=(-HALF, HALF, -HALF, HALF), cmap="Blues",
                     vmin=0, vmax=vmax or lam.max(), interpolation="nearest")


# ---------------------------------------------------------------- main analysis
def analyse(data, a, out, truth=None, truth_fn=None):
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    obs = build_obstacle_raster(own_half=not a.allow_red_half)
    robot = Robot(a)
    sx, sy, sh = a.start.split(",")
    sx, sy = float(sx), float(sy)
    sh = math.atan2(CANON_CELL[1] - sy, CANON_CELL[0] - sx) if sh.strip() == "auto" else math.radians(float(sh))
    start = (sx, sy, sh)
    if robot.collides(np.array([start]), obs):
        print("WARNING: the start pose touches an obstacle in the model", file=sys.stderr)
    summary = {"frame": "canonical = blue field frame, blue hive rear cell (-21.5, 12.75) scored and tipped",
               "start_pose": [sx, sy, math.degrees(sh)],
               "robot": {"intake_width": a.intake_width, "speed": a.speed, "accel": a.accel,
                         "turn_rate_deg_s": a.turn_rate, "capacity": a.capacity, "own_half_only": not a.allow_red_half},
               "models": {}, "paths": {}, "stability": {}}
    fits = {}
    for moment in MOMENTS:
        if not data.tips_at(moment):
            continue
        for kind in KINDS:
            s = data.subset(moment, kind)
            if len(s.pts) < 5:
                continue
            t0 = time.time()
            h, cvcurve = kde_cv_bandwidth(s)
            lam = kde_intensity(s, h)
            g, gall = gmm_select(s, rng)
            lam_g = gmm_grid_pdf(g) * len(s.pts) / s.n_tips
            cmp_ = heldout_compare(s, h, g["K"], rng)
            boots = np.array([kde_intensity(s.resample(rng), h) for _ in range(a.boot)])
            lo, hi = np.percentile(boots, 5, axis=0), np.percentile(boots, 95, axis=0)
            pol = polar_summary(s, rng, a.boot)
            reg = region_counts(s, None, a.intake_width, rng, a.boot)
            tag = f"{moment.replace('+', 'p')}_{kind}"
            with open(os.path.join(out, f"regions_{tag}.csv"), "w", newline="") as f:
                wr = csv.DictWriter(f, fieldnames=list(reg[0].keys()) if reg else ["x0"])
                wr.writeheader()
                for r in reg:
                    wr.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
            np.savez_compressed(os.path.join(out, f"density_{tag}.npz"), grid_centres=GC, kde=lam, gmm=lam_g,
                                boot_p05=lo, boot_p95=hi, bandwidth=h)
            m = {"n_tips": s.n_tips, "n_points": int(len(s.pts)), "kde_bandwidth_in": h,
                 "gmm_K_by_bic": g["K"], "gmm_bic": {str(x["K"]): round(x["bic"], 1) for x in gall},
                 "heldout_loglik_per_point": cmp_, "polar": pol,
                 "top_regions": [{k: round(v, 2) for k, v in r.items()} for r in reg[:5]]}
            if truth is not None and (moment, kind) in truth:
                tl = truth[(moment, kind)]
                inside = (tl >= lo) & (tl <= hi)
                big = tl > 0.05 * tl.max()
                m["recovery"] = {"L1_shape_kde_vs_truth": l1_shape(lam, tl), "L1_shape_gmm_vs_truth": l1_shape(lam_g, tl),
                                 "per_tip_count_fit": float(lam.sum()), "per_tip_count_truth": float(tl.sum()),
                                 "boot90_band_covers_truth_frac": float(inside[big].mean())}
                if truth_fn is not None:
                    m["recovery"]["truth_polar"] = truth_fn["polar"][(moment, kind)]
            summary["models"][f"{moment}/{kind}"] = m
            fits[(moment, kind)] = dict(s=s, h=h, lam=lam, lam_g=lam_g, boots=boots, lo=lo, hi=hi, g=g)
            print(f"[{moment}/{kind}] tips {s.n_tips} pts {len(s.pts)} h {h:.1f} in, GMM K {g['K']}, "
                  f"held-out kde {cmp_['kde']} gmm {cmp_['gmm']} ({time.time() - t0:.1f} s)")

            # density figure
            zb = zoom_box([lam], start)
            fig, axs = plt.subplots(1, 3, figsize=(13, 4.6))
            im = show_density(axs[0], lam); draw_field(axs[0], obs, zoom=zb)
            axs[0].scatter(s.pts[:, 0], s.pts[:, 1], s=6, c="#f47230", lw=0)
            axs[0].set_title(f"KDE, h = {h:.1f} in, {s.n_tips} tips, {len(s.pts)} points", fontsize=9)
            show_density(axs[1], lam_g, lam.max()); draw_field(axs[1], obs, zoom=zb)
            axs[1].set_title(f"Gaussian mixture, K = {g['K']} (BIC)", fontsize=9)
            rel = np.where(lam > 0.05 * lam.max(), (hi - lo) / np.maximum(lam, 1e-12), np.nan)
            im3 = axs[2].imshow(rel, origin="lower", extent=(-HALF, HALF, -HALF, HALF), cmap="Greys", vmin=0, vmax=3)
            draw_field(axs[2], obs, zoom=zb)
            axs[2].set_title("bootstrap 90 % band width / estimate (tips resampled)", fontsize=9)
            fig.colorbar(im, ax=axs[:2], shrink=0.8, label="elements per sq in per tip")
            fig.colorbar(im3, ax=axs[2], shrink=0.8)
            fig.suptitle(f"{moment} {kind}: landing intensity, canonical frame (blue field, blue rear cell tipped)", fontsize=10)
            fig.savefig(os.path.join(out, f"density_{tag}.png"), dpi=130); plt.close(fig)

    # ---------------- paths
    pm = (a.path_moment, "pollen")
    if pm not in fits:
        print("no pollen data at", a.path_moment); json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1)
        return summary
    F = fits[pm]
    s = F["s"]
    budgets = [float(b) for b in a.budgets.split(",")]
    best_for_stab = None
    path_rows = []
    for T in budgets:
        t0 = time.time()
        keep = search_paths(robot, obs, F["lam"], start, T, rng, n_rand=a.n_rand)
        res = []
        for i, c in enumerate(keep):
            bvals = np.array([b.ravel()[c["cells"]].sum() for b in F["boots"]])
            raw, cap = tip_counts_in_cells(s, c["cells"], a.capacity)
            r = {"rank": i + 1, "budget_s": T, "n_waypoints": c["k"],
                 "waypoints_blue_rear_tip": [[round(p[0], 1), round(p[1], 1), round(p[2], 0)] for p in c["reached"]],
                 "waypoints_blue_audience_tip": [[round(-p[0], 1), round(p[1], 1), round((180 - p[2] + 180) % 360 - 180, 0)]
                                                 for p in c["reached"]],
                 "expected_swept": round(c["value"], 2),
                 "expected_swept_boot90": [round(float(np.percentile(bvals, 5)), 2), round(float(np.percentile(bvals, 95)), 2)],
                 "per_tip_swept_mean": round(float(raw.mean()), 2),
                 "per_tip_swept_p10_p90": [round(float(np.percentile(raw, 10)), 1), round(float(np.percentile(raw, 90)), 1)],
                 "per_tip_capped_mean": round(float(cap.mean()), 2),
                 "frac_tips_zero": round(float((raw < 0.5).mean()), 2)}
            if a._truth_lams is not None:
                r["truth_expected_swept"] = round(float(a._truth_lams[pm].ravel()[c["cells"]].sum()), 2)
            res.append(r); path_rows.append(r)
            c["row"] = r
        if a._truth_lams is not None:
            tk = search_paths(robot, obs, a._truth_lams[pm], start, T, rng, n_rand=a.n_rand, n_keep=1)
            summary["paths"][f"truth_optimal_{T:g}s"] = round(tk[0]["value"], 2) if tk else None
        summary["paths"][f"{T:g}s"] = res
        if best_for_stab is None or abs(T - 3.0) < abs(best_for_stab[0] - 3.0):
            best_for_stab = (T, keep[0] if keep else None)
        print(f"paths {T:g} s: " + "; ".join(f"#{r['rank']} {r['expected_swept']} {r['expected_swept_boot90']}" for r in res)
              + f" ({time.time() - t0:.1f} s)")

        fig, ax = plt.subplots(figsize=(7.5, 6.5))
        im = show_density(ax, F["lam"])
        zb = zoom_box([F["lam"]], start)
        draw_field(ax, obs, start=start, zoom=zb)
        for i, c in enumerate(keep):
            col = COLORS[i % len(COLORS)]
            m_ = np.zeros(NG * NG); m_[c["cells"]] = 1
            ax.contour(GC, GC, m_.reshape(NG, NG), levels=[0.5], colors=[col], linewidths=0.8)
            ax.plot(c["poses"][:, 0], c["poses"][:, 1], color=col, lw=2,
                    label=f"#{i + 1}: {c['row']['expected_swept']:.1f} expected "
                          f"[{c['row']['expected_swept_boot90'][0]:.1f}-{c['row']['expected_swept_boot90'][1]:.1f}], "
                          f"{c['row']['per_tip_capped_mean']:.1f} capped at {a.capacity:g}")
            draw_robot(ax, tuple(c["poses"][-1]), ec=col, lw=1.0, ls="--")
            for p in c["reached"]:
                ax.plot(p[0], p[1], "o", ms=4, color=col)
        ax.scatter(s.pts[:, 0], s.pts[:, 1], s=4, c="#191919", lw=0, alpha=0.35)
        ax.legend(fontsize=7, loc="best", frameon=False)
        fig.colorbar(im, ax=ax, shrink=0.75, label="pollen per sq in per tip")
        ax.set_title(f"Open-loop sweep paths, {T:g} s budget, {a.path_moment} pollen density\n"
                     f"blue frame, blue rear cell tipped; outline = intake swept area; dashed = end pose", fontsize=9)
        fig.tight_layout(); fig.savefig(os.path.join(out, f"paths_{T:g}s.png"), dpi=130); plt.close(fig)

    with open(os.path.join(out, "paths.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["budget_s", "rank", "n_waypoints", "waypoints_blue_rear_tip(x,y,heading_deg)",
                     "waypoints_blue_audience_tip", "expected_swept", "boot05", "boot95", "per_tip_mean",
                     "per_tip_capped_mean", "frac_tips_zero"])
        for r in path_rows:
            wr.writerow([r["budget_s"], r["rank"], r["n_waypoints"], json.dumps(r["waypoints_blue_rear_tip"]),
                         json.dumps(r["waypoints_blue_audience_tip"]), r["expected_swept"], *r["expected_swept_boot90"],
                         r["per_tip_swept_mean"], r["per_tip_capped_mean"], r["frac_tips_zero"]])

    # ---------------- stability vs number of tips
    if best_for_stab[1] is not None:
        cells = best_for_stab[1]["cells"]
        full_v = float(F["lam"].ravel()[cells].sum())
        ns = [n for n in (3, 5, 8, 10, 15, 20, 25, 30, 40, 50, 60) if n <= s.n_tips]
        rows = []
        for n in ns:
            L, V = [], []
            for _ in range(a.stab_reps):
                r = s.resample(rng, n)
                lm = kde_intensity(r, F["h"])
                L.append(l1_shape(lm, F["lam"])); V.append(lm.ravel()[cells].sum())
            V = np.array(V)
            rows.append({"n_tips": n, "L1_median": float(np.median(L)), "L1_p90": float(np.percentile(L, 90)),
                         "path_rel_halfwidth90": float((np.percentile(V, 95) - np.percentile(V, 5)) / 2 / full_v)})
        truth_rows = None
        if a._truth_sampler is not None:
            truth_rows = []
            tl = a._truth_lams[pm]
            tv = float(tl.ravel()[cells].sum())
            for n in (3, 5, 8, 10, 15, 20, 25, 30, 40, 50, 60):
                L, V = [], []
                for _ in range(a.stab_reps):
                    r = a._truth_sampler(n, pm)
                    lm = kde_intensity(r, F["h"])
                    L.append(l1_shape(lm, tl)); V.append(lm.ravel()[cells].sum())
                V = np.array(V)
                truth_rows.append({"n_tips": n, "L1_median": float(np.median(L)), "L1_p90": float(np.percentile(L, 90)),
                                   "path_rel_halfwidth90": float((np.percentile(V, 95) - np.percentile(V, 5)) / 2 / tv)})
        crit = lambda rr: next((x["n_tips"] for x in rr if x["L1_median"] <= a.l1_ok and x["path_rel_halfwidth90"] <= a.rel_ok), None)
        summary["stability"] = {"path_budget_s": best_for_stab[0], "criterion": f"median L1 shape distance <= {a.l1_ok} "
                                f"and 90 % half-width of the best path's expected count <= {a.rel_ok:.0%}",
                                "bootstrap_m_of_n": rows, "min_tips_bootstrap": crit(rows)}
        if truth_rows:
            summary["stability"]["fresh_draws_from_truth"] = truth_rows
            summary["stability"]["min_tips_truth"] = crit(truth_rows)
        fig, axs = plt.subplots(1, 2, figsize=(10, 3.8))
        for rr, lab, col in [(rows, "tip bootstrap from the data", "#257de0"), (truth_rows, "fresh tips from the generator", "#f47230")]:
            if not rr:
                continue
            n_ = [x["n_tips"] for x in rr]
            axs[0].plot(n_, [x["L1_median"] for x in rr], "-o", color=col, ms=4, lw=2, label=lab)
            axs[0].fill_between(n_, 0, [x["L1_p90"] for x in rr], color=col, alpha=0.12)
            axs[1].plot(n_, [100 * x["path_rel_halfwidth90"] for x in rr], "-o", color=col, ms=4, lw=2, label=lab)
        axs[0].axhline(a.l1_ok, color="#666666", ls="--", lw=1); axs[1].axhline(100 * a.rel_ok, color="#666666", ls="--", lw=1)
        axs[0].set_xlabel("tips in the map"); axs[0].set_ylabel("L1 distance of map shape (0 = same, 2 = disjoint)")
        axs[1].set_xlabel("tips in the map"); axs[1].set_ylabel("best path expected count: 90 % half-width, %")
        axs[0].set_title("Map shape vs reference (shade: up to 90th pct)", fontsize=9)
        axs[1].set_title(f"Best {best_for_stab[0]:g} s path's expected pollen", fontsize=9)
        for ax_ in axs:
            ax_.legend(fontsize=8, frameon=False); ax_.set_ylim(bottom=0)
            for sp in ("top", "right"):
                ax_.spines[sp].set_visible(False)
        fig.tight_layout(); fig.savefig(os.path.join(out, "stability.png"), dpi=130); plt.close(fig)
        print("stability:", summary["stability"].get("min_tips_bootstrap"), summary["stability"].get("min_tips_truth"))

    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, default=float)
    return summary


# ---------------------------------------------------------------- synthetic generator
def bounce(v):
    lim = HALF - BALL_R
    v = np.where(v > lim, 2 * lim - v, v)
    return np.where(v < -lim, -2 * lim - v, v)


def synth_canonical(rng, n_tips):
    """Canonical-frame spills. Returns list of (tip, moment, kind, x, y). Correlation within a tip via a
    shared bearing offset, distance scale and lateral shift."""
    out = []
    for t in range(n_tips):
        th0 = rng.normal(0, math.radians(12)); s0 = math.exp(rng.normal(0, 0.15)); lat0 = rng.normal(0, 3)
        n_p = rng.integers(6, 11); n_n = rng.choice(4, p=[0.1, 0.2, 0.3, 0.4])
        for kind, n in (("pollen", n_p), ("nectar", n_n)):
            d = (8 + 32 * rng.beta(2, 2.5, n)) * s0 * (0.75 if kind == "nectar" else 1.0)
            th = th0 + rng.normal(0, math.radians(18), n)
            x = bounce(CANON_CELL[0] - d * np.cos(th)); y = bounce(CANON_CELL[1] + d * np.sin(th) + lat0)
            de = d * 1.3 + np.abs(rng.normal(0, 5, n)); te = th + rng.normal(0, math.radians(10), n)
            xe = bounce(CANON_CELL[0] - de * np.cos(te)); ye = bounce(CANON_CELL[1] + de * np.sin(te) + lat0)
            for i in range(n):
                out.append((t, "tip+1.5", kind, x[i], y[i]))
                out.append((t, "auto_end", kind, xe[i], ye[i]))
    return out


def run_synthetic(a):
    rng = np.random.default_rng(a.seed + 1)
    out = a.out or os.path.join("robot-logs", "field-study", "model_synthetic")
    os.makedirs(out, exist_ok=True)
    # truth intensity from many tips
    big = synth_canonical(np.random.default_rng(999), 20000)
    truth, tpolar = {}, {}
    for mo in MOMENTS:
        for k in KINDS:
            P = np.array([[r[3], r[4]] for r in big if r[1] == mo and r[2] == k])
            H, _, _ = np.histogram2d(P[:, 1], P[:, 0], bins=NG, range=[[-HALF, HALF], [-HALF, HALF]])
            truth[(mo, k)] = H / 20000 / (RES * RES)
            dd, bb = polar(P)
            tpolar[(mo, k)] = {"dist_median": float(np.median(dd)), "bearing_mean_deg": float(np.degrees(np.arctan2(
                np.sin(np.radians(bb)).mean(), np.cos(np.radians(bb)).mean()))), "per_tip_count_mean": len(P) / 20000}
    a._truth_lams = truth

    def sampler(n, pm):
        recs = synth_canonical(rng, n)
        P = np.array([[r[3], r[4]] for r in recs if (r[1], r[2]) == pm]).reshape(-1, 2)
        T_ = np.array([r[0] for r in recs if (r[1], r[2]) == pm], int)
        return S(P, np.ones(len(P)), T_, n)

    a._truth_sampler = sampler
    # 30 observed tips -> real-looking CSV in actual field coordinates
    recs = synth_canonical(rng, a.n_tips)
    tipinfo = []
    for t in range(a.n_tips):
        hive = rng.choice(["blue", "red"]); cell = rng.choice(["rear", "audience"])
        tipinfo.append((f"SYN{t // 10}", f"Q{t + 1}", hive, hive, cell))
    path = os.path.join(out, "synthetic_landings.csv")
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["event", "match", "alliance", "hive", "cell", "moment", "kind", "x_in", "y_in", "confidence"])
        for t, mo, k, x, y in recs:
            ev, ma, al, hv, ce = tipinfo[t]
            ux, uy = unfold(x + rng.normal(0, 1.0), y + rng.normal(0, 1.0), hv, ce)
            wr.writerow([ev, ma, al, hv, ce, mo, k, round(float(ux), 1), round(float(uy), 1), round(rng.uniform(0.7, 1.0), 2)])
    # round-trip check of the fold
    xs_, ys_ = rng.uniform(-70, 70, 50), rng.uniform(-70, 70, 50)
    for hv in ("blue", "red"):
        for ce in ("rear", "audience"):
            fx, fy = fold(*unfold(xs_, ys_, hv, ce), hv, ce)
            assert np.allclose(fx, xs_) and np.allclose(fy, ys_)
    data = Data(read_csv(path))
    summ = analyse(data, a, out, truth=truth, truth_fn={"polar": tpolar})
    # recovery figure
    fig, axs = plt.subplots(2, 4, figsize=(15, 7.5))
    obs = build_obstacle_raster(own_half=False)
    for j, (mo, k) in enumerate([(m_, k_) for m_ in MOMENTS for k_ in KINDS]):
        npz = os.path.join(out, f"density_{mo.replace('+', 'p')}_{k}.npz")
        if not os.path.exists(npz):
            continue
        fit = np.load(npz)["kde"]
        tl = truth[(mo, k)]
        vmax = max(tl.max(), fit.max())
        zb = zoom_box([tl], (-50, 20, 0))
        show_density(axs[0, j], tl, vmax); draw_field(axs[0, j], obs, zoom=zb)
        show_density(axs[1, j], fit, vmax); draw_field(axs[1, j], obs, zoom=zb)
        rec = summ["models"][f"{mo}/{k}"]["recovery"]
        axs[0, j].set_title(f"TRUTH (simulated) {mo} {k}\n{rec['per_tip_count_truth']:.1f} per tip", fontsize=9)
        axs[1, j].set_title(f"KDE from {a.n_tips} synthetic tips: {rec['per_tip_count_fit']:.1f} per tip\n"
                            f"L1 shape {rec['L1_shape_kde_vs_truth']:.2f}, band covers {rec['boot90_band_covers_truth_frac']:.0%}",
                            fontsize=9)
    fig.suptitle("Synthetic test (SIMULATED data): generating intensity vs recovered, canonical frame", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(out, "recovery_synthetic.png"), dpi=120); plt.close(fig)
    print("outputs in", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["fit", "synthetic"])
    ap.add_argument("--csv")
    ap.add_argument("--out")
    ap.add_argument("--cell-is-up", action="store_true", help="the CSV's cell column names the cell that came UP")
    ap.add_argument("--start", default="-55.6,26.2,auto", help="x,y,heading_deg|auto (blue frame, rear-cell tip); "
                    "default Daryl's rear launch spot facing the cell")
    ap.add_argument("--budgets", default="2,3,4")
    ap.add_argument("--path-moment", default="tip+1.5")
    ap.add_argument("--speed", type=float, default=30.0, help="in/s while sweeping")
    ap.add_argument("--accel", type=float, default=60.0, help="in/s^2")
    ap.add_argument("--turn-rate", type=float, default=180.0, help="deg/s, turns in place")
    ap.add_argument("--intake-width", type=float, default=ROBOT_WIDTH)
    ap.add_argument("--capacity", type=float, default=4)
    ap.add_argument("--allow-red-half", action="store_true")
    ap.add_argument("--boot", type=int, default=200)
    ap.add_argument("--stab-reps", type=int, default=100)
    ap.add_argument("--n-rand", type=int, default=400)
    ap.add_argument("--n-tips", type=int, default=30)
    ap.add_argument("--l1-ok", type=float, default=0.35)
    ap.add_argument("--rel-ok", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    a._truth_lams = None; a._truth_sampler = None
    if a.mode == "synthetic":
        run_synthetic(a)
    else:
        if not a.csv:
            ap.error("--csv is required for fit")
        out = a.out or os.path.join("robot-logs", "field-study", "model_real")
        analyse(Data(read_csv(a.csv), a.cell_is_up), a, out)
        print("outputs in", out)


if __name__ == "__main__":
    main()
