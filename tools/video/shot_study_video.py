"""Shot Consistency Test video: track every pollen of every salvo in a slow-motion phone video.

Usage: python tools/video/shot_study_video.py <run log> <video> [--offset S] [--slow N] [--out DIR]

The salvo times come from the run log's "SALVO started" lines; the video is matched to them by
video_t = (log_t - offset) * slow (slow = capture fps / playback fps, from the file's
com.android.capture.fps tag). Without --offset the first pollen seen in flight is matched to the
first salvo. Each salvo's frames are registered to the first salvo's (the phone moved), the yellow
pollen in the air are found and linked frame to frame into tracks, ordered by launch, and for each
the apex (highest point) is measured in reference-frame pixels (y down: a SMALLER apex_y = a higher
shot). Writes <out>/tracks.csv, <out>/salvos.csv and a picture per salvo with the tracks drawn.
Built 2026-12-10 for the pollen study (191730_bringup.log); measurements are pixels, not inches.
"""
import argparse, csv, json, os, re, subprocess, sys
import numpy as np
from scipy import ndimage

SCALE = 2          # frames are halved
TOP, BOTTOM = 0, 1100   # full-resolution rows that hold the flight (the floor is below)


def probe(video):
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "stream=width,height,r_frame_rate:stream_tags:format_tags",
                          "-of", "json", video], capture_output=True, text=True).stdout
    j = json.loads(out)
    cap = None
    for s in j["streams"]:
        for k, v in (s.get("tags") or {}).items():
            if "capture.fps" in k: cap = float(v)
    for k, v in (j.get("format", {}).get("tags") or {}).items():
        if "capture.fps" in k: cap = float(v)
    v = [s for s in j["streams"] if s.get("width")][0]
    num, den = v["r_frame_rate"].split("/")
    return cap, float(num) / float(den)


def frames(video, t0, dur, fps):
    w, h = 1080 // SCALE, (BOTTOM - TOP) // SCALE
    cmd = ["ffmpeg", "-v", "error", "-ss", f"{t0:.3f}", "-i", video, "-t", f"{dur:.3f}",
           "-vf", f"crop=1080:{BOTTOM-TOP}:0:{TOP},scale={w}:{h}", "-pix_fmt", "rgb24", "-f", "rawvideo", "-"]
    raw = subprocess.run(cmd, capture_output=True).stdout
    a = np.frombuffer(raw, dtype=np.uint8)
    return a.reshape(-1, h, w, 3)


def yellow(f):
    r, g, b = f[..., 0].astype(int), f[..., 1].astype(int), f[..., 2].astype(int)
    return (r > 150) & (g > 125) & (b < 110) & (r - b > 80) & (g - b > 50)


def shift(ref, img):
    """Translation of img against ref (pixels, half scale) by phase correlation on the gray background."""
    def gray(x):
        g = x[..., :3].mean(-1)
        g = g[:350, 120:]          # ceiling and wall, right of the hive (the hive tips)
        return (g - g.mean()) * np.hanning(g.shape[0])[:, None] * np.hanning(g.shape[1])[None, :]
    A, B = np.fft.fft2(gray(ref)), np.fft.fft2(gray(img))
    R = A * np.conj(B)
    r = np.fft.ifft2(R / (np.abs(R) + 1e-9)).real
    dy, dx = np.unravel_index(np.argmax(r), r.shape)
    if dy > r.shape[0] // 2: dy -= r.shape[0]
    if dx > r.shape[1] // 2: dx -= r.shape[1]
    return dx, dy   # add to img coordinates to get ref coordinates


def track(fr, fps_real):
    m = np.stack([yellow(f) for f in fr])
    static = m.mean(0) > 0.4                  # pollen sitting in the hive cell or on the robot
    dets = []
    for i, mk in enumerate(m):
        mk = mk & ~static
        lab, n = ndimage.label(mk)
        if n == 0: dets.append([]); continue
        idx = range(1, n + 1)
        areas = ndimage.sum(mk, lab, idx)
        cents = ndimage.center_of_mass(mk, lab, idx)
        dets.append([(c[1], c[0], a) for c, a in zip(cents, areas) if 12 <= a <= 600])
    tracks, live = [], []
    for i, d in enumerate(dets):
        used = set()
        for tr in live:
            fi, x, y = tr[-1][0], tr[-1][1], tr[-1][2]
            if len(tr) >= 2:
                vx = (tr[-1][1] - tr[-2][1]) / max(1, tr[-1][0] - tr[-2][0]); vy = (tr[-1][2] - tr[-2][2]) / max(1, tr[-1][0] - tr[-2][0])
            else:
                vx = vy = 0.0
            px, py = x + vx * (i - fi), y + vy * (i - fi)
            best, bd = None, 22.0
            for k, (dx, dy, a) in enumerate(d):
                if k in used: continue
                dd = np.hypot(dx - px, dy - py)
                if dd < bd: best, bd = k, dd
            if best is not None:
                used.add(best); tr.append((i, d[best][0], d[best][1]))
        live = [tr for tr in live if i - tr[-1][0] <= 3]
        for k, (dx, dy, a) in enumerate(d):
            if k not in used:
                t = [(i, dx, dy)]; live.append(t); tracks.append(t)
    # join a track broken by a missed detection: B starts soon after A ends, near where A was heading
    tracks.sort(key=lambda t: t[0][0])
    merged = True
    while merged:
        merged = False
        for A in tracks:
            if len(A) < 2: continue
            vx = (A[-1][1] - A[-2][1]) / max(1, A[-1][0] - A[-2][0]); vy = (A[-1][2] - A[-2][2]) / max(1, A[-1][0] - A[-2][0])
            for B in tracks:
                if B is A: continue
                gap = B[0][0] - A[-1][0]
                if 1 <= gap <= 8 and np.hypot(A[-1][1] + vx * gap - B[0][1], A[-1][2] + vy * gap - B[0][2]) < 35:
                    A.extend(B); tracks.remove(B); merged = True; break
            if merged: break
    return [t for t in tracks if len(t) >= 12]


def work(job):
    video, vt, dur, fps, real_fps = job
    fr = frames(video, vt, dur, fps)
    slow = real_fps / fps
    return fr[0], fr[min(len(fr) - 1, int(1.2 * real_fps / slow))], track(fr, real_fps), fr.shape


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log"); ap.add_argument("video")
    ap.add_argument("--offset", type=float); ap.add_argument("--slow", type=float)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = a.out or os.path.join(os.path.dirname(a.video), "shot_study")
    os.makedirs(out, exist_ok=True)
    cap, fps = probe(a.video)
    slow = a.slow or ((cap / fps) if cap else 1.0)
    salvos, shots = [], {}
    for line in open(a.log, encoding="utf-8", errors="replace"):
        m = re.match(r"E,([0-9.]+),SALVO started", line)
        if m: salvos.append(float(m.group(1)))
        m = re.match(r"E,[0-9.]+,SHOT (\d+): pollen (\w+) target (\d+)", line)
        if m:
            # the pusher speed study (2026-12-10 late): the key carries "push 0.30"; group by that power instead of the law
            pm = re.search(r" push ([0-9.]+)", line)
            shots[int(m.group(1))] = (f"push{pm.group(1)}" if pm else m.group(2), int(m.group(3)))
    offset = a.offset
    if offset is None:
        # the first pollen in the air: scan the first salvo's neighbourhood at low resolution
        print("no --offset: give it (log seconds minus video seconds / slow)"); sys.exit(1)
    real_fps = fps * slow
    rows, summ, points = [], [], []
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(a.video, (ts - offset) * slow - 0.3 * slow, 2.4 * slow, fps, real_fps) for ts in salvos]
    with ProcessPoolExecutor(max_workers=min(8, os.cpu_count() or 2)) as ex:
        results = list(ex.map(work, jobs))
    ref_frame = results[0][0]
    for n, (first, img_src, trs, shape) in enumerate(results, 1):
        vt = jobs[n - 1][1]
        fr_shape = shape
        dx, dy = shift(ref_frame, first)
        # a pollen is launched low on the right and climbs: keep tracks that start in the right half and rise
        good = []
        for t in trs:
            ys = [p[2] for p in t]; xs = [p[1] for p in t]
            if xs[0] < 0.35 * fr_shape[2]: continue
            if min(ys) > ys[0] - 15: continue
            good.append(t)
        good.sort(key=lambda t: t[0][0])
        mode, target = shots.get(n, ("?", 0))
        img = img_src.copy()
        for e, t in enumerate(good, 1):
            for (fi_, x_, y_) in t:
                points.append(dict(salvo=n, mode=mode, track=e, log_s=round(vt / slow + fi_ / real_fps + offset, 4),
                                   x=round((x_ + dx) * SCALE, 1), y=round((y_ + dy) * SCALE + TOP, 1)))
        for e, t in enumerate(good, 1):
            ys = np.array([p[2] for p in t]); xs = np.array([p[1] for p in t]); fi = np.array([p[0] for p in t])
            k = int(np.argmin(ys))
            apex_y = (ys[k] + dy) * SCALE + TOP; apex_x = (xs[k] + dx) * SCALE
            t_launch = vt / slow + fi[0] / real_fps + offset
            rows.append(dict(salvo=n, mode=mode, target=target, element=e, first_seen_log_s=round(t_launch, 3),
                             apex_x=round(apex_x, 1), apex_y=round(apex_y, 1), frames=len(t),
                             cam_dx=dx * SCALE, cam_dy=dy * SCALE))
            col = [(255, 0, 0), (0, 160, 0), (0, 0, 255), (255, 0, 255), (0, 200, 200), (0, 0, 0)][(e - 1) % 6]
            for (_, x, y) in t:
                xi, yi = int(x), int(y)
                img[max(0, yi - 1):yi + 2, max(0, xi - 1):xi + 2] = col
        summ.append(dict(salvo=n, mode=mode, target=target, tracks=len(good), cam_dx=dx * SCALE, cam_dy=dy * SCALE))
        try:
            from PIL import Image
            Image.fromarray(img).save(os.path.join(out, f"salvo{n:02d}_{mode}.png"))
        except Exception:
            pass
        print(f"salvo {n:2d} {mode:7s} tracks {len(good)} cam shift ({dx*SCALE:+d},{dy*SCALE:+d}) apex_y " +
              " ".join(f"{r['apex_y']:.0f}" for r in rows if r['salvo'] == n))
    with open(os.path.join(out, "tracks.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(os.path.join(out, "points.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(points[0].keys())); w.writeheader(); w.writerows(points)
    with open(os.path.join(out, "salvos.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0].keys())); w.writeheader(); w.writerows(summ)


if __name__ == "__main__":
    main()
