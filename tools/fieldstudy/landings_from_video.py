"""Where game elements lie on the floor after a HIVE TIP in AUTO, from match video (pilot of the field study).

    python tools/fieldstudy/landings_from_video.py calibrate --event "Novi Qualifier 2026" --field 1
    python tools/fieldstudy/landings_from_video.py measure [--event "Novi Qualifier 2026"] [--labels Q9,M3]

FLOOR MAPPING. The corners in video_config.json are not floor corners: Hartland's were read by eye on the top rails of
the clear walls (about 12 in up) and Novi's were fitted from our robot's logged path (the moving robot body, several
inches up). Elements lie on the floor, so this tool fits its own floor homography per camera view (event + field):
  1. anchors read by eye on a median TeleOp frame of the view's reference match (floor_calibration.json): the hive leg
     feet (+-18.56, +-23.81) and the loading-zone tape corners (tape centre line, 1 in inside the zone's 23.9..46.6 /
     59.1..70.1 in edges, red by the 180 deg rotation);
  2. a least-squares homography from them (leave-one-out error per anchor = the accuracy figure);
  3. refined so the projected tile seams (6 x 6 tiles of 142/6 in) sit on the image edges, the anchors held as a soft
     constraint (the seams fix the near region, where there are no anchors).
Other matches of the same view reuse it through the reference -> match camera homography that calibrate_views.py found
by SIFT (recovered from the two sets of config corners, which it produced with that homography).

DETECTION. One frame per moment. Colour masks are pollen_landings.py's (pollen HSV, nectar red / blue), closed and
opened; each blob inside the field (not in a hive box or a flower stand box) is a candidate. Its floor point is the
blob centre moved 35 % of its height down (a ball's contact point lies below its centre in the picture); the expected
size is the element diameter (pollen 3.0, nectar 3.6 in) times the local floor scale (largest singular value of the
homography's Jacobian there). Area / expected area 0.3..2.0, round (circularity, fill, aspect) = one element; larger
compact blobs = a clump of round(ratio) elements (confidence "cluster"); 0.15..0.3 = partly hidden ("low").
An element is NEW when no element of its kind was within NEW_R_IN of it in the reference frame (just before the tip's
swing for tip+1.5, the start of AUTO for auto_end). Tip landings are the new elements.

Moments per AUTO tip (fused.json tips with period "auto"): tip+1.5 = 1.5 s after the swing ends (hive_tips.py's end;
scoreboard-only tips: t + 0.4 s, flagged). Per match: auto_end = AUTO start + 29.8 s (before the transition).
Output: robot-logs/field-study/pilot_landings.csv and a contact sheet per moment in robot-logs/field-study/pilot_sheets/.
"""
import argparse, csv, glob, json, os, subprocess, sys
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "video"))
import pollen_landings as PL   # noqa: E402  (colour ranges only; nothing there is changed)

FF = PL.FF
HALF = 71.0
TILE = 142.0 / 6
CAL_FILE = os.path.join(HERE, "floor_calibration.json")
OUT_DIR = os.path.join(ROOT, "robot-logs", "field-study")
DIAM_IN = {"pollen": 3.0, "red": 3.6, "blue": 3.6}
CONTACT_DOWN = 0.35          # floor point = blob centre + this share of the blob height, downwards
SINGLE = (0.3, 2.0)          # area / expected area of one element
PARTIAL = 0.15               # down to this: partly hidden element, low confidence
CLUMP_MAX = 10.0             # above this a blob is not elements (robot part, shirt, tape)
MIN_CIRC, MIN_FILL, MAX_ASPECT = 0.45, 0.40, 2.6
PAIR_RATIO, PAIR_ASPECT = 1.4, 1.5   # an elongated blob of 1.4..2 element areas is two elements touching
NEW_R_IN = 4.0
REF_BACK_S = (0.0, 1.0, 2.0)   # reference frames: this long before the reference time (clipped at the AUTO start)
TIP_AFTER_S = 1.5
AUTO_END_S = 29.8
FIELD_MARGIN_IN = 1.5        # detections this far outside the walls are still kept (mapping error), beyond = outside
FLOWER_PAD_PX = 15           # flower stand boxes are grown by this much (pollen sticking out of the stand)
BG_FRAMES = 24               # frames over the match whose median is the empty-ish floor (robots move, the floor stays)
FG_DIFF = 40                 # a pixel this far (max over B, G, R) from that median is foreground (robot, person, element)
ROBOT_AREA = 8.0             # a foreground blob more than this many element areas is a robot or a person
ON_ROBOT = 0.7               # an element whose surrounding ring is this much robot is ON the robot (held / a part): set aside
NEAR_ROBOT = 0.2             # ... this much: touching a robot, kept with confidence lowered to "low"
CLUMP_SOLIDITY = 0.75        # a clump of elements is convex-ish (a shirt or a bumper is not)
FW = np.float32([[HALF, -HALF], [HALF, HALF], [-HALF, -HALF], [-HALF, HALF]])   # near_red near_blue far_red far_blue
START_CELL = {"blue": "BLUE_REAR", "red": "RED_AUDIENCE"}                        # as in fuse_match.py
OTHER_CELL = {"BLUE_REAR": "BLUE_AUDIENCE", "BLUE_AUDIENCE": "BLUE_REAR", "RED_REAR": "RED_AUDIENCE", "RED_AUDIENCE": "RED_REAR"}


# ---------------------------------------------------------------------------------------------------------- frames
def frame(clip, t):
    r = subprocess.run([FF if os.path.exists(FF) else "ffmpeg", "-v", "error", "-ss", f"{t:.3f}", "-i", clip, "-frames:v", "1",
                        "-f", "rawvideo", "-pix_fmt", "bgr24", "-"], capture_output=True)
    return np.frombuffer(r.stdout, np.uint8).reshape(1080, 1920, 3).copy() if len(r.stdout) == 1920 * 1080 * 3 else None


def median_frame(clip, ts):
    fs = [f for f in (frame(clip, t) for t in ts) if f is not None]
    return np.median(np.stack(fs), 0).astype(np.uint8)


def H_of(c):
    return cv2.getPerspectiveTransform(FW, np.float32(c).reshape(4, 2))


def to_px(H, pts):
    return cv2.perspectiveTransform(np.float32(pts).reshape(-1, 1, 2), H).reshape(-1, 2)


def to_field(H, pts):
    return cv2.perspectiveTransform(np.float32(pts).reshape(-1, 1, 2), np.linalg.inv(H)).reshape(-1, 2)


def px_per_in(H, x, y):
    """Largest singular value of the field->picture Jacobian at (x, y): picture px per inch across the line of sight."""
    p = to_px(H, [(x, y), (x + 0.5, y), (x, y + 0.5)])
    J = np.stack([(p[1] - p[0]) / 0.5, (p[2] - p[0]) / 0.5], 1)
    return float(np.linalg.svd(J, compute_uv=False)[0])


# ----------------------------------------------------------------------------------------------------- calibration
def _seam_lines():
    s = np.linspace(-HALF + 3, HALF - 3, 120); out = []
    for v in (-2 * TILE, -TILE, 0.0, TILE, 2 * TILE):
        out.append(np.stack([np.full_like(s, v), s], 1)); out.append(np.stack([s, np.full_like(s, v)], 1))
    return out


def fit_view(img, anchors, excl, anchor_sigma_px=4.0):
    """Anchors-only homography, its leave-one-out errors, then the seam + anchor refinement. Returns (corners, report)."""
    from scipy.optimize import minimize
    AF = np.float32([a[0] for a in anchors]); AP = np.float32([a[1] for a in anchors])
    H0, _ = cv2.findHomography(AF, AP, 0)
    loo = []
    for i in range(len(AF)):
        m = np.arange(len(AF)) != i
        Hl, _ = cv2.findHomography(AF[m], AP[m], 0)
        loo.append(np.round(to_field(Hl, AP[i:i + 1])[0] - AF[i], 2).tolist())
    g = cv2.createCLAHE(3.0, (16, 16)).apply(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    lines = _seam_lines()

    def seam(p, GX, GY):
        H = H_of(p); tot = 0.0; n = 0
        for L in lines:
            q = to_px(H, L)
            d = np.gradient(q, axis=0); nrm = np.stack([-d[:, 1], d[:, 0]], 1); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
            xi = np.round(q[:, 0]).astype(int); yi = np.round(q[:, 1]).astype(int)
            ok = (xi >= 0) & (xi < 1920) & (yi >= 262) & (yi < 1080)
            for x0, y0, x1, y1 in excl: ok &= ~((xi >= x0) & (xi < x1) & (yi >= y0) & (yi < y1))
            if ok.any():
                tot += np.abs(GX[yi[ok], xi[ok]] * nrm[ok, 0] + GY[yi[ok], xi[ok]] * nrm[ok, 1]).sum(); n += int(ok.sum())
        return tot / max(n, 1)

    def anc(p):
        return float(np.mean(np.sum((to_px(H_of(p), AF) - AP) ** 2, 1)))

    p = to_px(H0, FW).ravel().astype(np.float64)
    for sig in (6, 3, 2):
        GX = cv2.GaussianBlur(gx, (0, 0), sig); GY = cv2.GaussianBlur(gy, (0, 0), sig)
        s0 = seam(p, GX, GY)
        p = minimize(lambda q: -seam(q, GX, GY) / s0 + 0.05 * anc(q) / anchor_sigma_px ** 2, p, method="Nelder-Mead",
                     options=dict(maxiter=6000, xatol=0.05, fatol=1e-6)).x
    H = H_of(p)
    err = np.round(to_field(H, AP) - AF, 2)
    rep = {"anchors_only_loo_err_in": loo,
           "anchors_only_loo_rms_in": round(float(np.sqrt(np.mean(np.sum(np.square(loo), 1)))), 2),
           "final_anchor_err_in": err.tolist(),
           "final_anchor_rms_in": round(float(np.sqrt(np.mean(np.sum(err ** 2, 1)))), 2),
           "final_anchor_rms_px": round(float(np.sqrt(anc(p))), 2)}
    return np.round(p.reshape(4, 2), 1).tolist(), rep


def draw_field(img, H, col=(0, 255, 255), wall=(255, 0, 255)):
    s = np.linspace(-HALF, HALF, 200)
    for v in (-HALF, -2 * TILE, -TILE, 0.0, TILE, 2 * TILE, HALF):
        for L in (np.stack([np.full_like(s, v), s], 1), np.stack([s, np.full_like(s, v)], 1)):
            q = to_px(H, L).astype(np.int32)
            cv2.polylines(img, [q], False, wall if abs(v) == HALF else col, 1, cv2.LINE_AA)


def check_points():
    """Field points that can be checked by eye: hive leg feet, loading-zone tape corners, flower stand centres."""
    pts = [(sx * 18.56, sy * 23.81) for sx in (1, -1) for sy in (1, -1)]
    pts += [(24.9, 60.1), (45.6, 60.1), (-24.9, -60.1), (-45.6, -60.1)]
    pts += [(68.45, 23.4), (-68.45, -23.4), (23.4, -68.45), (-23.4, 68.45)]
    return pts


def cmd_calibrate(a):
    cal = json.load(open(CAL_FILE))
    v = cal[a.event][a.field]
    cfg = json.load(open(os.path.join(ROOT, "robot-logs", "events", a.event, "video", "video_config.json")))
    clip = glob.glob(os.path.join(cfg["clip_dir"], v["reference_clip_glob"]))[0]
    img = median_frame(clip, [v["median_from_s"] + 8.0 * i for i in range(14)])
    corners, rep = fit_view(img, v["anchors"], v.get("seam_exclude_px", []))
    v["floor_corners_px"] = corners; v["fit"] = rep
    json.dump(cal, open(CAL_FILE, "w"), indent=1)
    H = H_of(corners); vis = img.copy(); draw_field(vis, H)
    for p in to_px(H, check_points()): cv2.circle(vis, (int(p[0]), int(p[1])), 6, (0, 0, 255), 2)
    for _, (px, py) in v["anchors"]: cv2.drawMarker(vis, (int(px), int(py)), (0, 255, 0), cv2.MARKER_CROSS, 14, 2)
    for b in v.get("flower_boxes_px", []): cv2.rectangle(vis, tuple(b[:2]), tuple(b[2:]), (255, 128, 0), 1)
    os.makedirs(os.path.join(OUT_DIR, "pilot_sheets"), exist_ok=True)
    out = os.path.join(OUT_DIR, "pilot_sheets", f"calib_{a.event.split()[0]}_field{a.field}.jpg")
    cv2.imwrite(out, vis, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(json.dumps(rep, indent=1)); print("corners", corners); print("check picture", out)


# ------------------------------------------------------------------------------------------------------- detection
def field_mask(H, grow_px=12):
    c = to_px(H, [(HALF + FIELD_MARGIN_IN, -HALF - FIELD_MARGIN_IN), (HALF + FIELD_MARGIN_IN, HALF + FIELD_MARGIN_IN),
                  (-HALF - FIELD_MARGIN_IN, HALF + FIELD_MARGIN_IN), (-HALF - FIELD_MARGIN_IN, -HALF - FIELD_MARGIN_IN)])
    m = np.zeros((1080, 1920), np.uint8)
    cv2.fillPoly(m, [np.round(c).astype(np.int32)], 255)
    m = cv2.dilate(m, np.ones((2 * grow_px + 1, 3), np.uint8))   # an element at a wall sticks up past the floor edge
    m[:262] = 0                                                  # the score bar
    return m


def robot_mask(img, bg, H):
    """Large foreground blobs (robots, people) against the match's median picture, as a 0/255 mask."""
    d = np.abs(img.astype(np.int16) - bg.astype(np.int16)).max(2)
    fg = ((d > FG_DIFF) * 255).astype(np.uint8)
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(fg, 8)
    out = np.zeros_like(fg)
    for i in range(1, n):
        x, y, w, h, area = [int(v) for v in st[i]]
        fx, fy = to_field(H, [(cen[i][0], y + h)])[0]
        ppi = px_per_in(H, float(np.clip(fx, -HALF, HALF)), float(np.clip(fy, -HALF, HALF)))
        if area > ROBOT_AREA * np.pi / 4 * (3.3 * ppi) ** 2: out[lab == i] = 255
    return out


def detect(img, H, fmask, boxes, rmask=None):
    """Elements on the floor in one frame. boxes: {"hive": [...], "flower": [...]} picture boxes to set aside;
    rmask: robots / people (robot_mask) - elements on them are set aside, elements touching them get "low"."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    out, aside = [], []
    for kind in ("pollen", "red", "blue"):
        if kind == "pollen": m = cv2.inRange(hsv, PL.HSV_LO, PL.HSV_HI)
        else:
            m = None
            for lo, hi in PL.NECTAR_HSV[kind]:
                r = cv2.inRange(hsv, lo, hi); m = r if m is None else (m | r)
        m &= fmask
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, cen = cv2.connectedComponentsWithStats(m, 8)
        for i in range(1, n):
            x, y, w, h, area = [int(v) for v in st[i]]
            if area < 12: continue
            cx, cy = float(cen[i][0]), float(cen[i][1])
            fx, fy = to_field(H, [(cx, cy + CONTACT_DOWN * h)])[0]
            if abs(fx) > HALF + FIELD_MARGIN_IN or abs(fy) > HALF + FIELD_MARGIN_IN: continue
            ppi = px_per_in(H, float(np.clip(fx, -HALF, HALF)), float(np.clip(fy, -HALF, HALF)))
            exp_area = np.pi / 4 * (DIAM_IN[kind] * ppi) ** 2
            ratio = area / exp_area
            sub = (lab[y:y + h, x:x + w] == i).astype(np.uint8)
            cs, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            per = cv2.arcLength(max(cs, key=cv2.contourArea), True) if cs else 0
            circ = 4 * np.pi * area / (per * per) if per else 0.0
            fill = area / float(w * h); aspect = max(w, h) / max(1, min(w, h))
            hull = cv2.convexHull(max(cs, key=cv2.contourArea)) if cs else None
            solid = area / max(1.0, cv2.contourArea(hull)) if hull is not None else 0.0
            d = {"kind": kind, "px": round(cx, 1), "py": round(cy, 1), "w": w, "h": h, "x_in": round(float(fx), 1), "y_in": round(float(fy), 1),
                 "area": area, "ratio": round(float(ratio), 2), "circ": round(float(circ), 2), "fill": round(fill, 2), "count": 1}
            where = next((k for k, bl in boxes.items() for b in bl if b[0] <= cx <= b[2] and b[1] <= cy <= b[3]), None)
            d["robot_share"] = 0.0
            if rmask is not None:
                r = int(max(w, h) * 0.5 + max(4, 0.25 * max(w, h)))
                yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
                ring = (xx * xx + yy * yy <= r * r) & (xx * xx + yy * yy >= (0.75 * r) ** 2)
                X0, Y0 = int(cx) - r, int(cy) - r
                sl = rmask[max(0, Y0):Y0 + 2 * r + 1, max(0, X0):X0 + 2 * r + 1] > 0
                rg = ring[max(0, -Y0):max(0, -Y0) + sl.shape[0], max(0, -X0):max(0, -X0) + sl.shape[1]]
                d["robot_share"] = round(float(sl[rg].mean()) if rg.any() else 0.0, 2)
            if PAIR_RATIO <= ratio <= SINGLE[1] and aspect >= PAIR_ASPECT and fill >= 0.35:
                d["conf"] = "cluster"; d["count"] = 2      # two elements side by side (Hartland Q5: two pollen read as one)
            elif SINGLE[0] <= ratio <= SINGLE[1] and circ >= MIN_CIRC and fill >= MIN_FILL and aspect <= MAX_ASPECT:
                d["conf"] = "high" if (circ >= 0.7 and 0.5 <= ratio <= 1.6 and aspect <= 1.6) else "medium"
            elif SINGLE[1] < ratio <= CLUMP_MAX and fill >= 0.35 and aspect <= 3.5 and solid >= CLUMP_SOLIDITY and circ >= 0.3 \
                    and y + h < 1078:
                d["conf"] = "cluster"; d["count"] = int(round(ratio))
            elif PARTIAL <= ratio < SINGLE[0] and circ >= MIN_CIRC and fill >= MIN_FILL:
                d["conf"] = "low"
            else:
                continue
            if not where and d["robot_share"] >= ON_ROBOT: where = "robot"
            elif d["robot_share"] >= NEAR_ROBOT and d["conf"] in ("high", "medium"): d["conf"] = "low"; d["near_robot"] = 1
            if where: d["aside"] = where; aside.append(d)
            else: out.append(d)
    return out, aside


def mark_new(dets, ref):
    for d in dets:
        d["new"] = not any(r["kind"] == d["kind"] and np.hypot(r["x_in"] - d["x_in"], r["y_in"] - d["y_in"]) <= NEW_R_IN for r in ref)


# ---------------------------------------------------------------------------------------------------------- sheets
KCOL = {"pollen": (0, 220, 255), "red": (40, 40, 255), "blue": (255, 120, 0)}


def sheet(img, pre, H, dets, aside, title, path, boxes):
    vis = img.copy(); draw_field(vis, H, (0, 200, 200), (200, 0, 200))
    for bl in boxes.values():
        for b in bl: cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (128, 128, 128), 1)
    for d in aside:
        cv2.circle(vis, (int(d["px"]), int(d["py"])), max(6, d["w"] // 2 + 3), (160, 160, 160), 1)
        cv2.putText(vis, d["aside"][0], (int(d["px"]) + 6, int(d["py"]) - 6), 0, 0.4, (160, 160, 160), 1)
    for d in dets:
        r = max(7, int(max(d["w"], d["h"]) / 2) + 4)
        cv2.circle(vis, (int(d["px"]), int(d["py"])), r, KCOL[d["kind"]] if d.get("new") else (255, 255, 255), 2 if d.get("new") else 1)
        if d["conf"] in ("cluster", "low"):
            cv2.putText(vis, f"{d['conf'][0]}{d['count']}", (int(d["px"]) + r, int(d["py"])), 0, 0.45, (255, 255, 255), 1)
    # the floor box of the field in the picture, scaled to 1280 wide
    c = to_px(H, FW); x0 = int(max(0, c[:, 0].min() - 40)); x1 = int(min(1920, c[:, 0].max() + 40))
    y0 = int(max(262, c[:, 1].min() - 200)); y1 = 1080
    crop = vis[y0:y1, x0:x1]; sc = 1280.0 / crop.shape[1]
    crop = cv2.resize(crop, (1280, int(crop.shape[0] * sc)))
    pcrop = cv2.resize(pre[y0:y1, x0:x1], (640, int(crop.shape[0] * 640 / 1280)))
    # top-down map, 4 px per inch, audience wall (+x) at the bottom, Blue Wall (+y) at the right, as the cameras see it
    S = 4; M = np.full((int(2 * HALF * S) + 20, int(2 * HALF * S) + 20, 3), 60, np.uint8)
    def mp(x, y): return (int(10 + (y + HALF) * S), int(10 + (HALF + x) * S))
    for v in (-HALF, -2 * TILE, -TILE, 0, TILE, 2 * TILE, HALF):
        cv2.line(M, mp(v, -HALF), mp(v, HALF), (110, 110, 110), 1); cv2.line(M, mp(-HALF, v), mp(HALF, v), (110, 110, 110), 1)
    for cx, cy, col in ((-21.5, 12.75, (255, 120, 0)), (21.5, 12.75, (255, 120, 0)), (-21.5, -12.75, (40, 40, 255)), (21.5, -12.75, (40, 40, 255))):
        cv2.drawMarker(M, mp(cx, cy), col, cv2.MARKER_SQUARE, 10, 2)
    for sx in (1, -1):
        cv2.line(M, mp(-19.47, sx * 23.7), mp(19.47, sx * 23.7), (200, 200, 200), 2)
    for d in dets:
        cv2.circle(M, mp(d["x_in"], d["y_in"]), 6 if d["kind"] == "pollen" else 7, KCOL[d["kind"]], -1 if d.get("new") else 1)
    cv2.putText(M, "audience wall (+x)", (10, M.shape[0] - 2), 0, 0.4, (255, 255, 255), 1)
    cv2.putText(M, "rear (-x)   Red Wall left, Blue Wall right", (10, 9), 0, 0.4, (255, 255, 255), 1)
    right = np.full((crop.shape[0], 640, 3), 30, np.uint8)
    mh = min(M.shape[0], right.shape[0] - pcrop.shape[0] - 20)
    if mh > 100:
        Ms = cv2.resize(M, (int(M.shape[1] * mh / M.shape[0]), mh)); right[pcrop.shape[0] + 20:pcrop.shape[0] + 20 + mh, :Ms.shape[1]] = Ms
    right[:pcrop.shape[0]] = pcrop[:, :640]
    cv2.putText(right, "reference frame (before)", (5, 15), 0, 0.5, (255, 255, 255), 1)
    out = np.hstack([crop, right])
    bar = np.zeros((44, out.shape[1], 3), np.uint8)
    cv2.putText(bar, title, (8, 18), 0, 0.55, (255, 255, 255), 1)
    cv2.putText(bar, "filled colour circle = NEW since reference; white = was there before; grey = set aside (h hive box, f flower, r on a robot); c=cluster, l=low (partial or touching a robot)",
                (8, 38), 0, 0.45, (200, 200, 200), 1)
    cv2.imwrite(path, np.vstack([bar, out]), [cv2.IMWRITE_JPEG_QUALITY, 80])


# --------------------------------------------------------------------------------------------------------- measure
def view_homography(cal, cfg, event, label):
    view = cfg["views"][label]; f = view["field"]
    vcal = cal[event][f]
    ref_cfg = cfg["fields"][f]["field_corners_px"]
    keys = ("near_red", "near_blue", "far_red", "far_blue")
    Hrm = cv2.getPerspectiveTransform(np.float32([ref_cfg[k] for k in keys]), np.float32([view["field_corners_px"][k] for k in keys]))
    Hf = Hrm @ H_of(vcal["floor_corners_px"])
    boxes = {"hive": [list(map(float, b)) for b in view.get("hive_rois", {}).values()],
             "flower": [(to_px(Hrm, [b[:2], b[2:]]).ravel() + np.array([-1, -1, 1, 1]) * FLOWER_PAD_PX).tolist()
                        for b in vcal.get("flower_boxes_px", [])]}
    return Hf / Hf[2, 2], boxes, f, vcal


def cell_series(vdir, label):
    p = os.path.join(vdir, f"{label}_cellcount.json")
    if not os.path.exists(p): return {}
    d = json.load(open(p))
    return {k[len("series_"):]: np.array(v, float) for k, v in d.items() if k.startswith("series_") and v}


def cmd_measure(a):
    cal = json.load(open(CAL_FILE))
    events = [a.event] if a.event else [e for e in cal if not e.startswith("_")]
    rows = []; summary = []
    os.makedirs(os.path.join(OUT_DIR, "pilot_sheets"), exist_ok=True)
    for event in events:
        vdir = os.path.join(ROOT, "robot-logs", "events", event, "video")
        cfg = json.load(open(os.path.join(vdir, "video_config.json")))
        labels = a.labels.split(",") if a.labels else sorted(os.path.basename(p)[:-len("_fused.json")] for p in glob.glob(os.path.join(vdir, "*_fused.json")))
        for label in labels:
            fu = json.load(open(os.path.join(vdir, f"{label}_fused.json")))
            tips = sorted([t for t in fu["tips"] if t["period"] == "auto"], key=lambda t: t["t"])
            if not tips: continue
            if fu.get("landing_video_ok") is False:   # fuse_match: the video does not show the hive (Hartland M3, M7: held
                print(f"{event} {label}: skipped, fused.json landing_video_ok false ({len(tips)} AUTO tips)")   # frames, people on the field)
                summary.append({"event": event.split()[0], "label": label, "moment": "skipped", "auto_tips": len(tips)}); continue
            clip = fu["clip"]; a0 = fu["auto_start_clip"]
            H, boxes, f, vcal = view_homography(cal, cfg, event, label)
            fmask = field_mask(H)
            bg = median_frame(clip, [a0 - 5 + i * 160.0 / BG_FRAMES for i in range(BG_FRAMES)])
            cells = cell_series(vdir, label)
            # which cell each tip emptied: the up cell alternates from the start cell, per hive
            all_tips = sorted(fu["tips"], key=lambda t: t["t"]); up = dict(START_CELL)
            for t in all_tips:
                t["cell"] = up[t["alliance"]]; up[t["alliance"]] = OTHER_CELL[up[t["alliance"]]]
            ev = event.split()[0]
            moments = []
            for t in tips:
                frames_ok = t["source"] == "frames"
                end = t["end"] if frames_ok and t.get("end") else t["t"] + 0.4
                start = t["start"] if frames_ok and t.get("start") else t["t"] - 1.2
                expect = None
                if t["cell"] in cells:
                    s = cells[t["cell"]]; w = s[(s[:, 0] >= start - 2.5) & (s[:, 0] <= start)]
                    if len(w): expect = int(w[:, 1].max())
                moments.append({"moment": "tip+1.5", "t": round(end + TIP_AFTER_S, 2), "ref_t": round(start - 0.3, 2), "tip": t,
                                "frames_ok": frames_ok, "pollen_in_cell": expect})
            moments.append({"moment": "auto_end", "t": round(a0 + AUTO_END_S, 2), "ref_t": round(a0 + 0.5, 2), "tip": None, "frames_ok": True})
            for mo in moments:
                img = frame(clip, mo["t"]); pre = frame(clip, mo["ref_t"])
                if img is None or pre is None: print("no frame", label, mo["t"]); continue
                dets, aside = detect(img, H, fmask, boxes, robot_mask(img, bg, H))
                ref = []
                for k, rt in enumerate(REF_BACK_S):   # an element seen in any of these was there before (robots hide some)
                    pf = pre if k == 0 else frame(clip, max(a0, mo["ref_t"] - rt))
                    if pf is not None: ref += detect(pf, H, fmask, boxes, robot_mask(pf, bg, H))[0]
                mark_new(dets, ref)
                t = mo["tip"]
                hive = t["alliance"] if t else "-"
                # other tips whose swing falls between the reference frame and this one: their elements are mixed in
                others = [o for o in fu["tips"] if o is not t and (o.get("start") or o["t"] - 1.2) <= mo["t"] and (o.get("end") or o["t"] + 0.4) >= mo["ref_t"]]
                overlap = ";".join(f"{o['alliance']}@{o['t']}" for o in others) if t else ""
                n_new = {k: sum(d["count"] for d in dets if d["new"] and d["kind"] == k) for k in DIAM_IN}
                n_all = {k: sum(d["count"] for d in dets if d["kind"] == k) for k in DIAM_IN}
                tag = f"{ev}_{label}_{mo['moment'].replace('+', 'p')}_{hive}_{mo['t']:.1f}"
                title = (f"{event} {label}  {mo['moment']}  clip {mo['t']:.2f} s (AUTO +{mo['t'] - a0:.1f} s)  "
                         + (f"{hive} hive tip {t['t']:.1f} s ({t['source']}), cell {t['cell']}" if t else "end of AUTO")
                         + (f"  OVERLAPS {overlap}" if overlap else "") + f"  ref {mo['ref_t']:.1f} s  new P{n_new['pollen']} R{n_new['red']} B{n_new['blue']}  all P{n_all['pollen']} R{n_all['red']} B{n_all['blue']}")
                sheet(img, pre, H, dets, aside, title, os.path.join(OUT_DIR, "pilot_sheets", tag + ".jpg"), boxes)
                for d in dets:
                    rot = -1 if hive == "red" else 1   # into the tipped hive's own frame: red is blue rotated 180 deg
                    for _ in range(d["count"]):
                        rows.append({"event": event, "match": label, "field": f, "alliance": hive, "hive": f"{hive}_hive" if t else "-",
                                     "cell": t["cell"] if t else "", "overlapping_tips": overlap, "tip_t_clip": t["t"] if t else "", "tip_source": t["source"] if t else "",
                                     "moment": mo["moment"], "frame_t_clip": mo["t"], "t_auto_s": round(mo["t"] - a0, 2),
                                     "kind": "pollen" if d["kind"] == "pollen" else f"nectar_{d['kind']}",
                                     "x_in": d["x_in"], "y_in": d["y_in"], "x_own_in": round(rot * d["x_in"], 1) if t else "",
                                     "y_own_in": round(rot * d["y_in"], 1) if t else "", "new": int(d["new"]), "confidence": d["conf"],
                                     "px": d["px"], "py": d["py"], "size_ratio": d["ratio"], "circ": d["circ"],
                                     "robot_share": d["robot_share"], "frames_ok": int(mo["frames_ok"]), "sheet": tag + ".jpg"})
                summary.append({"event": ev, "label": label, "moment": mo["moment"], "t": mo["t"], "hive": hive,
                                "cell": t["cell"] if t else "", "source": t["source"] if t else "", "pollen_in_cell": mo.get("pollen_in_cell"), "overlap": overlap if t else "",
                                "aside_kinds": {k: sum(1 for d in aside if d.get("aside") == k) for k in ("hive", "flower", "robot")},
                                "new": n_new, "all": n_all, "aside": len(aside)})
                print(title)
    cols = list(rows[0].keys()) if rows else []
    with open(os.path.join(OUT_DIR, a.out), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, cols); w.writeheader(); w.writerows(rows)
    json.dump(summary, open(os.path.join(OUT_DIR, a.out.replace(".csv", "_summary.json")), "w"), indent=1)
    print(len(rows), "rows ->", os.path.join(OUT_DIR, a.out))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    c = sp.add_parser("calibrate"); c.add_argument("--event", required=True); c.add_argument("--field", required=True)
    m = sp.add_parser("measure"); m.add_argument("--event"); m.add_argument("--labels"); m.add_argument("--out", default="pilot_landings.csv")
    a = ap.parse_args()
    cmd_calibrate(a) if a.cmd == "calibrate" else cmd_measure(a)
