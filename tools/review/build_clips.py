"""Cut short review clips of our salvos and write the manifest for the review page.

Salvos (clip-relative start/done) come from <event>/video/<label>_fused.json, built by fuse_match.py.
Salvos less than MERGE_GAP s apart (previous done -> next start) are merged into one clip ("burst"),
because their pollen lands overlapping and cannot be told apart by eye.

Window: first salvo start - PRE s  ..  last salvo done + POST s (sampled from the landing detector:
first landing median 1.0 s / 95% 1.7 s after start, last landing median -0.2 s / 95% +0.6 s vs done).

Outputs (next to this script):
  clips/<label>_b<NN>.mp4   re-encoded, no audio, short GOP so frame-stepping is exact
  manifest.js               `const MANIFEST = {...}` (a .js so the page works from file://)

  python build_clips.py --event "Novi Qualifier 2026" --clips-dir C:/.../8533_NoviQ2026
  add --only Q28 to cut one match, --no-cut to rebuild only the manifest.
"""
import argparse, json, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
PRE, POST, MERGE_GAP = 1.0, 2.5, 4.0
WIDTH = 1280


def probe(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                          "stream=r_frame_rate,width,height:format=duration", "-of", "json", str(path)],
                         capture_output=True, text=True, check=True).stdout
    j = json.loads(out)
    n, d = j["streams"][0]["r_frame_rate"].split("/")
    return float(n) / float(d), float(j["format"]["duration"])


def bursts(salvos):
    out, cur = [], []
    for s in sorted(salvos, key=lambda s: s["start"]):
        if cur and s["start"] - cur[-1]["done"] >= MERGE_GAP:
            out.append(cur)
            cur = []
        cur.append(s)
    if cur:
        out.append(cur)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--event", default="Novi Qualifier 2026")
    ap.add_argument("--clips-dir", default=r"C:\Users\mkbla\Documents\Claude_Workspace\8533_NoviQ2026")
    ap.add_argument("--only", help="comma list of match labels")
    ap.add_argument("--no-cut", action="store_true")
    ap.add_argument("--force", action="store_true", help="re-cut existing clips")
    a = ap.parse_args()

    vdir = REPO / "robot-logs" / "events" / a.event / "video"
    cdir = HERE / "clips"
    cdir.mkdir(exist_ok=True)
    labels = a.only.split(",") if a.only else sorted(
        (p.name[:-len("_fused.json")] for p in vdir.glob("*_fused.json")),
        key=lambda l: (l[0] != "Q", int(''.join(c for c in l if c.isdigit())), l))
    # match order: quals then playoffs, by number
    manifest = {"event": a.event, "pre": PRE, "post": POST, "merge_gap": MERGE_GAP, "clips": []}
    for label in labels:
        f = json.loads((vdir / f"{label}_fused.json").read_text(encoding="utf-8"))
        src = Path(a.clips_dir) / Path(f["clip"].replace("\\", "/")).name
        if not src.exists():
            sys.exit(f"missing source clip {src}")
        fps, dur = probe(src)
        al = f["alignment"]
        salvos = []
        for s in f["salvos"]:
            s = dict(s)
            s["done_est"] = s["done"] is None      # match ended mid-salvo: no logged end, use the 1.1 s median + margin
            if s["done_est"]:
                s["done"] = s["start"] + 1.2
            salvos.append(s)
        for bi, burst in enumerate(bursts(salvos), 1):
            t0 = max(0.0, burst[0]["start"] - PRE)
            t1 = min(dur, burst[-1]["done"] + POST)
            cid = f"{label}_b{bi:02d}"
            fn = f"clips/{cid}.mp4"
            if not a.no_cut and (a.force or not (HERE / fn).exists()):
                subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{t0:.3f}", "-i", str(src), "-t", f"{t1 - t0:.3f}",
                                "-an", "-vf", f"scale={WIDTH}:-2", "-c:v", "libx264", "-preset", "fast", "-crf", "22",
                                "-g", "4", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(HERE / fn)], check=True)
            cells = sorted({s["target"] or s["up_cell"] for s in burst if (s["target"] or s["up_cell"])})
            manifest["clips"].append({
                "id": cid, "match": label, "burst": bi, "file": fn, "fps": round(fps, 3),
                "alliance": f["alliance"], "partner": (f.get("partners") or [None])[0],
                "src_start": round(t0, 3), "src_end": round(t1, 3), "duration": round(t1 - t0, 3),
                "cells": cells,
                "salvos": [{"n": i + 1, "period": s["period"], "t": round(s["start"] - t0, 2),
                            "t_end": round(s["done"] - t0, 2), "held_logged": s["held"],
                            "cell": s["target"] or s["up_cell"],
                            "end_estimated": s["done_est"], "detector_landing": s.get("landing_seen"), "detector_delay_s": s.get("landing_delay_s")}
                           for i, s in enumerate(burst)],
                "clock_r": {p: round(al[p]["r"], 2) for p in ("auto", "teleop") if p in al and al[p].get("r") is not None},
            })
        print(label, "->", sum(1 for c in manifest["clips"] if c["match"] == label), "clips", flush=True)
    (HERE / "manifest.js").write_text("const MANIFEST = " + json.dumps(manifest, indent=1) + ";\n", encoding="utf-8")
    n_s = sum(len(c["salvos"]) for c in manifest["clips"])
    print(f"{len(manifest['clips'])} clips, {n_s} salvos, {sum(c['duration'] for c in manifest['clips']):.0f} s of video")


if __name__ == "__main__":
    main()
