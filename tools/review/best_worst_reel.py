"""One video of our best and worst cycles, for going through with the team (Novi 2026).

Each cycle clip starts where the previous cycle's last salvo ended (or at the start of AUTO / TeleOp for the
first cycle of a period) and runs to the end of this cycle's last salvo plus POST seconds so the pollen can be
seen landing. A "cycle" is a unit from review/units.csv (back-to-back salvos with no target lock between).

Order in the video: section card, then per cycle: intro card (what/where, no result) -> the clip -> result card.

Run:  python tools/review/best_worst_reel.py
Out:  tools/review/reel/best_worst_cycles.mp4  and  cue_sheet.md  (timestamps, results, miss-cause tags)
"""
import csv
import json
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
EVENT = "Novi Qualifier 2026"
RDIR = REPO / "robot-logs" / "events" / EVENT / "review"
VDIR = REPO / "robot-logs" / "events" / EVENT / "video"
OUT = HERE / "reel"
POST = 2.5          # seconds after the last salvo finishes, to see the landings
CARD = 3.0          # seconds per intro / result card
W, H, FPS = 1280, 720, 30
FONT = "C\\:/Windows/Fonts/arial.ttf"
FONT_B = "C\\:/Windows/Fonts/arialbd.ttf"

# (match, period, cycle id as in units.csv)
# BEST  = shortest cycles that landed the most pollen (4 scored), TeleOp, not the first cycle of the period
# WORST = longest cycles (previous cycle's last salvo to this cycle's last salvo), TeleOp, not the first cycle
# DEFENDED = the cycle where a defender bumped our shot off (note on Q40_b07)
BEST = [("Q28", "teleop", "4"), ("Q17", "teleop", "1"), ("M3", "teleop", "6"),
        ("Q28", "teleop", "5"), ("M9", "teleop", "2"), ("M7", "teleop", "8")]
WORST = [("Q40", "teleop", "4"), ("M9", "teleop", "8"), ("Q9", "teleop", "2"),
         ("M11", "teleop", "5"), ("Q9", "teleop", "7"), ("M3", "teleop", "2")]
DEFENDED = [("Q40", "teleop", "2")]


def run(cmd, cwd=None):
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=cwd)
    if r.returncode:
        sys.exit(f"command failed: {' '.join(map(str, cmd))}\n{r.stderr[-1500:]}")
    return r


def probe(path):
    j = json.loads(run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                        "stream=width,height", "-of", "json", str(path)]).stdout)
    return j["streams"][0]["width"], j["streams"][0]["height"]


def load():
    units = list(csv.DictReader(open(RDIR / "units.csv", encoding="utf-8")))
    salvos = list(csv.DictReader(open(RDIR / "salvos.csv", encoding="utf-8")))
    fused = {}
    for p in VDIR.glob("*_fused.json"):
        fused[p.name[:-len("_fused.json")]] = json.loads(p.read_text(encoding="utf-8"))
    return units, salvos, fused


def cycle_spans(match, salvos, fused):
    """{(period, cycle): dict(start, end)} for every non-excluded cycle of the match, in source-video seconds."""
    f = fused[match]
    done_of = {}
    for s in f["salvos"]:
        done_of[round(s["start"], 2)] = s["done"] if s["done"] is not None else s["start"] + 1.2
    spans = {}
    for r in salvos:
        if r["match"] != match or r["excluded"] == "1":
            continue
        st = float(r["clip_s"])
        done = done_of.get(round(st, 2))
        if done is None:
            done = next((d for k, d in done_of.items() if abs(k - st) < 0.06), st + 1.2)
        sp = spans.setdefault((r["period"], r["cycle"]), dict(start=st, end=done))
        sp["start"] = min(sp["start"], st)
        sp["end"] = max(sp["end"], done)
    return spans


def window(match, key, salvos, fused):
    f = fused[match]
    spans = cycle_spans(match, salvos, fused)
    order = sorted(spans.items(), key=lambda kv: kv[1]["start"])
    idx = [k for k, _ in order].index(key)
    me = order[idx][1]
    prev = order[idx - 1] if idx else None
    if prev and prev[0][0] == key[0]:
        t0 = prev[1]["end"]                       # where the previous cycle ended
    else:
        t0 = f["auto_start_clip"] if key[0] == "auto" else f["teleop_start_clip"]
    t1 = me["end"] + POST
    nxt = order[idx + 1][1]["start"] if idx + 1 < len(order) else None
    if nxt is not None and nxt < t1:               # next cycle already firing: stop before it, keep >=1 s of landing
        t1 = max(me["end"] + 1.0, nxt)
    period_t0 = f["auto_start_clip"] if key[0] == "auto" else f["teleop_start_clip"]
    sal = []
    for r in salvos:
        if r["match"] == match and (r["period"], r["cycle"]) == key:
            st = float(r["clip_s"])
            d = next((s["done"] for s in f["salvos"] if abs(s["start"] - st) < 0.06 and s["done"] is not None), st + 1.2)
            sal.append((st - t0, d - t0))
    return t0, t1, sorted(sal), me["start"] - period_t0, me["end"] - t0


def pretty_cell(c):
    return c.replace("_", " ").title() + " cell"


def drawtext_file(path, text):
    Path(path).write_text(text, encoding="utf-8")


def card(name, lines, tmp, dur=CARD):
    """lines: [(text, size, colour)] stacked in the middle."""
    vf = []
    n = len(lines)
    y0 = H / 2 - n * 38
    for i, (t, size, col) in enumerate(lines):
        fn = f"{name}_{i}.txt"
        drawtext_file(tmp / fn, t)
        font = FONT_B if i == 0 else FONT
        vf.append(f"drawtext=fontfile='{font}':textfile={fn}:expansion=none:fontsize={size}:fontcolor={col}:x=(w-text_w)/2:y={y0 + i * 76:.0f}")
    out = f"{name}.mp4"
    run(["ffmpeg", "-v", "error", "-y", "-f", "lavfi", "-i", f"color=c=0x0d1117:s={W}x{H}:r={FPS}:d={dur}",
         "-vf", ",".join(vf), "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", out], cwd=tmp)
    return out


def cut(name, src, t0, t1, label, salvos_rel, tmp):
    fn = f"{name}_lbl.txt"
    drawtext_file(tmp / fn, label)
    sf = f"{name}_salvo.txt"
    drawtext_file(tmp / sf, "SALVO")
    STRIP = 56      # black strip under the video for our labels, so we never cover the stream's own scoreboard
    VH = H - STRIP
    vf = [f"scale={W}:{VH}", f"pad={W}:{H}:0:0:black",
          f"drawtext=fontfile='{FONT_B}':textfile={fn}:expansion=none:fontsize=28:fontcolor=white:x=20:y={VH + 13}"]
    for a, b in salvos_rel:
        vf.append(f"drawtext=fontfile='{FONT_B}':textfile={sf}:expansion=none:fontsize=34:fontcolor=white:box=1:boxcolor=0xd62828:boxborderw=7:"
                  f"x=w-text_w-24:y={VH + 7}:enable='between(t,{max(a, 0):.2f},{b:.2f})'")
    out = f"{name}.mp4"
    run(["ffmpeg", "-v", "error", "-y", "-ss", f"{t0:.3f}", "-i", str(src), "-t", f"{t1 - t0:.3f}", "-vf", ",".join(vf),
         "-r", str(FPS), "-an", "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", out], cwd=tmp)
    return out


def fmt_t(s):
    return f"{int(s // 60)}:{int(s % 60):02d}"


def main():
    units, salvos, fused = load()
    ubykey = {(u["match"], u["period"], u["cycle"]): u for u in units}
    OUT.mkdir(exist_ok=True)
    tmp = OUT / "_tmp"
    tmp.mkdir(exist_ok=True)

    parts, cue = [], []
    groups = [("BEST", "Our best cycles", "Shortest cycles that landed the most pollen", BEST),
              ("WORST", "Our worst cycles", "The longest cycles", WORST),
              ("DEFENDED", "When we were defended", "A defender bumped our shot off", DEFENDED)]
    for gi, (gname, title, sub, items) in enumerate(groups):
        parts.append(card(f"g{gi}", [(title, 64, "white"), (sub, 36, "0x9aa4b2")], tmp))
        cue.append(f"\n## {title}\n")
        for i, (m, per, cyc) in enumerate(items, 1):
            u = ubykey[(m, per, cyc)]
            f = fused[m]
            t0, t1, sal_rel, into_period, cyc_len = window(m, (per, cyc), salvos, fused)
            src = f["clip"].replace("\\", "/")
            L, S = int(u["launched"]), int(u["scored"])
            per_name = "AUTO" if per == "auto" else "TeleOp"
            cell = pretty_cell(u["target"])
            tag = f"{gname.title()} {i} of {len(items)}" if len(items) > 1 else gname.title()
            dist = f'{float(u["dist_in"]):.0f} in' if u["dist_in"] else ""
            name = f"c{gi}_{i}"
            parts.append(card(f"{name}_in", [(f"{tag}", 40, "0xf2c14e"),
                                              (f"{m}   {per_name}   (about {fmt_t(into_period)} into {per_name})", 48, "white"),
                                              (f"Launching at the {cell}" + (f", {dist} away" if dist else ""), 36, "0x9aa4b2"),
                                              ("Watch where the pollen go", 32, "0x9aa4b2")], tmp))
            parts.append(cut(f"{name}_clip", src, t0, t1, f"{m}  {per_name}   {tag}", sal_rel, tmp))
            acc = f"{100 * S / L:.0f}%" if L else "-"
            parts.append(card(f"{name}_out", [(f"Launched {L}   Scored {S}   ({acc})", 56, "white"),
                                               (f"Cycle time {cyc_len:.1f} s", 44, "0xf2c14e"),
                                               (f"{m}   {per_name}   {cell}", 34, "0x9aa4b2")], tmp))
            cue.append(f"- **{tag}: {m} {per_name}**, {cell}{', ' + dist if dist else ''}: launched {L}, scored {S} ({acc}). "
                       f"Cycle time {cyc_len:.1f} s. Source video {t0:.1f}-{t1:.1f} s ({t1 - t0:.0f} s clip, {len(sal_rel)} salvo(s)). "
                       f"Tags: {u['tags'] or 'none'}. Cycle id `{u['cycle']}`.")
    lst = tmp / "list.txt"
    lst.write_text("".join(f"file '{p}'\n" for p in parts), encoding="utf-8")
    final = OUT / "best_worst_cycles.mp4"
    run(["ffmpeg", "-v", "error", "-y", "-f", "concat", "-safe", "0", "-i", "list.txt", "-c", "copy",
         "-movflags", "+faststart", str(final.resolve())], cwd=tmp)
    nl = chr(10)
    intro = ("# Best and worst cycles, Novi 2026" + nl + nl +
             f"Each clip starts where the previous cycle's last salvo ended and runs {POST:g} s past this cycle's last salvo. "
             "Best = TeleOp cycles that landed 4 pollen in the shortest time; worst = the longest TeleOp cycles "
             "(cycle time = previous cycle's last salvo to this cycle's last salvo; the first cycle of a period is left out). "
             "Longest is by time only, so a long cycle can still have scored everything. "
             "Defended = the Q40 cycle where a defender bumped our shot off." + nl)
    (OUT / "cue_sheet.md").write_text(intro + nl.join(cue) + nl, encoding="utf-8")
    print("wrote", final)


if __name__ == "__main__":
    main()
