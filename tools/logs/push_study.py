"""Summarise a pusher speed study run of the Shot Consistency Test (STUDY_PUSH_POWERS, 2026-12-10 late) from its log.

    python tools/logs/push_study.py robot-logs/<day>/<time>_bringup.log

Per pusher power: the salvos counted, the arm's measured speed at each element's exit (mean, deg/s), the flywheel's speed met
per element (mean) and its spread within a salvo, from the SHOT lines. The landing heights come from the video
(tools/video/shot_study_video.py + shot_study_fit.py, which group by the same power).
"""
import re, sys, collections
import numpy as np

shots = collections.defaultdict(list)
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    if ",SHOT " not in line or "PUSH power" not in line:
        continue
    pw = float(re.search(r"PUSH power ([0-9.]+)", line).group(1))
    arm = [float(v) if v != "-" else np.nan for v in re.search(r"arm at exits deg/s \[([^\]]*)\]", line).group(1).split()]
    spread = re.search(r"spread \(st dev\) ([0-9.]+)", line)
    mean_met = re.search(r"speed met: mean ([0-9.]+)", line)
    shots[pw].append(dict(arm=arm, spread=float(spread.group(1)) if spread else np.nan,
                          met=float(mean_met.group(1)) if mean_met else np.nan))

if not shots:
    print("no pusher speed study SHOT lines (PUSH power ...) in this log"); sys.exit(1)
print(f"{'power':>5}  {'salvos':>6}  arm at exits, deg/s (el1 el2 el3 el4)   wheel met mean  within-salvo sd")
for pw in sorted(shots):
    s = shots[pw]
    n = max(len(x["arm"]) for x in s)
    arm = np.array([x["arm"] + [np.nan] * (n - len(x["arm"])) for x in s])
    print(f"{pw:5.2f}  {len(s):6d}  " + " ".join(f"{v:5.0f}" for v in np.nanmean(arm, axis=0)) +
          f"   (sd {np.nanstd(arm):.0f})        {np.nanmean([x['met'] for x in s]):6.0f}          {np.nanmean([x['spread'] for x in s]):5.1f}")
