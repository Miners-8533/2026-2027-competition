"""
FLYWHEEL STUDY, one command (2026-12-09, user: less human intervention; built, not run on real logs): finds the logs of the two flywheel study opmodes and runs the right analysis on each.

  python tools/logs/fly_study.py              the newest day folder in robot-logs/
  python tools/logs/fly_study.py --pull       pull the logs from the hub first (tools/logs/pull_logs.py), then the newest day
  python tools/logs/fly_study.py <folder or log> ...

A log is recognised by its first line: "Flywheel Characterization" -> fly_char.py (each log on its own); "Model Flywheel Test" -> model_fly_compare.py (all of them together:
the adoption rule wants every session); then the CS4 sweep check (load_fit.py sweep) on every one of them, which says from what passed CS4 whether the load the robot believed
(the sensors' letters at the shot) is what went through. The output is printed and also written to fly_study_<day>.txt beside the logs.
"""
import glob
import io
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", "robot-logs"))


def head(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.readline()
    except OSError:
        return ""


def logs_in(targets):
    out = []
    for t in targets:
        if os.path.isdir(t):
            out += sorted(glob.glob(os.path.join(t, "*.log")))
        elif os.path.isfile(t):
            out.append(t)
    return out


def newest_day():
    days = sorted(d for d in glob.glob(os.path.join(ROOT, "20??-??-??")) if os.path.isdir(d))
    return days[-1] if days else None


def run(script, args, buf):
    cmd = [sys.executable, os.path.join(HERE, script)] + args
    buf.write("\n" + "=" * 100 + "\n$ " + " ".join([script] + [os.path.relpath(a) if os.path.exists(a) else a for a in args]) + "\n")
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    buf.write(r.stdout)
    if r.returncode != 0:
        buf.write("\n[%s FAILED, exit %d]\n%s" % (script, r.returncode, r.stderr[-3000:]))


def main():
    argv = sys.argv[1:]
    if "--pull" in argv:
        argv.remove("--pull")
        subprocess.run([sys.executable, os.path.join(HERE, "pull_logs.py")], check=False)
    targets = argv or ([newest_day()] if newest_day() else [])
    if not targets:
        print("no log folder found under " + ROOT)
        return
    logs = logs_in(targets)
    char = [p for p in logs if "Flywheel Characterization" in head(p)]
    mft = [p for p in logs if "Model Flywheel Test" in head(p)]
    buf = io.StringIO()
    buf.write("FLYWHEEL STUDY: %d log(s) looked at in %s; %d Flywheel Characterization, %d Model Flywheel Test\n" % (len(logs), ", ".join(targets), len(char), len(mft)))
    for p in char:
        run("fly_char.py", [p], buf)
    if mft:
        run("model_fly_compare.py", mft, buf)
    # the CS4 sweep check needs CS4 read DURING the sweep: a characterization log only has that with TRACK_IN_SHOT on (off by default, the wheel's samples come first)
    swept = [p for p in char if "track sensors in a shot true" in open(p, encoding="utf-8", errors="replace").read(200000)] + mft
    if swept:
        run("load_fit.py", ["sweep"] + swept, buf)
    if len(swept) < len(char) + len(mft):
        buf.write("\n(the CS4 sweep check skipped for %d characterization log(s): the track sensors were not read during the shots, TRACK_IN_SHOT off)\n" % (len(char) + len(mft) - len(swept)))
    if not (char or mft):
        print(buf.getvalue() + "nothing to analyse: no log of either opmode")
        return
    text = buf.getvalue()
    print(text)
    day = os.path.basename(os.path.normpath(targets[0])) if os.path.isdir(targets[0]) else "selected"
    outdir = targets[0] if os.path.isdir(targets[0]) else os.path.dirname(os.path.abspath(targets[0]))
    path = os.path.join(outdir, "fly_study_%s.txt" % day)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    print("written to " + path)


if __name__ == "__main__":
    main()
