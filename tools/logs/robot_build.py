"""Which build is on the robot: reads the Robot Controller app's install time from the hub over adb (USB) and matches it to
build-history/builds.csv (one line per Gradle build on this PC: time, commit, branch, clean/dirty, fingerprint, ...).

    python tools/logs/robot_build.py            # once: the build on the robot (or, with no hub, the last build on this PC)
    python tools/logs/robot_build.py --watch    # keep watching (every --every s, default 60); one line each time the app is (re)installed

The hub's clock is not the PC's (it ran about 62 min ahead on 2026-12-12), so the install time is moved to the PC's clock by the
offset read from the hub at the same moment. The matched build is the last line of builds.csv at or before the install (within
--window minutes). A build is not proof of an install; the install time is. Only the standard library and adb are needed.
"""
import argparse, csv, datetime, os, subprocess, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pull_logs import find_adb  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BUILDS = os.path.join(ROOT, "build-history", "builds.csv")
PKG = "com.qualcomm.ftcrobotcontroller"


def adb(adb_path, *args, timeout=10):
    try:
        p = subprocess.run([adb_path, *args], capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (subprocess.TimeoutExpired, OSError):
        return 1, ""


def hub_install(adb_path):
    """(install time on the PC's clock, the hub's raw text) or (None, why)."""
    rc, out = adb(adb_path, "get-state")
    if rc != 0 or "device" not in out:
        return None, "no hub (plug it in over USB)"
    rc, out = adb(adb_path, "shell", "dumpsys", "package", PKG)
    line = next((l.strip() for l in out.splitlines() if "lastUpdateTime=" in l), None)
    if not line:
        return None, "the Robot Controller app was not found on the hub"
    raw = line.split("=", 1)[1].strip()
    rc, hub_now = adb(adb_path, "shell", "date", "+%s")
    pc_now = time.time()
    try:
        offset = int(hub_now.strip()) - pc_now          # hub clock minus PC clock (s)
        hub_tz = adb(adb_path, "shell", "date", "+%z")[1].strip()
        inst = datetime.datetime.strptime(raw + " " + hub_tz, "%Y-%m-%d %H:%M:%S %z").timestamp()
    except ValueError:
        return None, "could not read the hub's clock (" + raw + ")"
    # the hub has no clock battery: after a power-up it reads 1969 until the Driver Station sets it (2026-12-12 17:42); then use the last good offset
    if abs(offset) > 6 * 3600 and inst < 946684800:   # installed while the clock was unset too (both in 1969/70): the time since the install is still right
        return datetime.datetime.fromtimestamp(pc_now - (int(hub_now.strip()) - inst)), raw
    if abs(offset) > 6 * 3600:
        saved = _load_offset()
        if saved is None:
            return None, "the hub's clock is not set (it reads 1970; connect the Driver Station once) and no earlier offset is saved"
        offset = saved
    else:
        _save_offset(offset)
    return datetime.datetime.fromtimestamp(inst - offset), raw


OFFSET_FILE = os.path.join(ROOT, "robot-logs", "hub_clock_offset.txt")


def _load_offset():
    try:
        with open(OFFSET_FILE, encoding="utf-8") as f:
            return float(f.read().strip())
    except (OSError, ValueError):
        return None


def _save_offset(offset):
    try:
        with open(OFFSET_FILE, "w", encoding="utf-8") as f:
            f.write("%.1f" % offset)
    except OSError:
        pass


def builds():
    if not os.path.exists(BUILDS):
        return []
    out = []
    with open(BUILDS, newline="", encoding="utf-8") as f:
        for r in csv.reader(f):
            try:
                out.append((datetime.datetime.strptime(r[0], "%Y-%m-%d %H:%M:%S"), r))
            except (ValueError, IndexError):
                pass
    return out


def head_commit():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    except OSError:
        return "?"


def describe(inst, window_min):
    bl = [b for b in builds() if b[0] <= inst + datetime.timedelta(seconds=30)]
    if not bl:
        return "no build on this PC before it"
    t, r = bl[-1]
    age = (inst - t).total_seconds() / 60.0
    state = r[3] if len(r) > 3 else "?"
    extra = "" if state == "clean" else f" with uncommitted changes ({r[5] if len(r) > 5 else '?'} file(s), fingerprint {r[4] if len(r) > 4 else '?'})"
    head = head_commit()
    note = ""
    if not (r[1].startswith(head) or head.startswith(r[1])):
        same = subprocess.run(["git", "diff", "--quiet", r[1], "HEAD", "--", "TeamCode", "FtcRobotController"], cwd=ROOT).returncode == 0
        note = f"  (the repo is now at {head}; the robot code is the same)" if same else f"  NOTE: the repo is now at {head} with ROBOT CODE changes the robot does not have"
    if age > window_min:
        return f"most likely {r[1]}{extra} (the last build on this PC, {t:%H:%M:%S}, {age:.0f} min before the install: check){note}"
    return f"{r[1]}{extra} (built {t:%H:%M:%S} on this PC){note}"


def once(adb_path, window_min):
    inst, raw = hub_install(adb_path)
    if inst is None:
        bl = builds()
        last = f"{bl[-1][1][1]} at {bl[-1][0]:%Y-%m-%d %H:%M:%S}" if bl else "none"
        print(f"ROBOT BUILD: {raw}. The last build on this PC: {last} (built is not proof of installed).")
        return None
    print(f"ROBOT BUILD: installed {inst:%Y-%m-%d %H:%M:%S} (PC clock; hub says {raw}): {describe(inst, window_min)}")
    return inst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--every", type=float, default=60.0)
    ap.add_argument("--window", type=float, default=15.0)
    a = ap.parse_args()
    adb_path = find_adb()
    if not adb_path:
        print("ROBOT BUILD: adb not found")
        return 1
    if not a.watch:
        once(adb_path, a.window)
        return 0
    seen, connected = None, None
    while True:
        inst, raw = hub_install(adb_path)
        now_conn = inst is not None
        if now_conn != connected:
            print(f"ROBOT BUILD WATCH: hub {'connected' if now_conn else 'not connected'} at {datetime.datetime.now():%H:%M:%S}", flush=True)
            connected = now_conn
        if inst is not None:
            if seen is None:
                print(f"ROBOT BUILD on the hub: installed {inst:%Y-%m-%d %H:%M:%S}: {describe(inst, a.window)}", flush=True)
            elif abs((inst - seen).total_seconds()) > 5:
                print(f"ROBOT PROGRAMMED at {inst:%H:%M:%S}: {describe(inst, a.window)}", flush=True)
            seen = inst
        time.sleep(a.every)


if __name__ == "__main__":
    sys.exit(main() or 0)
