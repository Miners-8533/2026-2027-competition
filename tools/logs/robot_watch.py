"""Watches the USB for the Control Hub (adb track-devices: an event the moment it is plugged in or out, no polling) and on each plug-in:
  1. the BUILD on the robot (the app's install time, matched to build-history/builds.csv; tools/logs/robot_build.py): up to date with the
     newest build on this PC, or not (then it keeps checking the install every --every s while plugged in, so an Android Studio install
     shows as ROBOT PROGRAMMED);
  2. PULLS THE LOGS (tools/logs/pull_logs.py), --pull-delay s after the plug-in, skipped when a build was made in the last --busy s
     (Android Studio may be installing: the next plug-in pulls them);
  3. for each new auto / TeleOp log, the OFFICIAL MATCH it most likely is (the FIRST API's start times for --code, team --team, against the
     log's RUN STARTED moved to the PC's clock): "LIKELY Q13 (official start 14:36:40, this run 14:36:41)" or "no official match near it".
     Labelling stays a person's decision: confirm it, then event_day.py label.
  4. the HEALTH WATCH (tools/logs/health/health_watch.py --brief): one line per WARN against the recent normal of each number, then a summary.
A new line in builds.csv while plugged in starts the install checks again. One line per event on stdout (for a watcher in Claude Code).

    python tools/logs/robot_watch.py --code USMISECMPWF
The FIRST API key: FTC_API_USER / FTC_API_TOKEN from the environment, or the user's saved environment (Windows registry); never printed.
"""
import argparse, datetime, json, os, re, subprocess, sys, threading, time, urllib.request, base64

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pull_logs import find_adb  # noqa: E402
import robot_build as rb  # noqa: E402

ROOT = rb.ROOT
LOGS = os.path.join(ROOT, "robot-logs")


def say(text):
    print(f"{datetime.datetime.now():%H:%M:%S} {text}", flush=True)


def api_key():
    u, t = os.environ.get("FTC_API_USER"), os.environ.get("FTC_API_TOKEN")
    if (not u or not t) and sys.platform == "win32":
        try:
            import winreg
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, "Environment") as k:
                u = u or winreg.QueryValueEx(k, "FTC_API_USER")[0]
                t = t or winreg.QueryValueEx(k, "FTC_API_TOKEN")[0]
        except OSError:
            pass
    return (u, t) if u and t else None


def official_matches(code, team, season):
    key = api_key()
    if not key or not code:
        return None
    auth = "Basic " + base64.b64encode(f"{key[0]}:{key[1]}".encode()).decode()
    out = []
    for level in ("qual", "playoff"):
        url = f"https://ftc-api.firstinspires.org/v2.0/{season}/matches/{code}?tournamentLevel={level}&teamNumber={team}"
        try:
            req = urllib.request.Request(url, headers={"Authorization": auth, "Accept": "application/json"})
            for m in json.load(urllib.request.urlopen(req, timeout=20)).get("matches", []):
                st = m.get("actualStartTime")
                if st:
                    out.append((m.get("description", "?"), datetime.datetime.fromisoformat(st[:19])))
        except Exception as e:  # noqa: BLE001
            say(f"OFFICIAL MATCHES not read ({level}): {type(e).__name__}")
    return out


def short_name(desc):
    m = re.match(r"Qualification (\d+)", desc)
    if m:
        return "Q" + m.group(1)
    return desc


def run_started_pc(path, hub_offset_s):
    """The RUN STARTED moment of a log on the PC's clock (None if not found)."""
    m = re.search(r"(\d{4}-\d{2}-\d{2})[\\/](\d{6})_", path)
    if not m:
        return None
    opened = datetime.datetime.strptime(m.group(1) + m.group(2), "%Y-%m-%d%H%M%S")
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                if ",RUN STARTED" in line:
                    sec = float(line.split(",")[1])
                    return opened + datetime.timedelta(seconds=sec - hub_offset_s)
    except OSError:
        return None
    return None


def hub_offset(adb_path):
    rc, out = rb.adb(adb_path, "shell", "date", "+%s")
    try:
        off = int(out.strip()) - time.time()
    except ValueError:
        return rb._load_offset()
    return rb._load_offset() if abs(off) > 6 * 3600 else off   # the hub's clock not set yet (reads 1969 after a power-up): the last good offset


def pull_and_match(adb_path, args):
    offset = hub_offset(adb_path)
    p = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "logs", "pull_logs.py")], cwd=ROOT, capture_output=True, text=True)
    new = [l.split()[1] for l in p.stdout.splitlines() if l.startswith("new ") or l.startswith("updated ")]
    summary = next((l for l in p.stdout.splitlines() if " new, " in l), p.stdout.strip().splitlines()[-1] if p.stdout.strip() else "no output")
    say(f"LOGS PULLED: {summary.strip()}")
    if p.returncode != 0:
        say(f"LOGS PULL problem (exit {p.returncode}): {(p.stderr or p.stdout).strip().splitlines()[-1:]}")
    runs = [n for n in new if re.search(r"_(auto|teleop)\.log$", n)]
    if new:   # the health watch (tools/logs/health): one line per WARN and a summary, against the recent normal of each number
        h = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "logs", "health", "health_watch.py"), "--brief"], cwd=ROOT, capture_output=True, text=True)
        for line in (h.stdout.strip().splitlines() or [f"HEALTH watch problem (exit {h.returncode}): {(h.stderr or '').strip().splitlines()[-1:]}"]):
            say(line)
    if not runs:
        return
    matches = official_matches(args.code, args.team, args.season) if args.code else None
    for n in runs:
        path = os.path.join(LOGS, n)
        t = run_started_pc(path, offset or 0.0)
        if t is None:
            say(f"NEW RUN {n}: no RUN STARTED line (stopped in INIT?)")
            continue
        if matches is None:
            say(f"NEW RUN {n}: started {t:%H:%M:%S} (PC clock); official times not read")
            continue
        best = min(matches, key=lambda m: abs((m[1] - t).total_seconds()), default=None)
        kind = "auto" if n.endswith("_auto.log") else "teleop"
        if best and abs((best[1] - t).total_seconds()) <= args.match_window:
            say(f"NEW RUN {n} ({kind}): LIKELY {short_name(best[0])} (official start {best[1]:%H:%M:%S}, this run {t:%H:%M:%S}); confirm before labelling")
        elif kind == "teleop":
            say(f"NEW RUN {n} (teleop): started {t:%H:%M:%S}; a match TeleOp follows its auto (same label if the auto matched)")
        else:
            say(f"NEW RUN {n} (auto): started {t:%H:%M:%S}, no official match within {args.match_window:.0f} s (practice?)")


def last_build_line():
    b = rb.builds()
    return b[-1][0] if b else None


class Watch:
    def __init__(self, adb_path, args):
        self.adb, self.args = adb_path, args
        self.connected = False
        self.checked_build = None      # the builds.csv time the robot was found up to date with
        self.lock = threading.Lock()

    def check_build(self, announce_same=True):
        inst, raw = rb.hub_install(self.adb)
        if inst is None:
            say(f"ROBOT BUILD: {raw}")
            return None, False
        newest = last_build_line()
        desc = rb.describe(inst, self.args.window)
        current = newest is not None and inst >= newest - datetime.timedelta(seconds=30)
        if current:
            if announce_same:
                say(f"ROBOT UP TO DATE: installed {inst:%H:%M:%S}: {desc}")
            self.checked_build = newest
        else:
            say(f"ROBOT NOT ON THE NEWEST BUILD: installed {inst:%H:%M:%S}: {desc}; the newest build on this PC is {newest:%H:%M:%S}")
        return inst, current

    def on_connect(self):
        say("HUB PLUGGED IN")
        inst, current = self.check_build()
        skipped = False
        time.sleep(self.args.pull_delay)
        newest = last_build_line()
        if newest and (datetime.datetime.now() - newest).total_seconds() < self.args.busy:
            say("LOGS NOT PULLED yet: a build was made in the last minute (Android Studio may be installing); they are pulled once the install is seen")
            skipped = True
        elif self.connected:
            pull_and_match(self.adb, self.args)
        # keep checking the install while plugged in and not current: every --fast s for --fast-for s after a new build appears in builds.csv (Android Studio installs right
        # after it builds; at 17:12 an install a few seconds before the unplug was missed by the 60 s check), else every --every s
        last_check = 0.0
        while self.connected:
            newest = last_build_line()
            fresh = newest is not None and (datetime.datetime.now() - newest).total_seconds() < self.args.fast_for
            due = time.time() - last_check >= (self.args.fast if fresh else self.args.every)
            if due and (self.checked_build is None or (newest and newest > self.checked_build)):
                last_check = time.time()
                inst2, raw2 = rb.hub_install(self.adb)
                if inst2 is not None and (inst is None or abs((inst2 - inst).total_seconds()) > 5):
                    say(f"ROBOT PROGRAMMED at {inst2:%H:%M:%S}: {rb.describe(inst2, self.args.window)}")
                    inst = inst2
                    if newest is not None and inst2 >= newest - datetime.timedelta(seconds=30):
                        self.checked_build = newest
                        say("ROBOT UP TO DATE now")
                    if skipped and self.connected:
                        skipped = False
                        time.sleep(self.args.pull_delay)
                        if self.connected:
                            pull_and_match(self.adb, self.args)
            time.sleep(1.0)

    def run(self):
        say("ROBOT WATCH started (adb track-devices)")
        proc = subprocess.Popen([self.adb, "track-devices"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        while True:
            head = b""
            while len(head) < 4:   # adb on Windows writes "\r\n" for each "\n" its length counts: skip line ends between messages
                c = proc.stdout.read(1)
                if not c:
                    say("ROBOT WATCH: adb track-devices ended")
                    return 1
                if c not in b"\r\n":
                    head += c
            try:
                n = int(head, 16)
            except ValueError:
                say(f"ROBOT WATCH: unexpected adb output {head!r}")
                return 1
            body = proc.stdout.read(n).decode(errors="replace") if n else ""
            now = any(l.strip().endswith("\tdevice") or l.strip().endswith(" device") for l in body.splitlines())
            if now and not self.connected:
                self.connected = True
                threading.Thread(target=self.on_connect, daemon=True).start()
            elif not now and self.connected:
                self.connected = False
                say("HUB UNPLUGGED")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--code", default="USMISECMPWF", help="FIRST event code for the official match times ('' = none)")
    ap.add_argument("--team", default="8533")
    ap.add_argument("--season", default="2026")
    ap.add_argument("--every", type=float, default=60.0, help="install checks while plugged in and not current (s)")
    ap.add_argument("--fast", type=float, default=2.0, help="install checks right after a new build (s)")
    ap.add_argument("--fast-for", type=float, default=180.0, help="how long after a new build the fast checks run (s)")
    ap.add_argument("--window", type=float, default=15.0)
    ap.add_argument("--pull-delay", type=float, default=10.0)
    ap.add_argument("--busy", type=float, default=0.0)
    ap.add_argument("--match-window", type=float, default=90.0, help="a run within this many s of an official start is that match")
    a = ap.parse_args()
    adb_path = find_adb()
    if not adb_path:
        say("ROBOT WATCH: adb not found")
        return 1
    return Watch(adb_path, a).run()


if __name__ == "__main__":
    sys.exit(main() or 0)
