"""Reads one robot run log into a small structure (prototype, used by health_watch.py).

A log has '# ...' header lines, 'E,<t>,<text>' events, 'H,...' header rows naming the columns of the 'S,...' sample rows that follow.
"""
import math
import os
import re

NAME = re.compile(r"^# (.*?), opened (\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)")
BUILD = re.compile(r"^# Build: commit (\w+)")


def fnum(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    if math.isnan(v) or math.isinf(v):
        return None
    return v


class Run:
    def __init__(self, path):
        self.path = path
        self.name = None        # opmode name, e.g. 'TeleOp - Competition'
        self.opened = None      # 'YYYY-MM-DD HH:MM:SS' (hub clock)
        self.build = None
        self.events = []        # (t, text)
        self.cols = None        # names of the sample columns (the last H row wins if the set changes)
        self.rows = []          # list of dicts col -> raw string
        self.t_start = None     # time of 'RUN STARTED'
        self.t_end = None
        self.header_shift = False
        self._read()

    def _read(self):
        cols = None
        fixed = None
        with open(self.path, encoding="utf-8", errors="ignore") as fh:
            for line in fh:
                if line.startswith("S,"):
                    if cols is None:
                        continue
                    p = line.rstrip("\n").split(",")[1:]
                    use = cols
                    if len(p) == len(cols) - 1 and "fly_read_ms" in cols:
                        # logs since 2026-12-10 evening: the header names fly_read_ms but the rows do not carry it (the format string is one %s short),
                        # so every name after fly_ticks is one place off. Drop the name to line the rest up.
                        if fixed is None:
                            fixed = [c for c in cols if c != "fly_read_ms"]
                            self.header_shift = True
                        use = fixed
                    elif len(p) < len(cols) - 2:
                        continue
                    self.rows.append(dict(zip(use, p)))
                elif line.startswith("E,"):
                    p = line.rstrip("\n").split(",", 2)
                    if len(p) < 3:
                        continue
                    t = fnum(p[1])
                    if t is None:
                        continue
                    self.events.append((t, p[2]))
                    if p[2].startswith("RUN STARTED") and self.t_start is None:
                        self.t_start = t
                elif line.startswith("H,"):
                    cols = line.rstrip("\n").split(",")[1:]
                    self.cols = cols
                    fixed = None
                elif line.startswith("#"):
                    m = NAME.match(line)
                    if m:
                        self.name, self.opened = m.group(1), m.group(2)
                    m = BUILD.match(line)
                    if m:
                        self.build = m.group(1)
        if self.opened is None:
            # fall back on the folder and file name: robot-logs/2026-12-12/170046_teleop.log
            d = os.path.basename(os.path.dirname(self.path))
            b = os.path.basename(self.path)
            if re.match(r"\d{6}_", b):
                self.opened = "%s %s:%s:%s" % (d, b[0:2], b[2:4], b[4:6])
        ts = [fnum(r.get("t")) for r in self.rows]
        ts = [t for t in ts if t is not None]
        if self.t_start is None and ts:
            self.t_start = ts[0]
        if ts:
            self.t_end = ts[-1]

    # ---- helpers ----
    def col(self, name):
        """(t, value) pairs of a numeric column, rows after the start only."""
        out = []
        if not self.cols or name not in self.cols:
            return out
        for r in self.rows:
            t = fnum(r.get("t"))
            v = fnum(r.get(name))
            if t is None or v is None:
                continue
            out.append((t, v))
        return out

    def has(self, name):
        return bool(self.cols) and name in self.cols

    def ev(self, prefix):
        return [(t, x) for t, x in self.events if x.startswith(prefix)]

    def ev_re(self, rx):
        out = []
        for t, x in self.events:
            m = rx.search(x)
            if m:
                out.append((t, m))
        return out

    @property
    def run_sec(self):
        if self.t_start is None or self.t_end is None:
            return 0.0
        return max(0.0, self.t_end - self.t_start)
