"""
Pollen-only flag replay (2026-12-09, PC only, nothing on the robot).

The question: can a stream that answers only "is everything held pollen?" decide at the driver's launch press, so an all-pollen load launches at once
(one sweep at pollen settings, no count, no gate), and only a load it cannot prove all-pollen goes to the usual tracker / launch gate / mixed salvo?

The flag, from every track sensor read (the TR lines), each read re-sorted from its raw values with the robot's limits (ElementCounter), NO debounce:
  * a read is POLLEN evidence (P), NOT-POLLEN evidence (red or blue nectar, other), EMPTY, or NO EVIDENCE (CS4 seeing the arm;
    and, with the faint floor, a read whose colour shift from that sensor's empty track is below FLOOR);
  * a sensor VETOES while its last K evidence reads are all not-pollen (no-evidence reads are skipped; an empty read clears the streak);
  * ALL-POLLEN = no sensor vetoes, at least one sensor's last evidence is pollen, and the load is FRESH: after a beam break block CS1 must have
    given K evidence reads (the new element seen), or FRESH_TIMEOUT_SEC passed with every sensor read since.
Eight variants: K = 1 or 2 (one not-pollen read vetoes, or two in a row), the faint floor off or FLOOR, and the veto from the current reads only
('now') or LATCHED until every sensor reads empty or the salvo ends (added after the first run: two nectars seen clearly were between sensors at the press).

The truth per launch is the CS4 sweep check (load_fit.py sweep: what passed CS4 during the salvo, grouped raw reads); the robot's own load is shown beside it.
The DANGEROUS error is ALL-POLLEN for a launch whose sweep saw a nectar. The gain is the press-to-start time of all-pollen launches the flag would start at once.

    python tools/logs/pollen_flag_replay.py robot-logs/2026-12-08/*teleop.log [--floor 0.07] [--list]
"""
import argparse
import math
import os
import re
import sys
import collections

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import load_fit as LF  # noqa: E402

# ElementCounter (keep in step): each sensor's empty track and the presence and class limits
BASE_ALPHA = [0.035, 0.126, 0.153, 0.128]
BASE_DIST = [8.26, 5.80, 4.10, 4.53]
BASE_SHARES = [(0.211, 0.422, 0.367), (0.220, 0.409, 0.371), (0.230, 0.428, 0.343), (0.248, 0.415, 0.337)]
DEBOUNCE_S = 0.150
FRESH_TIMEOUT_SEC = 0.6     # after a beam block with no CS1 sighting, the load is taken as it stands once this has passed and every sensor has been read since
DECIDE_WITHIN_SEC = 1.0     # how long after the press the flag may still become ALL-POLLEN in the replay (the freshness wait)


def shift_of(i, r, g, b):
    br, bg, bb = BASE_SHARES[i]
    return math.sqrt((r - br) ** 2 + (g - bg) ** 2 + (b - bb) ** 2)


def presence_next(was, i, r, g, b, a, d):
    ratio = a / max(BASE_ALPHA[i], 1e-6)
    rise = a - BASE_ALPHA[i]
    drop = 0.0 if (d is None or i == 2) else BASE_DIST[i] - d      # CS3: distance left out (CS3_PRESENCE_BY_DISTANCE false)
    s = shift_of(i, r, g, b)
    on = s >= 0.05 or (ratio >= 2.0 and rise >= 0.02) or drop >= 1.5
    off = s < 0.03 and ratio < 1.6 and drop < 0.8
    return (not off) if was else on


def kind_of(i, r, g, b):
    """ElementCounter.kindOf: A (arm, CS4 only), R, B, P, O, or '.' (an OTHER with the empty track's colour)."""
    if i == 3 and 0.34 <= b <= 0.42 and r <= 0.28 and abs(g - b) <= 0.10:
        k = "A"
    elif r >= 0.28 and r >= b - 0.01 and g <= 0.42 and b < 0.34:
        k = "R"
    elif b >= 0.40 and b - g >= 0.04 and r <= 0.25:
        k = "B"
    elif g >= 1.5 * b and r <= 0.35:
        k = "P"
    else:
        k = "O"
    if k == "O" and shift_of(i, r, g, b) < (0.08 if i == 0 else 0.05):
        k = "."
    if k == "O" and i != 3 and g >= 1.4 * b and r <= 0.35:
        k = "P"
    return k


def raw_letters(reads):
    """Adds 'raw' (the robot's rawSlot: no debounce) and 'shift' to every TR read, simulating the debounced presence it is based on."""
    present = [False] * 4
    cand = [False] * 4
    cand_t = [0.0] * 4
    for rd in reads:
        i = rd["sensor"]
        raw = presence_next(present[i], i, rd["r"], rd["g"], rd["b"], rd["alpha"], rd["dist"])
        if raw != cand[i]:
            cand[i], cand_t[i] = raw, rd["t"]
        if cand[i] != present[i] and rd["t"] - cand_t[i] >= DEBOUNCE_S:
            present[i] = cand[i]
        rd["raw"] = kind_of(i, rd["r"], rd["g"], rd["b"]) if raw else "."
        rd["shift"] = shift_of(i, rd["r"], rd["g"], rd["b"])


class Flag:
    """The pollen-only flag of one variant, fed read by read."""

    def __init__(self, k, floor, latch):
        self.k, self.floor, self.latch = k, floor, latch
        self.reset()

    def reset(self):
        self.last = [None] * 4        # last evidence per sensor: 'P', 'X' (not pollen), '.' (empty), None (nothing yet)
        self.streak = [0] * 4         # consecutive not-pollen evidence reads
        self.beam_t = None            # the last beam block not yet seen through
        self.cs1_after = 0            # CS1 evidence reads since that block
        self.read_after = [False] * 4
        self.latched = False          # LATCH: a veto holds until every sensor reads empty (or a salvo ends: reset)

    def beam(self, t):
        self.beam_t, self.cs1_after, self.read_after = t, 0, [False] * 4

    def feed(self, rd):
        i, k = rd["sensor"], rd["raw"]
        if self.beam_t is not None:
            self.read_after[i] = True
        if k == ".":
            self.last[i], self.streak[i] = ".", 0
            if self.latched and all(x == "." for x in self.last):
                self.latched = False   # the track reads empty: what was vetoed has left
            return
        if k == "A" or (self.floor > 0.0 and rd["shift"] < self.floor):
            return                    # no evidence either way
        if k == "P":
            self.last[i], self.streak[i] = "P", 0
        else:
            self.last[i], self.streak[i] = "X", self.streak[i] + 1
            if self.latch and self.streak[i] >= self.k:
                self.latched = True
        if i == 0 and self.beam_t is not None:
            self.cs1_after += 1

    def state(self, t):
        """'ALL-POLLEN', 'VETO', 'NOTHING' (no pollen seen) or 'WAIT' (an arrival not yet seen)."""
        if self.latched or any(s >= self.k for s in self.streak):
            return "VETO"
        if self.beam_t is not None:
            seen = self.cs1_after >= self.k
            timed = t - self.beam_t >= FRESH_TIMEOUT_SEC and all(self.read_after)
            if not (seen or timed):
                return "WAIT"
        return "ALL-POLLEN" if "P" in self.last else "NOTHING"


SUMMARY = re.compile(r"LAUNCH SUMMARY #(\d+) \[([^\]]*)\]: (\S+) of (\S+) .*?request to start ([\d.]+) s")


def sweep_truth(run, reads, L):
    """The CS4 sweep check's kinds for one launch: (kinds string such as 'P' or 'NP', reached, readout text), or None."""
    raw, source = LF.cs4_scan(run, reads, L["t0"], L["t1"])
    if len(raw) < 2:
        return None
    ts = next((t for t, e in run.events if L["t0"] <= t <= L["t1"] and (e.startswith("SALVO started") or e.startswith("MIXED SALVO started"))), None)
    before = [x for x in raw if ts is not None and x[3] <= ts]
    if before:
        turns = round((before[-1][0] - LF.norm_arm(before[-1][0])) / 360.0)
        if turns:
            raw = [(arm - 360.0 * turns, letter, read, t) for arm, letter, read, t in raw]
            raw = [x for x in raw if x[0] > -180.0 or x[3] > ts]
    if source == "TR lines":
        letters, _, _ = LF.cs4_group_letters([read for arm, letter, read, t in raw])
    else:
        letters = [letter for arm, letter, read, t in raw]
    scan, far = [], -1e9
    for (arm, letter, read, t), mine in zip(raw, letters):
        far = max(far, arm)
        scan.append((far, mine, t))
    runs, reached = LF.sweep_readout(scan, LF.SWEEP_LAG_SEC[source])
    failed = "[" in L["what"] and ("STALL" in L["what"] or "JAM" in L["what"])
    kinds = "".join(sorted(set(kind for kind, n, m, deg in runs if kind in ("P", "N"))))
    has_o = any(kind not in ("P", "N") for kind, n, m, deg in runs)
    return kinds, reached and not failed, has_o, LF.readout_text(runs)


def launches(run):
    """Each launch: request time, start time, summary fields, and find_launches' window for the sweep check."""
    out = []
    starts = [t for t, e in run.events if e.startswith("SALVO started") or e.startswith("MIXED SALVO started")]
    found = {round(L["t1"], 3): L for L in LF.find_launches(run)}
    for t, e in run.events:
        m = SUMMARY.match(e)
        if not m:
            continue
        st = max((s for s in starts if s <= t), default=None)
        if st is None:
            continue
        out.append(dict(t_sum=t, t_start=st, t_req=st - float(m.group(5)), wait=float(m.group(5)), status=m.group(2), kind=m.group(3), load=m.group(4),
                        L=found.get(round(t, 3))))
    return out


def replay(path, variants, listing):
    run = LF.Run(path)
    reads = LF.track_reads(run.events)
    if not reads:
        return []
    raw_letters(reads)
    beams = [t for t, e in run.events if e.startswith("BEAM BREAK blocked")]
    ends = [t for t, e in run.events if e.startswith("LAUNCH SUMMARY")]
    items = launches(run)
    results = []
    for it in items:
        truth = sweep_truth(run, reads, it["L"]) if it["L"] else None
        it["truth"] = truth
        it["verdicts"] = {}
    # walk the reads once per variant, deciding at each press
    for name, k, floor, latch in variants:
        flag = Flag(k, floor, latch)
        ri = bi = ei = 0
        for it in items:
            t_req = it["t_req"]
            deadline = t_req + DECIDE_WITHIN_SEC

            def advance(to):
                nonlocal ri, bi, ei
                while True:
                    nxt = min([x for x in ((reads[ri]["t"] if ri < len(reads) else None), (beams[bi] if bi < len(beams) else None),
                                           (ends[ei] if ei < len(ends) else None)) if x is not None], default=None)
                    if nxt is None or nxt > to:
                        return
                    if ei < len(ends) and ends[ei] == nxt:
                        ei += 1
                        flag.reset()   # a salvo ended: the track's load left (fixed 2026-12-09: it was skipped for every salvo, so only an all-empty track cleared the latch)
                    elif bi < len(beams) and beams[bi] == nxt:
                        flag.beam(nxt)
                        bi += 1
                    else:
                        flag.feed(reads[ri])
                        ri += 1

            advance(t_req)
            st = flag.state(t_req)
            decided_at = t_req if st == "ALL-POLLEN" else None
            if st == "WAIT":
                # the freshness wait: follow the reads until it decides or the deadline (beam blocks after the press are ignored: the launch is taken)
                while ri < len(reads) and reads[ri]["t"] <= deadline:
                    flag.feed(reads[ri])
                    ri += 1
                    s2 = flag.state(reads[ri - 1]["t"])
                    if s2 != "WAIT":
                        st = s2
                        if s2 == "ALL-POLLEN":
                            decided_at = reads[ri - 1]["t"]
                        break
            it["verdicts"][name] = (st, None if decided_at is None else decided_at - t_req)
            advance(it["t_sum"])   # through the salvo to its summary
    for it in items:
        it["log"] = os.path.basename(path)
        results.append(it)
    return results


def truth_class(it):
    tr = it["truth"]
    if tr is None:
        return "no sweep reads"
    kinds, reached, has_o, text = tr
    if "N" in kinds:
        return "nectar"
    if kinds == "P" and reached and not has_o:
        return "pollen only"
    if kinds == "P":
        return "pollen, sweep not complete" if not reached else "pollen + unknown"
    return "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--floor", type=float, default=0.07)
    ap.add_argument("--list", action="store_true", help="list every launch with its truth and each variant's answer")
    args = ap.parse_args()
    variants = []
    for latch in (False, True):
        for floor in (0.0, args.floor):
            for k in (1, 2):
                variants.append(("%s K%d %s" % ("LATCH" if latch else "now  ", k, "floor %.2f" % floor if floor else "no floor  "), k, floor, latch))
    allits = []
    for p in args.logs:
        try:
            allits += replay(p, variants, args.list)
        except Exception as e:   # a log the reader cannot take
            print("skipped %s: %s" % (p, e))
    ok = [it for it in allits if it["kind"] != "EJECT"]
    tc = collections.Counter(truth_class(it) for it in ok)
    po = [it for it in ok if truth_class(it) == "pollen only"]
    ne = [it for it in ok if truth_class(it) == "nectar"]
    print("launches %d from %d logs (ejects left out) | truth by the CS4 sweep check: %s" % (len(ok), len(args.logs), dict(tc)))
    print("now = the sensors' current reads only; LATCH = a veto holds until the track reads empty or the salvo ends; K = not-pollen reads in a row that veto")
    print()
    print("%-26s | %-31s | %-24s | %s" % ("variant", "pollen-only %d: caught / fallback" % len(po), "nectar %d: DANGEROUS" % len(ne), "press-to-start saved on caught pollen-only"))
    dangerous_by = {}
    for name, k, floor, latch in variants:
        npo = sum(1 for it in po if it["verdicts"][name][0] == "ALL-POLLEN")
        fb = collections.Counter(it["verdicts"][name][0] for it in po if it["verdicts"][name][0] != "ALL-POLLEN")
        dang = [it for it in ne if it["verdicts"][name][0] == "ALL-POLLEN"]
        dangerous_by[name] = dang
        saved = sorted(max(0.0, it["wait"] - it["verdicts"][name][1]) for it in po if it["verdicts"][name][0] == "ALL-POLLEN")
        waited = [it["verdicts"][name][1] for it in ok if it["verdicts"][name][0] == "ALL-POLLEN" and it["verdicts"][name][1] > 0.0]
        print("%-26s | %3d (%3.0f%%) / %-17s | %-24s | total %.1f s, > 0.3 s on %d, median %.2f, 90th %.2f%s" % (
            name, npo, 100.0 * npo / max(1, len(po)), ", ".join("%s %d" % kv for kv in sorted(fb.items())) or "none", "%d" % len(dang),
            sum(saved), sum(1 for x in saved if x > 0.3), LF.quantile(saved, 0.5) if saved else 0.0, LF.quantile(saved, 0.9) if saved else 0.0,
            "" if not waited else " | freshness wait on %d (longest %.2f s)" % (len(waited), max(waited))))
    others = [c for c in tc if c not in ("pollen only", "nectar")]
    for c in others:
        print("  %s %d: answers %s" % (c, tc[c], "; ".join("%s: %s" % (n.strip(), dict(collections.Counter(it["verdicts"][n][0] for it in ok if truth_class(it) == c))) for n, _, _, _ in variants[-2:])))
    print()
    for name, dang in dangerous_by.items():
        for it in dang:
            print("DANGEROUS [%s] %s %.1f %s of %s | sweep saw %s" % (name.strip(), it["log"], it["t_req"], it["kind"], it["load"], it["truth"][3]))
    for name, _, _, _ in variants:
        for it in po:
            if it["verdicts"][name][0] != "ALL-POLLEN" and name.startswith("LATCH"):
                print("fallback [%s] %s %.1f %s of %s -> %s" % (name.strip(), it["log"], it["t_req"], it["kind"], it["load"], it["verdicts"][name][0]))
    if args.list:
        for it in ok:
            print("%s %8.1f %-9s %-6s wait %.2f | truth %-26s %-28s | %s" % (it["log"], it["t_req"], it["kind"], it["load"], it["wait"], truth_class(it),
                  (it["truth"][3] if it["truth"] else "-")[:28], "  ".join("%s=%s%s" % ("".join(n.split()[:2]) + ("f" if "floor 0" in n else ""), v[0], "" if not v[1] else "+%.2f" % v[1]) for n, v in it["verdicts"].items())))


if __name__ == "__main__":
    main()
