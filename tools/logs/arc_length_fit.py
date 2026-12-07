"""Fits the arc-length model of the pusher to the EXIT marks of Pusher Index Test logs (the BRINGUP kind; the opmode was deleted 2026-12-07, so this reads old logs only).

    python tools/logs/arc_length_fit.py                         # the three 2026-11-15 logs: 213503, 214130, 215318
    python tools/logs/arc_length_fit.py path\to\a_bringup.log ...

The model (the user's, 2026-11-16): each element takes an arc length of the track (its width, in pusher arm degrees). The arm pushes the BACK of the stack, so the
element in position k of a load of n leaves when the arm has turned

    exit_k = C[type of k]  -  the sum of the widths of the elements behind it (k+1 .. n)

past the HOLD the load started from. C is the arm angle at which an element resting directly on the arm leaves (one per type: a nectar is bigger, so it meets the
flywheel earlier). Where a type's reference point sits follows from the fit: alpha = (C_pollen - C_nectar) / (w_nectar - w_pollen) is 0 for the element's back
edge, 0.5 for its center, 1 for its front edge.

What the log gives: an EXIT mark names the step in which the user saw an element leave, so the true exit angle lies between that step's start and its settled
angle (15 deg wide, or 5). The fit uses the middle of that range with a standard error of width / sqrt(12); "in" counts the predictions that fall inside the range.
The element's type is NOT in the log: it is taken from the flywheel servo position during that step (POLLEN or NECTAR), the user moved the servo to suit the
element. Loads are split by the arm's revolution.

Models, each adds terms to the one above:
  A  widths only (4 numbers)
  B  + the element resting on the arm counts shorter by e (the last pair of a stack comes out closer together than the others)
  C  + a mixed pair (pollen directly ahead of nectar, nectar directly ahead of pollen) is longer by d_PN / d_NP than the two half widths
Each is fitted to the 15 deg steps alone, then the 5 deg steps are compared with that fit (they come out later: see the output), then to both with one offset.
"""
import math
import os
import re
import sys

import numpy as np

STEP = re.compile(r"E,([\d.]+),STEP (\d+): commanded ([\d.]+) deg, .*?SETTLED at [-\d.]+ deg past HOLD \(([-\d.]+) deg turned.*?= moved ([-\d.]+) deg"
                  r".*?\(DIP (-?\d+)\).*?flywheel position (\w+)")
EXIT = re.compile(r"E,([\d.]+),EXIT (\d+): an element LEFT with the arm at [-\d.]+ deg past HOLD \(([-\d.]+) deg turned since the run's start, step (\d+),")
DEFAULT_LOGS = ["213503", "214130", "215318"]
COARSE_DEG = 30.0  # a step wider than this says too little about the exit angle to fit


def read_loads(path):
    """The loads of one log: a list of lists of exits (dicts: lo, hi in arm degrees past the load's HOLD, step size, type P / N, dip), front element first."""
    steps, exits = {}, []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = STEP.match(line)
            if m:
                steps[int(m.group(2))] = dict(cmd=float(m.group(3)), hi=float(m.group(4)), lo=float(m.group(4)) - float(m.group(5)), dip=int(m.group(6)),
                                              kind=m.group(7)[0])
                continue
            m = EXIT.match(line)
            if m:
                exits.append(int(m.group(4)))
    loads = {}
    for n in exits:
        s = steps.get(n)
        if s is None:
            continue
        rev = math.floor(((s["lo"] + s["hi"]) / 2 - 90.0) / 360.0)
        loads.setdefault(rev, []).append(dict(lo=s["lo"] - 360.0 * rev, hi=s["hi"] - 360.0 * rev, cmd=s["cmd"], kind=s["kind"], dip=s["dip"]))
    name = os.path.basename(path)[:6]
    return [dict(log=name, exits=loads[r], order="".join(e["kind"] for e in loads[r])) for r in sorted(loads)]


def row(load, k, model, five_offset):
    """The design row of element k (0-based) of a load: columns C_P, C_N, w_P, w_N, [e], [d_PN, d_NP], [5 deg offset]."""
    kinds = load["order"]
    behind = kinds[k + 1:]
    r = [1.0 if kinds[k] == "P" else 0.0, 1.0 if kinds[k] == "N" else 0.0, -float(behind.count("P")), -float(behind.count("N"))]
    if model in "BC":
        r.append(1.0 if behind else 0.0)
    if model == "C":
        pairs = [kinds[i:i + 2] for i in range(k, len(kinds) - 1)]
        r += [-float(pairs.count("PN")), -float(pairs.count("NP"))]
    if five_offset:
        r.append(1.0 if load["exits"][k]["cmd"] < 10.0 else 0.0)
    return r


def names(model, five_offset):
    n = ["C_pollen", "C_nectar", "w_pollen", "w_nectar"]
    if model in "BC":
        n.append("e (on the arm)")
    if model == "C":
        n += ["d_PN", "d_NP"]
    if five_offset:
        n.append("5 deg steps later by")
    return n


def points(loads, want):
    out = []
    for load in loads:
        for k, e in enumerate(load["exits"]):
            if e["hi"] - e["lo"] <= COARSE_DEG and want(e):
                out.append((load, k, e))
    return out


def fit(pts, model, five_offset=False):
    x = np.array([row(load, k, model, five_offset) for load, k, e in pts])
    y = np.array([(e["lo"] + e["hi"]) / 2 for load, k, e in pts])
    sd = np.array([(e["hi"] - e["lo"]) / math.sqrt(12.0) for load, k, e in pts])
    xw, yw = x / sd[:, None], y / sd
    beta, _, rank, _ = np.linalg.lstsq(xw, yw, rcond=None)
    res = y - x @ beta
    dof = max(1, len(y) - rank)
    chi2 = float(np.sum((res / sd) ** 2))
    cov = np.linalg.pinv(xw.T @ xw) * max(1.0, chi2 / dof)
    return dict(beta=beta, err=np.sqrt(np.diag(cov)), res=res, rms=float(np.sqrt(np.mean(res ** 2))), worst=float(np.max(np.abs(res))), chi2=chi2, dof=dof,
                rank=rank, cols=x.shape[1], inside=int(sum(e["lo"] - 0.05 <= p <= e["hi"] + 0.05 for (load, k, e), p in zip(pts, x @ beta))))


def show(title, pts, model, five_offset=False):
    f = fit(pts, model, five_offset)
    print(f"\n{title}: {len(pts)} exits, {f['cols']} numbers" + ("" if f["rank"] == f["cols"] else f" (only {f['rank']} can be told apart)"))
    for n, b, s in zip(names(model, five_offset), f["beta"], f["err"]):
        print(f"    {n:22s} {b:7.1f}  +/- {s:4.1f}")
    b = f["beta"]
    if abs(b[3] - b[2]) > 1e-6:
        print(f"    alpha {(b[0] - b[1]) / (b[3] - b[2]):.2f}  (0 back edge, 0.5 center, 1 front edge)")
    print(f"    left over: rms {f['rms']:.1f} deg, worst {f['worst']:.1f} deg, {f['inside']} of {len(pts)} inside the marked range, "
          f"chi2 {f['chi2']:.1f} for {f['dof']} (about 1 per exit = no more than the step width explains)")
    return f


def main():
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    paths = sys.argv[1:] or [os.path.join(root, "robot-logs", "2026-11-15", n + "_bringup.log") for n in DEFAULT_LOGS]
    loads = []
    for p in paths:
        loads += read_loads(p)
    if not loads:
        print("no EXIT marks found")
        return

    print("LOADS (front element first; the range each element left in, arm degrees past the load's HOLD; type from the servo position)")
    for load in loads:
        cells = "  ".join(f"{e['kind']} {e['lo']:5.1f}-{e['hi']:5.1f}" + ("*" if e["hi"] - e["lo"] > COARSE_DEG else "") for e in load["exits"])
        print(f"  {load['log']}  {load['exits'][0]['cmd']:4.0f} deg steps  {load['order']:5s} {cells}")
    print("  * = a coarse step, left out of the fits")

    slow = points(loads, lambda e: e["cmd"] >= 10.0)
    fine = points(loads, lambda e: e["cmd"] < 10.0)
    both = slow + fine
    fits = {}
    for model, label in (("A", "widths only"), ("B", "+ shorter on the arm"), ("C", "+ mixed pairs")):
        fits[model] = show(f"MODEL {model} ({label}), 15 deg steps", slow, model)

    print("\nPER EXIT, 15 deg steps (the middle of the marked range minus the model, deg)")
    print("  load   order  k type   marked range     A      B      C")
    for i, (load, k, e) in enumerate(slow):
        print(f"  {load['log']} {load['order']:5s} {k + 1}  {e['kind']}    {e['lo']:5.1f}-{e['hi']:5.1f}  " + "  ".join(f"{fits[m]['res'][i]:+5.1f}" for m in "ABC"))

    if fine:
        print("\n5 DEG STEPS against the 15 deg fit (the middle of the marked range minus the model, deg; + = left LATER than the 15 deg steps say)")
        for model in "AB":
            beta = fits[model]["beta"]
            print(f"  model {model}: " + "  ".join(f"{load['order']}#{k + 1} {(e['lo'] + e['hi']) / 2 - float(np.dot(row(load, k, model, False), beta)):+.1f}"
                                                  for load, k, e in fine))
        for model, label in (("A", "widths only"), ("B", "+ shorter on the arm")):
            show(f"MODEL {model} ({label}), 15 and 5 deg steps with one offset", both, model, True)

    b = fits["B"]["beta"]
    print("\nWHAT MODEL B SAYS (15 deg steps; arm degrees past HOLD; slow steps at 400 ticks/s, NOT launch speed)")
    print("  load    stack length   each element leaves at")
    for order in ("PPPP", "NPPP", "PNPP", "PPNP", "PPPN", "NNPP", "NPNP", "PNNP", "PNPN", "PPNN", "NPPN", "NNN", "NNNP"):
        load = dict(order=order, exits=[dict(cmd=15.0)] * len(order))
        length = order.count("P") * b[2] + order.count("N") * b[3]
        print(f"  {order:5s}   {length:6.0f}         " + "  ".join(f"{t} {float(np.dot(row(load, k, 'B', False), b)):5.0f}" for k, t in enumerate(order)))


if __name__ == "__main__":
    main()
