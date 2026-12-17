"""Odometry Benchmark analysis (user, 2026-12-17): reads the BENCH SETUP / BENCH CHECK / BENCH MARK lines of an
"Odometry Benchmark" bringup log and prints the values per segment; writes every check to <log>_bench.csv.

    python tools/logs/odo_bench.py robot-logs/2026-12-17/203015_bringup.log [more logs ...]

What each segment gives (the truth is the robot squared into a corner; see OdometryBenchmark.java):
  0 squaring repeatability   the spread of the Pinpoint pose over squares with no reseed: the floor under everything else
  1 still                    heading drift at rest (deg/min) and position creep
  2 spins                    heading SCALE (the part of the error that follows the turn direction, % of the turn) and bias
  3 corner tours             per pod: the distance by its raw ticks against the true corner-to-corner distance (scale %,
                             and the ticks per mm that would make it right), plus the Pinpoint's own end error
  4 laps                     end error per lap, by power and direction
  5 bumps, 6 zigzag, 7 long  end error after impacts, fast sharp turns, and many laps with no check
The raw ticks are logged in every sample row too (pp_enc_x, pp_enc_y), so the pose can be recomputed later with other settings.
"""
import csv
import math
import re
import statistics
import sys
from pathlib import Path

KV = re.compile(r'(\w+)=("([^"]*)"|\(([^)]*)\)|(\S+))')


def parse_kv(text):
    out = {}
    for m in KV.finditer(text):
        k = m.group(1)
        v = m.group(3) if m.group(3) is not None else (m.group(4) if m.group(4) is not None else m.group(5))
        out[k] = v
    return out


def num(d, k):
    try:
        return float(d[k])
    except (KeyError, ValueError):
        return float('nan')


def read(log):
    setup, checks, marks = {}, [], []
    for line in Path(log).read_text(encoding='utf-8', errors='replace').splitlines():
        if not line.startswith('E,'):
            continue
        parts = line.split(',', 2)
        if len(parts) < 3:
            continue
        t, text = parts[1], parts[2]
        if text.startswith('BENCH SETUP'):
            setup = parse_kv(text)
        elif text.startswith('BENCH CHECK'):
            d = parse_kv(text)
            d['t'] = t
            checks.append(d)
        elif text.startswith('BENCH MARK'):
            marks.append((t, text))
    return setup, checks, marks


def fmt(x, f='%+.2f'):
    return 'nan' if x is None or (isinstance(x, float) and math.isnan(x)) else f % x


def report(log):
    setup, checks, marks = read(log)
    print('=' * 100)
    print(log)
    if not setup:
        print('  no BENCH SETUP line: not an Odometry Benchmark log')
        return
    tpm = float(setup.get('ticks_per_mm', '19.894367'))
    print('  %s  mode %s  segments %s  pinpoint %s (version %s)' % (setup.get('id'), setup.get('mode'), setup.get('segments'), setup.get('connection'), setup.get('device_version')))
    print('  offsets x %s / y %s mm, dirs %s / %s, pod %s (%.6f ticks/mm), yaw scalar %s' % (setup.get('x_offset_mm'), setup.get('y_offset_mm'), setup.get('x_dir'), setup.get('y_dir'),
                                                                                            setup.get('pod'), tpm, setup.get('yaw_scalar')))
    print('  field %s x %s in, robot %s x %s in, battery %s V, note: %s' % (setup.get('field_x_in'), setup.get('field_y_in'), setup.get('robot_length_in'), setup.get('robot_width_in'),
                                                                            setup.get('volt'), setup.get('note') or '-'))
    print('  %d checks, %d marks' % (len(checks), len(marks)))

    out = Path(str(log).rsplit('.', 1)[0] + '_bench.csv')
    keys = ['n', 't', 'seg', 'label', 'corner', 'true_x', 'true_y', 'true_h', 'pp_x', 'pp_y', 'pp_h', 'err_x', 'err_y', 'err_h', 'enc_x', 'enc_y', 'd_enc_x', 'd_enc_y', 'imu_turn',
            'path_in', 'turned_deg', 'power', 'reseed', 'status', 'volt']
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(keys)
        for c in checks:
            w.writerow([c.get(k, '') for k in keys])
    print('  checks -> %s' % out)

    by = {}
    for c in checks:
        by.setdefault(c.get('seg'), []).append(c)

    if '0' in by:
        xs = [num(c, 'pp_x') for c in by['0']]
        ys = [num(c, 'pp_y') for c in by['0']]
        hs = [num(c, 'pp_h') for c in by['0']]
        print('\n  0 SQUARING REPEATABILITY (%d squares, no reseed)' % len(xs))
        if len(xs) >= 2:
            print('    spread (max - min): x %.2f in, y %.2f in, heading %.2f deg; std x %.2f, y %.2f, h %.2f' % (
                max(xs) - min(xs), max(ys) - min(ys), max(hs) - min(hs), statistics.stdev(xs), statistics.stdev(ys), statistics.stdev(hs)))
        print('    errors below this are not distinguishable from the squaring itself')

    if '1' in by:
        c = by['1'][-1]
        m = re.search(r'still (\d+)', c.get('label', ''))
        sec = float(m.group(1)) if m else float('nan')
        print('\n  1 STILL %s s: heading %s deg (%s deg/min), position %s in; hub IMU turned %s deg' % (
            fmt(sec, '%.0f'), fmt(num(c, 'err_h')), fmt(num(c, 'err_h') * 60.0 / sec), fmt(math.hypot(num(c, 'err_x'), num(c, 'err_y')), '%.2f'), fmt(num(c, 'imu_turn'))))

    if '2' in by:
        print('\n  2 SPINS')
        ccw = [c for c in by['2'] if 'ccw' in c.get('label', '')]
        cw = [c for c in by['2'] if 'ccw' not in c.get('label', '')]
        for c in by['2']:
            print('    %-16s heading error %s deg, position %s in (Pinpoint turned %s deg; hub IMU %s deg)' % (
                c.get('label'), fmt(num(c, 'err_h')), fmt(math.hypot(num(c, 'err_x'), num(c, 'err_y')), '%.2f'), fmt(num(c, 'turned_deg'), '%.0f'), fmt(num(c, 'imu_turn'))))
        if ccw and cw:
            a, b = num(ccw[-1], 'err_h'), num(cw[-1], 'err_h')
            turns = re.search(r'(\d+)$', ccw[-1].get('label', ''))
            total = 360.0 * (float(turns.group(1)) if turns else 5)
            print('    follows the turn %s deg = heading SCALE %s %% (a yaw scalar of about %.5f would cancel it); same both ways %s deg (bias)' % (
                fmt((a - b) / 2), fmt(100 * (a - b) / 2 / total, '%+.3f'), 1.0 / (1.0 + (a - b) / 2 / total), fmt((a + b) / 2)))

    if '3' in by:
        print('\n  3 CORNER TOURS (the pods by their raw ticks against the true corner-to-corner distance)')
        print('    %-28s %9s %9s %8s %10s %9s %9s %8s' % ('leg', 'true in', 'ticks in', 'scale %', 'ticks/mm*', 'err x', 'err y', 'err h'))
        pods = {'x': [], 'y': []}
        for c in by['3']:
            lab = c.get('label', '')
            m = re.search(r'([ABCD])->([ABCD])', lab)
            if not m:
                continue
            axis = 'x' if '(X pod' in lab else 'y'
            corners = {k: (float(setup['corner_' + k].split(',')[0]), float(setup['corner_' + k].split(',')[1])) for k in 'ABCD' if ('corner_' + k) in setup}
            s, e = corners.get(m.group(1)), corners.get(m.group(2))
            if not s or not e:
                continue
            true_in = abs((e[0] - s[0]) if axis == 'x' else (e[1] - s[1]))
            ticks = abs(num(c, 'd_enc_' + axis))
            ticks_in = ticks / tpm / 25.4
            scale = 100.0 * (ticks_in - true_in) / true_in if true_in else float('nan')
            ideal = ticks / (true_in * 25.4) if true_in else float('nan')
            pods[axis].append(scale)
            print('    %-28s %9.2f %9.2f %8s %10.4f %9s %9s %8s' % (lab[:28], true_in, ticks_in, fmt(scale, '%+.3f'), ideal, fmt(num(c, 'err_x')), fmt(num(c, 'err_y')), fmt(num(c, 'err_h'))))
        for axis in ('x', 'y'):
            if pods[axis]:
                print('    %s pod: mean scale %s %% over %d legs (spread %.3f)' % (axis.upper(), fmt(statistics.mean(pods[axis]), '%+.3f'), len(pods[axis]),
                                                                              max(pods[axis]) - min(pods[axis])))
        print('    * ticks/mm that would make that leg exact; the squaring spread (segment 0) bounds how far to trust it')

    for sg, title in (('4', 'LAPS'), ('5', 'WALL BUMPS'), ('6', 'ZIGZAG'), ('7', 'LONG RUN (no check between laps)')):
        if sg not in by:
            continue
        print('\n  %s %s' % (sg, title))
        for c in by[sg]:
            print('    %-34s pos %5s in (x %s, y %s), heading %s deg | %5s in driven, %5s deg turned, power %s' % (
                c.get('label', '')[:34], fmt(math.hypot(num(c, 'err_x'), num(c, 'err_y')), '%.2f'), fmt(num(c, 'err_x')), fmt(num(c, 'err_y')), fmt(num(c, 'err_h')),
                c.get('path_in'), c.get('turned_deg'), c.get('power')))

    bad = [c for c in checks if c.get('status') not in ('READY', None)]
    if bad:
        print('\n  WARNING: %d checks with the Pinpoint not READY: %s' % (len(bad), ', '.join(c.get('n', '?') for c in bad)))
    if marks:
        print('\n  MARKS')
        for t, text in marks:
            print('    %s  %s' % (t, text))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for a in sys.argv[1:]:
        report(a)
