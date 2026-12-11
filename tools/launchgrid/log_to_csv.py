"""Turns the GRID POINT lines of a Launch Grid Tuner run (a bringup log) into the CSV make_table.py reads.

    python tools/launchgrid/log_to_csv.py robot-logs/2026-11-14/101500_bringup.log tools/launchgrid/data/2026-11-14_BLUE_REAR_retest_101500.csv

Since 2026-12-10 the last column, law, is the flywheel law the run ran (its "FLYWHEEL control law" line; BANG_BANG when the log has none): make_table.py converts bang-bang rows to true speeds
when any row was tuned under SEEDED_V2 (LaunchLaw).
Since 2026-12-04 a GRID POINT line may carry a "| NECTAR speed ..." segment (the Launch Grid Tuner's nectar pass); its speed, delta and salvos go in the last three columns (blank when not tested).
One row per GRID POINT line: the spot NUMBER in the full grid (a retest keeps its numbers; extra spots are 101, 102, ...; a spot marked by hand in the tuner, 201 and up in its run, is numbered from its position, see spot_number), the spot, the status, the speed and the aim the operator
left it with, the salvos fired and the pose reached. make_table.py reads every tools/launchgrid/data/*_BLUE_REAR_*.csv in name order and a later file REPLACES an earlier one's row
for the same spot number (so a retest corrects the first run); extra spots (101 and up) are added to the table as spots of their own.
"""
import csv
import math
import re
import sys

PATTERN = re.compile(
    r"GRID POINT (\d+) of \d+: spot \(([-\d.]+), ([-\d.]+)\)( slid)?, ([\d.]+) in, "
    r"(GOOD: speed (\d+) ticks/s \(map (\d+) ([+-]\d+) trim\), aim heading ([-\d.]+) deg \(geometric ([-\d.]+) ([+-][\d.]+) trim\)|NO SHOT possible), "
    r"(\d+) salvo\(s\) fired.*pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)")
LAW = re.compile(r"FLYWHEEL control law: (\S+)")   # 2026-12-10: the law the run's flywheel ran (Mechanisms logs it once); absent = the bang-bang (every tuner run before the line existed)
OFFSET = re.compile(r"speed offset ([+-]?\d+)")   # 2026-12-10 late: LaunchLaw.SPEED_OFFSET, added to every map speed when the run read the table; taken back out here so the CSV holds table values
NECTAR = re.compile(r"[|] NECTAR speed (\d+) ticks/s \(pollen (\d+) ([+-]\d+) delta\), (\d+) nectar salvo")
HEADER = ["spot", "spot_x", "spot_y", "distance_in", "status", "speed_ticks_s", "map_speed", "speed_trim", "aim_heading_deg", "geometric_heading_deg", "angle_trim_deg",
          "salvos_fired", "pose_x", "pose_y", "pose_heading_deg", "off_spot_in", "nectar_speed_ticks_s", "nectar_delta", "nectar_salvos", "law"]


def spot_number(num, x, y):
    """The spot number for the CSV. A spot MARKED by hand in the Launch Grid Tuner (2026-12-07) is numbered 201, 202, ... in its run, so two runs would give the same numbers to different places and
    make_table.py would let one replace the other: it is numbered from its position instead (100000 + (x + 100 rounded) * 1000 + (y + 100 rounded)), so the same place measured again replaces itself only."""
    n = int(num)
    if n > 200:
        return 100000 + (int(round(x)) + 100) * 1000 + (int(round(y)) + 100)
    return n


def nectar_cells(line):
    """The nectar pass of a GRID POINT line (the Launch Grid Tuner since 2026-12-04): speed, delta, salvos; blank when it was not tested."""
    n = NECTAR.search(line)
    return [n.group(1), n.group(3), n.group(4)] if n else ["", "", ""]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, dst = sys.argv[1], sys.argv[2]
    n = 0
    law = "BANG_BANG"
    offset = 0
    with open(dst, "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(HEADER)
        for line in open(src, encoding="utf-8", errors="replace"):
            lm = LAW.search(line)
            if lm:
                law = lm.group(1)
                om = OFFSET.search(line)
                offset = int(om.group(1)) if om else 0
            m = PATTERN.search(line)
            if not m:
                continue
            good = m.group(6).startswith("GOOD")
            x, y = float(m.group(2)), float(m.group(3))
            px, py, ph = float(m.group(14)), float(m.group(15)), float(m.group(16))
            nec = nectar_cells(line)
            if offset and nec[0]:
                nec[0] = str(int(nec[0]) - offset)
            w.writerow([spot_number(m.group(1), x, y), x, y, m.group(5), "GOOD" if good else "NO_SHOT"]
                       + ([str(int(m.group(7)) - offset), str(int(m.group(8)) - offset), m.group(9), m.group(10), m.group(11), m.group(12)] if good else [""] * 6)
                       + [m.group(13), px, py, ph, round(math.hypot(px - x, py - y), 1)] + nec + [law])
            n += 1
    print("wrote %d spots to %s" % (n, dst))


if __name__ == "__main__":
    main()
