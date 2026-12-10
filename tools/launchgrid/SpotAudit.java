import org.firstinspires.ftc.teamcode.drive.LaunchGridData;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;

import java.util.Locale;

/**
 * The launch spot audit (2026-12-07, user: new launch map parameters and good launch locations for the autos): for each launch spot the autos use (blue frame), what the 2-D launch grid knows there.
 * Run from the repo root with spot-audit.cmd:
 *
 *   spot-audit.cmd                       every auto launch spot (the list below, from specs/auto-pieces.md section 1: 3 spots of the remaining autos, 4 of deleted programs kept as warnings)
 *   spot-audit.cmd spot CELL x y         one place, CELL = BLUE_REAR or BLUE_AUDIENCE
 *   spot-audit.cmd around CELL x y r     every table spot within r inches of a place, with its status
 *
 * Per spot it prints what LaunchGridMap.lookup gives (the zone, the flywheel speed, the aim residual) and the corners of the triangle the place lies in, each as MEASURED or SEEDED/ESTIMATED and GOOD or NO SHOT,
 * the distance to the nearest no-shot spot and to the nearest measured good spot. The verdict:
 *   MEASURED    all three corners are measured good spots: the speed and aim are interpolated between real shots
 *   MIRRORED    the audience cell since 2026-12-07 (the user: the cells are mirrors, no far-cell sweep): the corners are the rear cell's measured spots mirrored about X = 0; a spot measured on the audience side replaces the mirrored ones near it and reads MEASURED
 *   SEEDED      a corner is seeded from the old launch angle or estimated: the numbers are a guess until the spot is measured at the present angle (Launch Grid Tuner)
 *   NO SHOT     the place lies in a no-shot triangle
 *   OUTSIDE     the place lies outside every triangle: the grid holds its nearest edge (the preload's start pose is one)
 */
public class SpotAudit {
    static final class Prog {
        final String label;
        final HiveTarget cell;
        final double x, y;

        Prog(String label, HiveTarget cell, double x, double y) {
            this.label = label;
            this.cell = cell;
            this.x = x;
            this.y = y;
        }
    }

    // Blue frame; the numbers are the ones of specs/auto-pieces.md section 1 and specs/autos.md (sections 3 to 7). Red is the same turned 180 deg, with the cells swapped.
    // The first three are used by the autos that remain (Solo, Daryl, Blaser's Gambit, and from 2026-12-08 the Solo Hat Trick). The last four belong to programs deleted on 2026-12-07 (tag autos-before-delete-2026-12-07); they are kept as warnings:
    // no auto uses them now, and the audit still says what the grid knows there (the flower-line audience spot (50, 26.3) is NO SHOT on the table in the code on 2026-12-07, which holds the 2026-11-18 audience data: do not reuse it; with the mirrored table it reads MIRRORED).
    static final Prog[] PROGRAMS = {
            new Prog("Start pose at the rear wall: the preload (Solo, Solo Hat Trick)", HiveTarget.BLUE_REAR, -63.4, 16.0),
            new Prog("Audience launch spot (Solo's three salvos, Daryl, Blaser's Gambit)", HiveTarget.BLUE_AUDIENCE, 56.0, 36.0),
            new Prog("Rear launch spot (Daryl, Blaser's Gambit)", HiveTarget.BLUE_REAR, -55.6, 26.2),
            new Prog("Solo Hat Trick's rear spot (grid spot 19)", HiveTarget.BLUE_REAR, -48.0, 36.0),
            new Prog("Rear spot at the start wall (deleted Cybugs, Garden Side; kept as a warning)", HiveTarget.BLUE_REAR, -61.5, 15.25),
            new Prog("Audience spot at the wall (deleted Flower Side; kept as a warning)", HiveTarget.BLUE_AUDIENCE, 61.5, 7.5),
            new Prog("Audience launch spot on the flower line (deleted Cybugs, Primary; kept as a warning)", HiveTarget.BLUE_AUDIENCE, 50.0, 26.3),
            new Prog("Rear launch spot on the flower line (deleted Primary; kept as a warning)", HiveTarget.BLUE_REAR, -50.0, 26.3),
    };

    static double[][] table(HiveTarget c) {
        return c == HiveTarget.BLUE_REAR ? LaunchGridData.BLUE_REAR : LaunchGridData.BLUE_AUDIENCE;
    }

    static int[][] tris(HiveTarget c) {
        return c == HiveTarget.BLUE_REAR ? LaunchGridData.BLUE_REAR_TRI : LaunchGridData.BLUE_AUDIENCE_TRI;
    }

    static boolean inside(double px, double py, double[] a, double[] b, double[] c) {
        double d1 = (px - c[0]) * (a[1] - c[1]) - (a[0] - c[0]) * (py - c[1]);
        double d2 = (px - a[0]) * (b[1] - a[1]) - (b[0] - a[0]) * (py - a[1]);
        double d3 = (px - b[0]) * (c[1] - b[1]) - (c[0] - b[0]) * (py - b[1]);
        boolean neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9, pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
        return !(neg && pos);
    }

    /** True when the audience table is the mirror of the rear table (LaunchGridData.BLUE_AUDIENCE_SEEDED, make_table.py AUDIENCE_MIRROR since 2026-12-07): its unflagged spots are mirrored, not measured. */
    static boolean mirrored(HiveTarget c) {
        return c == HiveTarget.BLUE_AUDIENCE && LaunchGridData.BLUE_AUDIENCE_SEEDED;
    }

    /** This row of a mirrored audience table is a rear-cell spot mirrored (a BLUE_REAR row at (-x, y) with the same speed), not one measured on this side (2026-12-10: the table has 11 measured rows). */
    static boolean mirroredRow(HiveTarget c, double[] r) {
        if (!mirrored(c)) return false;
        for (double[] q : LaunchGridData.BLUE_REAR) {
            if (Math.abs(q[0] + r[0]) < 0.15 && Math.abs(q[1] - r[1]) < 0.15 && q[2] == r[2]) return true;
        }
        return false;
    }

    static String kind(HiveTarget c, double[] r) {
        return (r[4] == 1 ? "good" : "NO SHOT") + ", " + (r[5] == 1 ? "SEEDED/ESTIMATED" : mirroredRow(c, r) ? "mirrored from the rear cell" : "measured");
    }

    static void audit(String label, HiveTarget cell, double x, double y) {
        double[][] t = table(cell);
        LaunchGridMap.Result res = LaunchGridMap.lookup(cell, x, y);
        int[] tri = null;
        for (int[] q : tris(cell)) {
            if (inside(x, y, t[q[0]], t[q[1]], t[q[2]])) {
                tri = q;
                break;
            }
        }
        String verdict;
        if (tri == null) verdict = "OUTSIDE (the grid holds its nearest edge)";
        else {
            boolean anyNo = false, anySeed = false;
            int nMirrored = 0;
            for (int i : tri) {
                anyNo |= t[i][4] != 1;
                anySeed |= t[i][5] == 1;
                if (mirroredRow(cell, t[i])) nMirrored++;
            }
            verdict = anyNo ? "NO SHOT (a corner is a no-shot spot)" : (anySeed ? "SEEDED (a corner is seeded or estimated: a guess until measured)"
                    : nMirrored == 3 ? "MIRRORED (every corner is a rear-cell spot measured at the present angle, mirrored)"
                    : nMirrored > 0 ? "MEASURED/MIRRORED (" + (3 - nMirrored) + " corner(s) measured on this side, " + nMirrored + " mirrored from the rear cell)" : "MEASURED");
        }
        double nearestNo = 1e9, nearestMeasured = 1e9;
        for (double[] r : t) {
            double d = Math.hypot(r[0] - x, r[1] - y);
            if (r[4] != 1) nearestNo = Math.min(nearestNo, d);
            else if (r[5] != 1) nearestMeasured = Math.min(nearestMeasured, d);
        }
        System.out.println(String.format(Locale.US, "%s", label));
        System.out.println(String.format(Locale.US, "  (%.1f, %.1f) into %s: %s | speed %.0f ticks/s, aim residual %+.1f deg | zone %s", x, y, cell, verdict, res.speed, res.residualDeg, res.zone));
        if (tri != null) {
            for (int i : tri) {
                System.out.println(String.format(Locale.US, "    corner (%.1f, %.1f): %s, speed %.0f, residual %+.1f", t[i][0], t[i][1], kind(cell, t[i]), t[i][2], t[i][3]));
            }
        }
        System.out.println(String.format(Locale.US, "  nearest no-shot spot %.1f in, nearest measured good spot %s", nearestNo, nearestMeasured > 1e8 ? "none in this cell" : String.format(Locale.US, "%.1f in", nearestMeasured)));
    }

    static void around(HiveTarget cell, double x, double y, double radius) {
        double[][] t = table(cell);
        System.out.println(String.format(Locale.US, "Table spots of %s within %.0f in of (%.1f, %.1f):", cell, radius, x, y));
        for (int i = 0; i < t.length; i++) {
            double d = Math.hypot(t[i][0] - x, t[i][1] - y);
            if (d <= radius) {
                System.out.println(String.format(Locale.US, "  (%.1f, %.1f) %.1f in away: %s, speed %.0f, residual %+.1f", t[i][0], t[i][1], d, kind(cell, t[i]), t[i][2], t[i][3]));
            }
        }
    }

    public static void main(String[] a) {
        if (a.length == 0) {
            for (Prog p : PROGRAMS) {
                audit(p.label, p.cell, p.x, p.y);
                System.out.println();
            }
            int[] measured = new int[2], seeded = new int[2], no = new int[2];
            HiveTarget[] cells = {HiveTarget.BLUE_REAR, HiveTarget.BLUE_AUDIENCE};
            for (int k = 0; k < 2; k++) {
                for (double[] r : table(cells[k])) {
                    if (r[4] != 1) no[k]++;
                    else if (r[5] == 1) seeded[k]++;
                    else measured[k]++;
                }
                System.out.println(String.format(Locale.US, "%s: %d %s good, %d seeded or estimated good, %d no shot", cells[k], measured[k], mirrored(cells[k]) ? "measured or mirrored" : "measured", seeded[k], no[k]));
            }
        } else if (a[0].equals("spot") && a.length == 4) {
            audit("one place", HiveTarget.valueOf(a[1]), Double.parseDouble(a[2]), Double.parseDouble(a[3]));
        } else if (a[0].equals("around") && a.length == 5) {
            around(HiveTarget.valueOf(a[1]), Double.parseDouble(a[2]), Double.parseDouble(a[3]), Double.parseDouble(a[4]));
        } else {
            System.out.println("usage: spot-audit.cmd | spot-audit.cmd spot CELL x y | spot-audit.cmd around CELL x y radius");
        }
    }
}
