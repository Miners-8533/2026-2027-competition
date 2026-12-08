package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;

import java.util.Locale;

/**
 * THE TWO 1-D LAUNCH MAPS (2026-12-08, user; fitted from the Launch 1D Map Tuner's two runs of 2026-12-08, robot-logs/2026-12-08/003056_bringup.log points 1 to 16 and 011150_bringup.log points 17 to 29; built, NOT run in the
 * TeleOp): the flywheel speed from the DISTANCE to the cell alone, and the aim from the ANGLE AROUND THE CELL (with a distance scaling), the same for every cell. They replace the 2-D launch grid
 * ({@link LaunchGridMap}) in the competition TeleOp while TeleOpCompetition.LAUNCH_MAPS_1D is true; the autos keep the grid. Pure Java: it compiles on a PC.
 *
 * SPEED (pollen, ticks/s; a nectar load adds Mechanisms.NECTAR_SPEED_DELTA, +100, which scored at 5 of 6 tested points): flat {@link #SPEED_FLAT} out to {@link #SPEED_KNEE_IN}, then
 * SPEED_FLAT + SPEED_SLOPE t + SPEED_CURVE t^2 with t = distance - knee (a least-squares fit, 6 ticks/s rms). The points it was fitted to (both cells; the 38 in value is the mean of the four 38 in results):
 * 20 in 1385, 26 in 1365, 32 in 1376, 38 in 1375, 44 in 1403, 50 in 1437, 56 in 1470, 62 in 1532 (rear 1542, audience 1522), 68 in 1560. Under 38 in the results scatter 1365 to 1409 around the flat value; the values
 * from 50 in out are the start values the operator accepted without a trim (the scoring window is about +-25 ticks/s, so they score but are not pinned down). Held beyond {@link #MAX_DISTANCE_IN}.
 *
 * AIM: the residual is degrees from the GEOMETRIC aim ({@link TargetLock#aimHeadingRad}: the launcher's offset plus the cell's far-cell extra, as the tuner measured it), positive = counterclockwise. At the arc radius
 * {@link #ARC_RADIUS_IN} it is {@link #ARC_RESIDUAL_DEG} by the angle around the cell (the rear arc, every 15 deg of the open side; linear between them, the end value held beyond them). The angle is measured in the
 * frame of a cell at x &lt; 0 (the blue rear and the red rear cell); for a cell at x &gt; 0 (the audience cells) the angle is turned 180 deg first. That is what the audience arc said: its one trimmed point (60 deg: -8.1)
 * sits 2.7 deg from the rear arc at -120 deg (-10.8), while a mirror (180 - angle) would have put it at +11; the three audience points that scored on the first salvo are within 6 deg of the turned rear arc too, inside the
 * scoring window. The red cells follow from the 180 deg symmetry of the field with the same rule. -120 deg holds the mean of the two measurements there (-10.8 rear, -8.1 audience turned).
 * AWAY from the radius the residual scales as 1/distance (asin(sin(r) * R / d)): a sideways miss that stays the same in inches, which is what the "one effective aim point deeper in the cell" fit of the arc gives;
 * the -120 deg line from 38 to 68 in agrees (residual x distance = -411 +-12), and the axis from 20 to 38 in scored with it within the window. Capped at +-{@link #MAX_RESIDUAL_DEG}.
 *
 * No NO-SHOT zones (the user, 2026-12-08: the drive team decides where to launch from).
 *
 * SPOTS (2026-12-08 late, user: "drive to an arbitrary location in our 1d tuner and add it to our maps with a special button"; built, NOT run): {@link #SPOTS} holds corrections measured at single places with the
 * tuner's MARK (left bumper held + A, the trims, A): at each spot the aim residual and the speed found there, as a difference from the two maps above, in the maps' frame (the map angle, so all four cells share
 * them by the same symmetry). A spot corrects fully at its place and less with the distance from it, to nothing at {@link #SPOT_RADIUS_IN}; where spots overlap their corrections are averaged by weight.
 * The tuner logs a MAP SPOT line for every marked point that is taken, ready to paste into SPOTS. Why: the open side's arc from 105 to 165 deg was only measured at 38 in, and from about 50 to 60 in at
 * 127 to 136 deg (near the garden) the TeleOp of 2026-12-08 02:27 launched seven times with the maps' +6.8 to +7.7 deg from the geometric aim, which the user saw land too far LEFT.
 */
public final class LaunchMaps1D {
    private LaunchMaps1D() {
    }

    // ---- the speed map ----
    public static final double SPEED_FLAT = 1375.0;
    public static final double SPEED_KNEE_IN = 38.0;
    public static final double SPEED_SLOPE = 4.55;
    public static final double SPEED_CURVE = 0.0603;
    public static final double MAX_DISTANCE_IN = 80.0;

    // ---- the aim map ----
    public static final double ARC_RADIUS_IN = 38.0;
    /** The angle around the cell, degrees, in the frame of a cell at x &lt; 0 (180 = straight out from the cell toward the rear wall; -120 = toward the south-west). In increasing order. */
    public static final double[] ARC_THETA_DEG = {-165, -150, -135, -120, -105, 105, 120, 135, 150, 165, 180};
    /** The aim residual at the arc radius, degrees from the geometric aim (rear arc of 2026-12-08 00:30; -120 also has the audience 60 deg point of 01:11, turned). */
    public static final double[] ARC_RESIDUAL_DEG = {-6.86, -9.22, -10.68, -9.46, -8.16, 10.65, 11.10, 10.24, 7.77, 3.03, -4.95};
    public static final double MAX_RESIDUAL_DEG = 25.0;

    // ---- the spots ----
    /** {map angle deg, distance in, aim delta deg (+ = more to the left, added to the residual from the geometric aim), pollen speed delta ticks/s}: from the tuner's MAP SPOT lines. Empty = the two maps alone. */
    public static final double[][] SPOTS = {
            // Launch 1D Map Tuner free mode, 2026-12-08 02:41 (robot-logs/2026-12-08/024121_bringup.log), rear cell near the garden, pollen. Only the FIRST THREE of the five points are kept (the user suspects
            // drift in the last two: in marking order the points needed 0, -3, -2, then -8.5 and -10.5 deg, a jump of 6 deg between points 2.6 to 9 in apart):
            {128.8, 57.1, +0.00, +20},   // point 201, 2 salvos (speed +20 after the first)
            {139.4, 52.0, -3.00, +0},    // point 202, 1 salvo at the start aim, then trimmed 3 deg right and taken without another salvo
            {140.5, 54.4, -2.00, +0},    // point 203, 2.6 in from 202: trimmed 2 deg right first, then 1 salvo there (it confirms 202)
    };
    /** A spot's correction falls off linearly from full at the spot to nothing at this distance, inches. */
    public static final double SPOT_RADIUS_IN = 12.0;

    /** The pollen speed, ticks/s, for a launch from this distance to the cell (inches). */
    public static double speedFor(double distIn) {
        double t = Math.max(0.0, Math.min(MAX_DISTANCE_IN, distIn) - SPEED_KNEE_IN);
        return SPEED_FLAT + SPEED_SLOPE * t + SPEED_CURVE * t * t;
    }

    private static double wrapDeg(double d) {
        while (d > 180.0) d -= 360.0;
        while (d <= -180.0) d += 360.0;
        return d;
    }

    /** The angle around the cell, degrees, in the map's frame (a cell at x &gt; 0 turned 180 deg). */
    public static double mapAngleDeg(HiveTarget cell, double x, double y) {
        double th = Math.toDegrees(Math.atan2(y - cell.y, x - cell.x));
        return wrapDeg(cell.x > 0 ? th + 180.0 : th);
    }

    /** The residual at the arc radius for a map angle (degrees): linear between the arc points, across 180/-180 too; the nearer end held on the closed side (between -105 and 105 through 0). */
    public static double arcResidualDeg(double thetaDeg) {
        double th = wrapDeg(thetaDeg);
        double[] t = ARC_THETA_DEG, r = ARC_RESIDUAL_DEG;
        int n = t.length;
        // the wrap: from 180 (the last) to -165 (the first)
        if (th < t[0]) {
            double span = t[0] + 360.0 - t[n - 1];
            return r[n - 1] + (r[0] - r[n - 1]) * (th + 360.0 - t[n - 1]) / span;
        }
        for (int i = 0; i + 1 < n; i++) {
            if (th >= t[i] && th <= t[i + 1]) {
                if (t[i] == -105.0 && t[i + 1] == 105.0) return th < 0.0 ? r[i] : r[i + 1];   // the closed side (through the hive): hold the nearer end
                return r[i] + (r[i + 1] - r[i]) * (th - t[i]) / (t[i + 1] - t[i]);
            }
        }
        return r[n - 1];
    }

    /** The spots' correction at (x, y) for the cell: {aim delta deg, speed delta ticks/s}; {0, 0} away from every spot. */
    public static double[] spotDelta(HiveTarget cell, double x, double y) {
        if (SPOTS.length == 0) return new double[]{0.0, 0.0};
        double th = Math.toRadians(mapAngleDeg(cell, x, y));
        double d = Math.hypot(x - cell.x, y - cell.y);
        double px = d * Math.cos(th), py = d * Math.sin(th);
        double wSum = 0.0, aim = 0.0, speed = 0.0;
        for (double[] sp : SPOTS) {
            double st = Math.toRadians(sp[0]);
            double w = 1.0 - Math.hypot(px - sp[1] * Math.cos(st), py - sp[1] * Math.sin(st)) / SPOT_RADIUS_IN;
            if (w <= 0.0) continue;
            wSum += w;
            aim += w * sp[2];
            speed += w * sp[3];
        }
        if (wSum <= 0.0) return new double[]{0.0, 0.0};
        double norm = Math.max(1.0, wSum);
        return new double[]{aim / norm, speed / norm};
    }

    /** The pollen speed at (x, y) for the cell: the speed map by the distance, plus the spots' correction. */
    public static double speedAt(HiveTarget cell, double x, double y) {
        return speedFor(Math.hypot(x - cell.x, y - cell.y)) + spotDelta(cell, x, y)[1];
    }

    /** The aim residual, degrees from the geometric aim, at (x, y) for the cell: the angle map plus the spots' correction. */
    public static double residualFromGeometricDeg(HiveTarget cell, double x, double y) {
        double r = baseResidualFromGeometricDeg(cell, x, y) + spotDelta(cell, x, y)[0];
        return Math.max(-MAX_RESIDUAL_DEG, Math.min(MAX_RESIDUAL_DEG, r));
    }

    /** The aim residual, degrees from the geometric aim, at (x, y) for the cell, from the angle map alone (no spots). */
    public static double baseResidualFromGeometricDeg(HiveTarget cell, double x, double y) {
        double d = Math.max(1.0, Math.hypot(x - cell.x, y - cell.y));
        double r38 = Math.toRadians(arcResidualDeg(mapAngleDeg(cell, x, y)));
        double s = Math.max(-1.0, Math.min(1.0, Math.sin(r38) * ARC_RADIUS_IN / d));
        double deg = Math.toDegrees(Math.asin(s));
        return Math.max(-MAX_RESIDUAL_DEG, Math.min(MAX_RESIDUAL_DEG, deg));
    }

    /**
     * The answer in the 2-D grid's form, so every user of the grid takes it unchanged: the speed, and the residual as the heading minus the BEARING to the cell (the geometric aim's offset and the far-cell
     * extra for this alliance are folded in). The zone is always INTERPOLATED (no no-shot zones).
     */
    public static LaunchGridMap.Result lookup(HiveTarget cell, double x, double y, boolean blue) {
        double d = Math.hypot(x - cell.x, y - cell.y);
        double bearing = Math.atan2(cell.y - y, cell.x - x);
        double geo = TargetLock.aimHeadingRad(x, y, cell, TargetLock.farCellExtraLeftIn(cell, blue));
        double fromGeo = residualFromGeometricDeg(cell, x, y);
        double[] spot = spotDelta(cell, x, y);
        double residual = wrapDeg(Math.toDegrees(geo - bearing) + fromGeo);
        String note = String.format(Locale.US, "1-D maps: %.1f in, angle %.0f deg (map %.0f), %+.1f deg from the geometric aim%s", d, wrapDeg(Math.toDegrees(Math.atan2(y - cell.y, x - cell.x))), mapAngleDeg(cell, x, y), fromGeo,
                spot[0] != 0.0 || spot[1] != 0.0 ? String.format(Locale.US, " (spots %+.1f deg, %+.0f ticks/s)", spot[0], spot[1]) : "");
        return new LaunchGridMap.Result(LaunchGridMap.Zone.INTERPOLATED, speedFor(d) + spot[1], residual, false, false, false, note);
    }
}
