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
 * MORE POINTS (2026-12-08 late, user: "those spots we added should map onto our angle table and speed table as just another point"; built, NOT run): a point taken in the tuner's free mode (left bumper held + A,
 * the trims, A) is one more entry of each map, not a local correction: its aim residual goes into the ANGLE table at its map angle, turned into the table's 38 in value by the same 1/distance rule the table
 * is read with (asin(sin(r) * d / 38)), and its pollen speed is one more point of the SPEED fit. The tuner's MAP POINT line gives both. First three, from the free-mode run of 2026-12-08 02:41
 * (robot-logs/2026-12-08/024121_bringup.log, rear cell near the garden): 128.8 deg 57.1 in (+7.03 deg = +10.60 at 38 in, 1504 ticks/s), 139.4 deg 52.0 in (+3.93 = +5.38, 1451) and 140.5 deg 54.4 in (+4.50 = +6.45,
 * 1466). The user left out the run's last two points (-8.5 and -10.5 deg more, taken later in the run: drift suspected). Why: the TeleOp of 2026-12-08 02:27 launched seven times from 50 to 60 in at 127 to 136
 * deg with +6.8 to +7.7 deg from the geometric aim, which the user saw land too far LEFT.
 */
public final class LaunchMaps1D {
    private LaunchMaps1D() {
    }

    // ---- the speed map ----
    public static final double SPEED_FLAT = 1375.0;
    public static final double SPEED_KNEE_IN = 38.0;
    /** Refitted 2026-12-08 late with the three free-mode points added (4.55 and 0.0603 before): 2 to 3 ticks/s more from 44 to 62 in, 8 ticks/s rms over the nine points from 38 in out. */
    public static final double SPEED_SLOPE = 4.950;
    public static final double SPEED_CURVE = 0.04867;
    public static final double MAX_DISTANCE_IN = 80.0;

    // ---- the aim map ----
    public static final double ARC_RADIUS_IN = 38.0;
    /** The angle around the cell, degrees, in the frame of a cell at x &lt; 0 (180 = straight out from the cell toward the rear wall; -120 = toward the south-west). In increasing order. */
    public static final double[] ARC_THETA_DEG = {-165, -150, -135, -120, -105, 105, 120, 128.8, 135, 139.4, 140.5, 150, 165, 180};
    /** The aim residual at the arc radius, degrees from the geometric aim (rear arc of 2026-12-08 00:30; -120 also has the audience 60 deg point of 01:11, turned; 128.8, 139.4 and 140.5 from the free-mode points of 02:41, measured at 57.1, 52.0 and 54.4 in and turned into their 38 in values). */
    public static final double[] ARC_RESIDUAL_DEG = {-6.86, -9.22, -10.68, -9.46, -8.16, 10.65, 11.10, 10.60, 10.24, 5.38, 6.45, 7.77, 3.03, -4.95};
    public static final double MAX_RESIDUAL_DEG = 25.0;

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

    /** The table's 38 in value of a residual measured at distIn (degrees): the inverse of the 1/distance rule, so a point taken anywhere goes into the angle table. */
    public static double residualAtArcRadiusDeg(double residualDeg, double distIn) {
        double s = Math.max(-1.0, Math.min(1.0, Math.sin(Math.toRadians(residualDeg)) * Math.max(1.0, distIn) / ARC_RADIUS_IN));
        return Math.toDegrees(Math.asin(s));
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

    /** The aim residual, degrees from the geometric aim, at (x, y) for the cell. */
    public static double residualFromGeometricDeg(HiveTarget cell, double x, double y) {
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
        double residual = wrapDeg(Math.toDegrees(geo - bearing) + fromGeo);
        String note = String.format(Locale.US, "1-D maps: %.1f in, angle %.0f deg (map %.0f), %+.1f deg from the geometric aim", d, wrapDeg(Math.toDegrees(Math.atan2(y - cell.y, x - cell.x))), mapAngleDeg(cell, x, y), fromGeo);
        return new LaunchGridMap.Result(LaunchGridMap.Zone.INTERPOLATED, speedFor(d), residual, false, false, false, note);
    }
}
