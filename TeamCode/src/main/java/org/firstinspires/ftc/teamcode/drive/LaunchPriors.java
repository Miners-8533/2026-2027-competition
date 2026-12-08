package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;

/**
 * START VALUES for the Launch 1D Map Tuner from the results of its first run (2026-12-08 00:30 hub clock, robot-logs/2026-12-08/003056_bringup.log; built 2026-12-08, not run): the rear arc (11 points, radius 38 in), the speed
 * axis (38, 32, 26, 20 in) and the first point of the -120 deg line (38 in), with the pollen and nectar results. The run was stopped at point 17 (battery voltage), and the points that were done must not be repeated, so the
 * remaining points start from what those results say. These are START values only: the operator's trim is the result.
 *
 * What the 16 points say (see specs/support-opmodes.md section 2.2a):
 *  - SPEED: flat at 1365 to 1385 ticks/s from 20 to 38 in (the three 38 in readings were 1409, 1369 and 1352: the scatter of what scores is about +-25 ticks/s). Beyond 38 in nothing is measured yet: the start is the measured
 *    38 in value plus the difference of the existing grid table between that distance and 38 in along the same direction.
 *  - NECTAR: the delta that scored was +100 at four of five points and +80 at the fifth: the assumed +100 holds (Mechanisms.NECTAR_SPEED_DELTA).
 *  - AIM: the residual is an ODD function of the angle around the target (north side +3 to +11, south side -7 to -11 deg), and every shot line (launcher origin and flown heading) of the arc passes near ONE point, 8.8 in
 *    deeper into the cell than its opening face center: (-12.7, 12.0) (miss 1.95 in rms; the 20 measured spots of 2026-12-05 give (-16.8, 15.5), miss 1.2 in rms). So the residual at any place follows from aiming at that point instead
 *    of the face center (the launcher's sideways offset is kept), which also gives its change with the distance (about 1/d). The two sessions disagree by about 5 to 9 deg in the south and at the rear wall: the pose of one of them
 *    was off (a fit of that offset says (-3.9, +9.0 in, -5.9 deg) for the 2026-12-08 run), so the numbers are a session's and the operator's trim is what counts.
 *  - For the audience cell the same point is mirrored (x to -x): a prediction to be tested, with the cell's own far-cell extra in the geometric aim it is measured against.
 */
public final class LaunchPriors {
    private LaunchPriors() {
    }

    /** The rear arc's results: the angle around the target (deg) and the aim residual (deg from the geometric aim, positive = counterclockwise). Radius 38 in. */
    public static final double[] ARC_THETA_DEG = {180, 165, 150, 135, 120, 105, -105, -120, -135, -150, -165};
    public static final double[] ARC_RESIDUAL_DEG = {-4.95, 3.03, 7.77, 10.24, 11.10, 10.65, -8.16, -10.82, -10.68, -9.22, -6.86};
    public static final double ARC_RADIUS_IN = 38.0;
    /** The one speed trim of the arc scored at this pollen speed (ticks/s) at 38 in. */
    public static final double ARC_SPEED = 1369.0;
    /** The effective aim point of the rear cell fitted from the arc, in the field frame (the cell's face center is (-21.5, 12.75)). */
    public static final double AIM_POINT_X = -12.7, AIM_POINT_Y = 12.0;
    /** The measured pollen speeds, {distance in, ticks/s}: the axis at 20, 26, 32 and 38 in (38 is the mean of the three readings there). */
    public static final double[][] SPEED_MEASURED = {{20, 1385}, {26, 1365}, {32, 1376}, {38, 1370}};
    public static final double LAST_MEASURED_IN = 38.0;

    /** The heading, radians, that points a launcher line sitting leftIn to the left of the pose point at (tx, ty) from (x, y) (TargetLock.aimHeadingRad's rule). */
    static double aimAt(double x, double y, double tx, double ty, double leftIn) {
        double dx = tx - x, dy = ty - y;
        double s = leftIn / Math.hypot(dx, dy);
        double parallax = Math.asin(Math.max(-0.9, Math.min(0.9, s)));
        return Math.atan2(dy, dx) - parallax;
    }

    private static double wrapDeg(double d) {
        while (d > 180.0) d -= 360.0;
        while (d <= -180.0) d += 360.0;
        return d;
    }

    /** The model's residual (degrees): the heading that points the real launcher line (offset launcherLeftIn) at the cell's effective aim point, minus the geometric aim the robot uses (offset launcherLeftIn + extraLeftIn at the face center). */
    static double modelResidualDeg(HiveTarget cell, double x, double y, double launcherLeftIn, double extraLeftIn) {
        double tx = cell.x > 0 ? -AIM_POINT_X : AIM_POINT_X;
        double trueH = aimAt(x, y, tx, AIM_POINT_Y, launcherLeftIn);
        double geoH = aimAt(x, y, cell.x, cell.y, launcherLeftIn + extraLeftIn);
        return wrapDeg(Math.toDegrees(trueH - geoH));
    }

    /**
     * The start value of the aim residual (degrees) at a place for a cell. The rear cell: the model, moved by the difference between the measured arc point nearest in angle and the model there (so at an arc point it is the measured value). The
     * audience cell: the model with the mirrored aim point, as it is.
     */
    public static double startResidualDeg(HiveTarget cell, double x, double y, double launcherLeftIn, double extraLeftIn) {
        double model = modelResidualDeg(cell, x, y, launcherLeftIn, extraLeftIn);
        if (cell.x > 0) return model;
        double th = Math.toDegrees(Math.atan2(y - cell.y, x - cell.x));
        int best = 0;
        double bestDist = 1e9;
        for (int i = 0; i < ARC_THETA_DEG.length; i++) {
            double dd = Math.abs(wrapDeg(th - ARC_THETA_DEG[i]));
            if (dd < bestDist) {
                bestDist = dd;
                best = i;
            }
        }
        double ax = cell.x + ARC_RADIUS_IN * Math.cos(Math.toRadians(ARC_THETA_DEG[best])), ay = cell.y + ARC_RADIUS_IN * Math.sin(Math.toRadians(ARC_THETA_DEG[best]));
        double corr = ARC_RESIDUAL_DEG[best] - modelResidualDeg(cell, ax, ay, launcherLeftIn, 0.0);
        return model + corr;
    }

    /** The start pollen speed (ticks/s) at a distance along an angle around the target: measured up to 38 in, then 38 in's value plus the existing table's rise along the same direction. */
    public static double startSpeed(HiveTarget cell, double thetaDeg, double distIn) {
        double[][] m = SPEED_MEASURED;
        if (distIn <= m[0][0]) return m[0][1];
        if (distIn <= LAST_MEASURED_IN) {
            for (int i = 1; i < m.length; i++) {
                if (distIn <= m[i][0]) return m[i - 1][1] + (m[i][1] - m[i - 1][1]) * (distIn - m[i - 1][0]) / (m[i][0] - m[i - 1][0]);
            }
        }
        double c = Math.cos(Math.toRadians(thetaDeg)), s = Math.sin(Math.toRadians(thetaDeg));
        LaunchGridMap.Result far = LaunchGridMap.lookup(cell, cell.x + distIn * c, cell.y + distIn * s);
        LaunchGridMap.Result ref = LaunchGridMap.lookup(cell, cell.x + LAST_MEASURED_IN * c, cell.y + LAST_MEASURED_IN * s);
        double rise = far.speed - ref.speed;
        if (Double.isNaN(rise)) rise = 0.0;
        return m[m.length - 1][1] + Math.max(0.0, rise);
    }
}
