package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.math.Pose2d;

import java.util.Locale;

/**
 * WALL SNAP (2026-12-10 late, user: "square the bot on the wall in any orientation and after the drivers command a button it will snap to the nearest 90 and know the x or y depending on the wall
 * touched", any side; built, NOT run). The driver squares ANY face of the robot (front, back, left or right) flat on a perimeter wall, or two faces into a corner, and holds the button: the heading
 * snaps to the nearest multiple of 90 deg, and the coordinate ACROSS each touched wall is set from the wall (FieldGeometry.HALF_IN) less the origin's distance to that face (ChassisProfile:
 * back 7.598, front 9.88, sides 6.85 in on ROBOT_1). The coordinate ALONG the wall is kept. Which face touches which wall follows from the snapped heading; a wall counts as touched when the pose
 * puts that face within MAX_GAP_IN of it (the pose may have drifted). No wall that close: REFUSED, nothing changes (a press beside a hive support or a flower stand does not snap to a far wall).
 * A heading more than MAX_HEADING_ERR_DEG from a multiple of 90 is refused too (the snap would pick the wrong side). Only perimeter walls: the hive and the flower stands are not used.
 */
@Config
public final class WallSnap {

    private WallSnap() {}

    /** The pose must put a face within this many inches of a wall (either way) for that wall to count as touched. The worst reseed errors seen were 8 to 19 in (2026-12-08, Pinpoint faults). */
    public static double MAX_GAP_IN = 10.0;
    /** The heading must be within this of a multiple of 90 deg (beyond 45 the nearest 90 is the wrong one; the worst drift seen was about 20 deg). */
    public static double MAX_HEADING_ERR_DEG = 35.0;

    /** The answer: the new pose, or null with the reason; text says what was done. */
    public static final class Result {
        public final Pose2d pose;
        public final String text;

        Result(Pose2d pose, String text) {
            this.pose = pose;
            this.text = text;
        }

        public boolean ok() {
            return pose != null;
        }
    }

    private static final String[] FACES = {"FRONT", "LEFT", "BACK", "RIGHT"};   // the face pointing at robot heading + 0, 90, 180, 270 deg

    /** Distance from the origin to the face pointing at heading + k * 90 deg. */
    private static double faceDist(ChassisProfile p, int k) {
        switch (((k % 4) + 4) % 4) {
            case 0: return p.originFromFrontIn();
            case 2: return p.originFromBackIn;
            default: return p.originFromSideIn();
        }
    }

    public static Result compute(Pose2d pose, ChassisProfile profile) {
        double h = pose.heading.toDegrees();
        int q = (int) Math.round(h / 90.0);                 // the snapped heading is q * 90
        double err = h - q * 90.0;
        if (Math.abs(err) > MAX_HEADING_ERR_DEG) {
            return new Result(null, String.format(Locale.US, "REFUSED: heading %.1f deg is %.1f deg from the nearest 90 (more than %.0f)", h, Math.abs(err), MAX_HEADING_ERR_DEG));
        }
        double half = FieldGeometry.HALF_IN;
        double x = pose.position.x, y = pose.position.y;
        // the four walls by the field direction they lie in: 0 = +x, 1 = +y, 2 = -x, 3 = -y (in units of 90 deg)
        String[] wallName = {"+x wall", "+y wall", "-x wall", "-y wall"};
        double bestX = Double.NaN, bestXGap = Double.MAX_VALUE, bestY = Double.NaN, bestYGap = Double.MAX_VALUE;
        String xText = "", yText = "";
        double nearestGap = Double.MAX_VALUE;
        String nearest = "";
        for (int w = 0; w < 4; w++) {
            int k = w - q;                                  // the face that points at wall w, in quarter turns from the front
            double d = faceDist(profile, k);
            String face = FACES[((k % 4) + 4) % 4];
            boolean xWall = w % 2 == 0;
            double want = (w < 2 ? half - d : -half + d);   // the origin's coordinate with that face flat on the wall
            double now = xWall ? x : y;
            double gap = Math.abs(now - want);
            if (gap < nearestGap) {
                nearestGap = gap;
                nearest = String.format(Locale.US, "%s on the %s is %.1f in away", face, wallName[w], gap);
            }
            if (gap > MAX_GAP_IN) continue;
            String t = String.format(Locale.US, "%s %s on the %s: %.2f (was %.2f, %+.2f)", xWall ? "x" : "y", face, wallName[w], want, now, want - now);
            if (xWall && gap < bestXGap) {
                bestXGap = gap;
                bestX = want;
                xText = t;
            } else if (!xWall && gap < bestYGap) {
                bestYGap = gap;
                bestY = want;
                yText = t;
            }
        }
        if (Double.isNaN(bestX) && Double.isNaN(bestY)) {
            return new Result(null, String.format(Locale.US, "REFUSED: no wall within %.0f in of a face (nearest: %s)", MAX_GAP_IN, nearest));
        }
        double nx = Double.isNaN(bestX) ? x : bestX, ny = Double.isNaN(bestY) ? y : bestY;
        double nh = Math.toRadians(q * 90.0);
        String text = String.format(Locale.US, "heading %.0f (was %.1f, %+.1f)%s%s", q * 90.0, h, q * 90.0 - h,
                xText.isEmpty() ? "" : "; " + xText, yText.isEmpty() ? "" : "; " + yText);
        return new Result(new Pose2d(nx, ny, nh), text);
    }

    /** CORNER SQUARE: the pose must be at least this far from both centre lines, so the corner it is nearest is the corner the robot is in (pose errors up to about this size are safe). */
    public static double CORNER_MIN_OFF_CENTRE_IN = 20.0;
    /** CORNER SQUARE: the heading must be within this of a multiple of 90 deg (beyond 45 the nearest 90 is the wrong one). Looser than the wall snap: the corner square is for a lost pose. */
    public static double CORNER_MAX_HEADING_ERR_DEG = 40.0;

    /**
     * CORNER SQUARE (2026-12-11, user: "the robot is driven into any corner in any orientation then a special button to square to a corner for a full x, y, heading"; built, NOT run). Two faces
     * of the robot sit flat on the two walls of a corner. The corner is the one in the pose's quadrant (the signs of x and y), the heading snaps to the nearest 90, and both x and y are set from
     * the walls less the origin's distance to the face on each wall. No gap limit: it is meant for a pose that is far off (17:49 run, 2026-12-11: 15 in past a wall and 30 deg off). Refused
     * only when the pose is too close to a centre line to know the corner, or the heading is too far from a 90 to know which faces touch.
     */
    public static Result computeCorner(Pose2d pose, ChassisProfile profile) {
        double h = pose.heading.toDegrees();
        int q = (int) Math.round(h / 90.0);
        double err = h - q * 90.0;
        if (Math.abs(err) > CORNER_MAX_HEADING_ERR_DEG) {
            return new Result(null, String.format(Locale.US, "REFUSED: heading %.1f deg is %.1f deg from the nearest 90 (more than %.0f)", h, Math.abs(err), CORNER_MAX_HEADING_ERR_DEG));
        }
        double x = pose.position.x, y = pose.position.y;
        if (Math.abs(x) < CORNER_MIN_OFF_CENTRE_IN || Math.abs(y) < CORNER_MIN_OFF_CENTRE_IN) {
            return new Result(null, String.format(Locale.US, "REFUSED: pose (%.1f, %.1f) is within %.0f in of a centre line, the corner is not known", x, y, CORNER_MIN_OFF_CENTRE_IN));
        }
        double half = FieldGeometry.HALF_IN;
        int wx = x > 0 ? 0 : 2, wy = y > 0 ? 1 : 3;   // the corner's walls: 0 = +x, 1 = +y, 2 = -x, 3 = -y
        int kx = wx - q, ky = wy - q;                 // the faces that point at those walls, in quarter turns from the front
        double nx = x > 0 ? half - faceDist(profile, kx) : -half + faceDist(profile, kx);
        double ny = y > 0 ? half - faceDist(profile, ky) : -half + faceDist(profile, ky);
        String text = String.format(Locale.US, "corner (%s, %s): heading %.0f (was %.1f, %+.1f); %s on the %s x %.2f (was %.2f, %+.2f); %s on the %s y %.2f (was %.2f, %+.2f)",
                x > 0 ? "+x" : "-x", y > 0 ? "+y" : "-y", q * 90.0, h, q * 90.0 - h,
                FACES[((kx % 4) + 4) % 4], x > 0 ? "+x wall" : "-x wall", nx, x, nx - x,
                FACES[((ky % 4) + 4) % 4], y > 0 ? "+y wall" : "-y wall", ny, y, ny - y);
        return new Result(new Pose2d(nx, ny, Math.toRadians(q * 90.0)), text);
    }
}
