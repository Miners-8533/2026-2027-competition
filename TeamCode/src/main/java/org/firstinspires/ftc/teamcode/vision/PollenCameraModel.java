package org.firstinspires.ftc.teamcode.vision;

/**
 * THE POLLEN CAMERA'S GEOMETRY (2026-12-03, a prototype; specs/vision.md): where a pollen lying on the tiles appears in the camera's picture, and the other way round, where on the tiles a point of the picture
 * is. Pure maths: no hardware and no SDK classes, so tools/vision/PollenCameraCheck.java runs it on a PC.
 *
 * FRAMES. The robot frame is x forward, y to the robot's LEFT, z up from the tiles, with the origin at the robot's origin (the Pinpoint's tracking point) on the floor. The field frame is the one of the rest
 * of the code (origin at the field center, heading 0 along +X, counterclockwise positive).
 *
 * THE MOUNT is where the camera's lens is in the robot frame and how it is turned: first YAW about the vertical (positive = it looks to the robot's LEFT), then PITCH DOWN about its own left-right axis
 * (positive = it looks down), then ROLL about its own line of sight (positive = its left side is higher than its right).
 *
 * THE PICTURE ANGLES are the Limelight's tx and ty in degrees: tx is positive when the target is to the RIGHT of the picture's center, ty is positive when it is ABOVE it. They are VIEW-PLANE angles
 * (tx = atan(sideways / forward), ty = atan(up / forward), both with the same forward distance): Limelight's documentation, "Additional Theory: From Pixels to Angles" (read 2026-12-03). Use the angles
 * measured from the PRINCIPAL PIXEL (the "no crosshair" values, txnc / tync): a calibrated crosshair moves the zero of the plain tx and ty. The documentation gives the sign of a single blob's ty both ways
 * (up in the theory page, down in the results specification), so the first calibration run settles it: PollenCameraFit.fitEitherTySign tries both.
 *
 * A pollen is seen at the height of its center (its radius above the tiles), so every point here is on the plane at that height.
 */
public final class PollenCameraModel {

    /** Where the camera is on the robot and how it is turned (see the class comment). Lengths in inches, angles in degrees. */
    public static final class Mount {
        public final double fwdIn, leftIn, heightIn, pitchDownDeg, yawDeg, rollDeg;

        public Mount(double fwdIn, double leftIn, double heightIn, double pitchDownDeg, double yawDeg, double rollDeg) {
            this.fwdIn = fwdIn;
            this.leftIn = leftIn;
            this.heightIn = heightIn;
            this.pitchDownDeg = pitchDownDeg;
            this.yawDeg = yawDeg;
            this.rollDeg = rollDeg;
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.US, "lens %.2f in forward, %.2f in left, %.2f in up; pitch down %.2f deg, yaw %.2f deg, roll %.2f deg", fwdIn, leftIn, heightIn, pitchDownDeg, yawDeg, rollDeg);
        }
    }

    /** A point of the picture: the Limelight's tx and ty. {@code inFront} is false when the point is behind the camera (the angles are then meaningless). */
    public static final class Picture {
        public final double txDeg, tyDeg;
        public final boolean inFront;

        Picture(double txDeg, double tyDeg, boolean inFront) {
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.inFront = inFront;
        }
    }

    /** A point on the tiles in the robot frame. {@code valid} is false when the picture point looks at or above the horizon, so its line of sight never reaches the floor. */
    public static final class Floor {
        public final double fwdIn, leftIn;
        public final boolean valid;

        Floor(double fwdIn, double leftIn, boolean valid) {
            this.fwdIn = fwdIn;
            this.leftIn = leftIn;
            this.valid = valid;
        }

        public double rangeIn() {
            return Math.hypot(fwdIn, leftIn);
        }
    }

    private final Mount mount;
    private final double targetHeightIn;
    // the camera's own axes in the robot frame: forward (the line of sight), left, up
    private final double[] f = new double[3], l = new double[3], u = new double[3];

    /** @param targetHeightIn the height above the tiles of what is looked at: a pollen's radius, 1.4 in */
    public PollenCameraModel(Mount mount, double targetHeightIn) {
        this.mount = mount;
        this.targetHeightIn = targetHeightIn;
        double yaw = Math.toRadians(mount.yawDeg), pitch = Math.toRadians(mount.pitchDownDeg), roll = Math.toRadians(mount.rollDeg);
        double cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch), cr = Math.cos(roll), sr = Math.sin(roll);
        // yaw about the vertical
        double[] f0 = {cy, sy, 0.0}, l0 = {-sy, cy, 0.0}, u0 = {0.0, 0.0, 1.0};
        // pitch down about the camera's left axis
        double[] u1 = new double[3];
        for (int i = 0; i < 3; i++) {
            f[i] = cp * f0[i] - sp * u0[i];
            u1[i] = sp * f0[i] + cp * u0[i];
        }
        // roll about the line of sight: the left axis tips up
        for (int i = 0; i < 3; i++) {
            l[i] = cr * l0[i] + sr * u1[i];
            u[i] = -sr * l0[i] + cr * u1[i];
        }
    }

    public Mount mount() {
        return mount;
    }

    /** Where a point on the tiles (robot frame, at the target height) appears in the picture. */
    public Picture project(double fwdIn, double leftIn) {
        double vx = fwdIn - mount.fwdIn, vy = leftIn - mount.leftIn, vz = targetHeightIn - mount.heightIn;
        double cf = vx * f[0] + vy * f[1] + vz * f[2];
        double cl = vx * l[0] + vy * l[1] + vz * l[2];
        double cu = vx * u[0] + vy * u[1] + vz * u[2];
        if (cf <= 1e-9) return new Picture(Double.NaN, Double.NaN, false);
        return new Picture(Math.toDegrees(Math.atan2(-cl, cf)), Math.toDegrees(Math.atan2(cu, cf)), true);
    }

    /**
     * As {@link #project}, without the trigonometry: the TANGENTS of tx and ty into {@code out} ({tan tx, tan ty}); false for a point behind the camera. For code that tests many floor points against the
     * picture's edges (the floor map): compare with the tangent of the half angle of view.
     */
    public boolean pictureTan(double fwdIn, double leftIn, double[] out) {
        double vx = fwdIn - mount.fwdIn, vy = leftIn - mount.leftIn, vz = targetHeightIn - mount.heightIn;
        double cf = vx * f[0] + vy * f[1] + vz * f[2];
        if (cf <= 1e-9) return false;
        out[0] = -(vx * l[0] + vy * l[1] + vz * l[2]) / cf;
        out[1] = (vx * u[0] + vy * u[1] + vz * u[2]) / cf;
        return true;
    }

    public double targetHeightIn() {
        return targetHeightIn;
    }

    /** Where on the tiles (robot frame, at the target height) a point of the picture is. */
    public Floor floor(double txDeg, double tyDeg) {
        double a = -Math.tan(Math.toRadians(txDeg)), b = Math.tan(Math.toRadians(tyDeg));
        double dx = f[0] + a * l[0] + b * u[0], dy = f[1] + a * l[1] + b * u[1], dz = f[2] + a * l[2] + b * u[2];
        if (dz >= -1e-6) return new Floor(Double.NaN, Double.NaN, false);   // at or above the horizon
        double t = (targetHeightIn - mount.heightIn) / dz;
        if (t <= 0.0) return new Floor(Double.NaN, Double.NaN, false);      // a camera below the target height
        return new Floor(mount.fwdIn + t * dx, mount.leftIn + t * dy, true);
    }

    /** The straight-line distance from the lens to a point on the tiles (robot frame, at the target height). */
    public double lensDistanceIn(double fwdIn, double leftIn) {
        double vx = fwdIn - mount.fwdIn, vy = leftIn - mount.leftIn, vz = targetHeightIn - mount.heightIn;
        return Math.sqrt(vx * vx + vy * vy + vz * vz);
    }

    /** How wide a ball of this diameter looks from the lens at a point on the tiles, in degrees: the second, independent range estimate (from the blob's size). */
    public double apparentDiameterDeg(double fwdIn, double leftIn, double ballDiameterIn) {
        double d = lensDistanceIn(fwdIn, leftIn);
        return d <= ballDiameterIn / 2.0 ? 180.0 : Math.toDegrees(2.0 * Math.asin(ballDiameterIn / 2.0 / d));
    }

    /** True when a picture point is inside a picture of this size (the full angles of view, degrees), less a margin on every side. */
    public static boolean inView(Picture p, double hFovDeg, double vFovDeg, double marginDeg) {
        return p.inFront && Math.abs(p.txDeg) <= hFovDeg / 2.0 - marginDeg && Math.abs(p.tyDeg) <= vFovDeg / 2.0 - marginDeg;
    }

    // ---- field frame <-> robot frame (a pose is x, y in inches and the heading in radians) ----

    /** A field point as the robot sees it: {forward, left} in the robot frame. */
    public static double[] fieldToRobot(double poseX, double poseY, double headingRad, double fieldX, double fieldY) {
        double dx = fieldX - poseX, dy = fieldY - poseY, c = Math.cos(headingRad), s = Math.sin(headingRad);
        return new double[]{c * dx + s * dy, -s * dx + c * dy};
    }

    /** A robot-frame point {forward, left} in the field frame. */
    public static double[] robotToField(double poseX, double poseY, double headingRad, double fwdIn, double leftIn) {
        double c = Math.cos(headingRad), s = Math.sin(headingRad);
        return new double[]{poseX + c * fwdIn - s * leftIn, poseY + s * fwdIn + c * leftIn};
    }
}
