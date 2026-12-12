package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * THE CONTROL HUB IMU AS A SECOND HEADING (2026-12-10, user: "build step 2"; logged from 2026-12-10). Logged in every opmode; since 2026-12-12 (user) the competition TeleOp's
 * {@link HeadingGuard} also reads it to catch a Pinpoint heading jump and, switch on, adopt the hub's heading (TeleOp heading only; the drift ruling lifted for this case by the user). It answers, from the logs, whether the Pinpoint's heading drifts in matches and whether that goes with its faults.
 *
 * The hub IMU (config name {@code imu}, robot_design/hub-configuration.md) is read at most every PERIOD_MS, from the run log's sampler (so only while rows are written), one I2C read of the
 * orientation quaternion. The hub's mounting on the robot is NOT RECORDED, so the quaternion is logged whole (any mounting can be worked out afterwards) beside a yaw worked out with
 * the default mounting (logo up, USB forward) and the difference from the Pinpoint's heading, zeroed at the first read. The read's time is logged too (imu_read_us), to see its cost
 * in the loop.
 *
 * TURN AXIS (2026-12-10, from the first runs' quaternions): the hub is mounted on its side, so the robot turns about the x axis of the default-mounting frame, not z. imu_yaw_deg is
 * therefore the rotation about that axis since the first read (2 atan2(x, w) of the first read's inverse times the read; + = counter-clockwise, as the Pinpoint). Checked on the
 * 19:48 Daryl auto: within 0.7 deg of the Pinpoint over 1059 deg of turning. Built, not run.
 */
@Config
public class HubImu {

    /** false: the IMU is not set up or read; the columns stay empty. */
    public static boolean ENABLED = true;
    /** At most one read this often (the sample rows come every 100 ms). */
    public static double PERIOD_MS = 200.0;

    public static final String SAMPLE_COLUMNS = "imu_yaw_deg,imu_vs_pp_deg,imu_qw,imu_qx,imu_qy,imu_qz,imu_read_us";

    private IMU imu;
    private boolean ok = false;
    private long lastReadNs = 0L;
    private double yawDeg = Double.NaN, diffDeg = Double.NaN, offsetDeg = Double.NaN;
    private float qw, qx, qy, qz;
    private double q0w = Double.NaN, q0x, q0y, q0z;   // the first read: the yaw is measured from it
    private boolean haveQ = false;
    private long reads = 0L, readUsSum = 0L, readUsMax = 0L;

    /** Sets the IMU up (INIT; the robot still). Never throws: a missing or failing IMU is logged and the columns stay empty. */
    public HubImu(HardwareMap hardwareMap) {
        if (!ENABLED) {
            RunLog.event("HUB IMU off (HubImu.ENABLED false)");
            return;
        }
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            imu.resetYaw();
            ok = true;
            RunLog.event("HUB IMU set up for logging only (imu_yaw_deg = the turn about the hub's x axis since the first read: the hub is on its side; the quaternion is logged whole), read at most every " + (int) PERIOD_MS + " ms");
        } catch (RuntimeException e) {
            ok = false;
            RunLog.event("HUB IMU not available: " + e.getClass().getSimpleName() + (e.getMessage() == null ? "" : ": " + e.getMessage()));
        }
    }

    /**
     * TURN AXIS FITTED (2026-12-12, the Pinpoint study's replay over the 12-10 to 12-12 logs): the robot turns about (0.9975, -0.0096, 0.0701) of the hub frame, 4.06 deg off its x axis.
     * The turn about it agrees better with the Pinpoint on clean runs (1.9 to 3.2 deg at most over a 2-minute TeleOp, against 1.3 to 4.7 about x). Used by {@link HeadingGuard}; the logged
     * imu_yaw_deg stays about x so the logs keep one meaning.
     */
    private static final double AX = 0.9975, AY = -0.0096, AZ = 0.0701;
    private double axisYawDeg = Double.NaN;
    private long lastGoodNs = 0L;
    private long readSeq = 0L;
    private int rowReadUs = 0;

    /** True when the IMU was set up. */
    public boolean isOk() {
        return ok;
    }

    /**
     * Reads the IMU now (one I2C read, about 7 ms), whatever PERIOD_MS says. True on a good read. A read that is all zero or the identity quaternion at exactly 1 (seen at the stop in 10 of
     * 52 logs) is refused as garbage. Shared by the log's rows and {@link HeadingGuard}, so the two never read twice in one period.
     */
    public boolean readNow() {
        if (!ok) return false;
        long now = System.nanoTime();
        lastReadNs = now;
        try {
            Quaternion q = imu.getRobotOrientationAsQuaternion();
            long readUs = (System.nanoTime() - now) / 1000L;
            rowReadUs += (int) readUs;
            if (q == null) return false;
            if ((q.w == 1.0f && q.x == 0.0f && q.y == 0.0f && q.z == 0.0f) || (q.w == 0.0f && q.x == 0.0f && q.y == 0.0f && q.z == 0.0f)) return false;
            qw = q.w;
            qx = q.x;
            qy = q.y;
            qz = q.z;
            haveQ = true;
            if (Double.isNaN(q0w)) {
                q0w = qw;
                q0x = qx;
                q0y = qy;
                q0z = qz;
            }
            yawDeg = turnAboutXDeg(qw, qx, qy, qz);
            axisYawDeg = turnAboutAxisDeg(qw, qx, qy, qz);
            lastGoodNs = now;
            readSeq++;
            reads++;
            readUsSum += readUs;
            readUsMax = Math.max(readUsMax, readUs);
            return true;
        } catch (RuntimeException e) {
            rowReadUs += (int) ((System.nanoTime() - now) / 1000L);
            return false;
        }
    }

    /** Reads when PERIOD_MS has passed since the last read (by anyone). True when a new good read was taken. */
    public boolean readIfDue() {
        if (!ok) return false;
        if (lastReadNs != 0L && (System.nanoTime() - lastReadNs) / 1e6 < PERIOD_MS) return false;
        return readNow();
    }

    /** The turn about the fitted axis since the first read (deg, + counter-clockwise; NaN before a good read). */
    public double axisYawDeg() {
        return axisYawDeg;
    }

    /** System.nanoTime of the last good read (0: none). */
    public long lastGoodReadNs() {
        return lastGoodNs;
    }

    /** Counts good reads (a new value means a fresh read). */
    public long readSeq() {
        return readSeq;
    }

    /** One sample row of {@link #SAMPLE_COLUMNS}; reads the IMU when PERIOD_MS has passed (imu_read_us is the read time spent since the last row, 0 without a read). ppHeadingDeg: the Pinpoint's heading now. */
    public String sampleRow(double ppHeadingDeg) {
        if (!ok) return ",,,,,,";
        readIfDue();
        long readUs = rowReadUs;
        rowReadUs = 0;
        if (haveQ && Double.isNaN(offsetDeg) && !Double.isNaN(ppHeadingDeg)) offsetDeg = ppHeadingDeg - yawDeg;   // zeroed at the first read
        if (!haveQ) return String.format(Locale.US, ",,,,,,%d", readUs);
        diffDeg = Double.isNaN(offsetDeg) || Double.isNaN(ppHeadingDeg) ? Double.NaN : wrap(yawDeg + offsetDeg - ppHeadingDeg);
        return String.format(Locale.US, "%.2f,%s,%.5f,%.5f,%.5f,%.5f,%d", yawDeg, Double.isNaN(diffDeg) ? "" : String.format(Locale.US, "%.2f", diffDeg), qw, qx, qy, qz, readUs);
    }

    /** For the end-of-run line: the heading difference now and the read cost. */
    public String summary() {
        if (!ok) return "not available";
        return String.format(Locale.US, "hub IMU minus Pinpoint heading %s deg at the end (zeroed at the first read), %d reads, %.1f ms mean, %.1f ms longest",
                Double.isNaN(diffDeg) ? "-" : String.format(Locale.US, "%+.2f", diffDeg), reads, reads == 0 ? 0.0 : readUsSum / 1000.0 / reads, readUsMax / 1000.0);
    }

    /** The rotation about the hub frame's x axis (the robot's turn, the hub on its side) from the first read to (w, x, y, z): r = q0^-1 * q, yaw = 2 atan2(r.x, r.w), wrapped. */
    private double turnAboutXDeg(double w, double x, double y, double z) {
        // q0^-1 = (q0w, -q0x, -q0y, -q0z) for a unit quaternion
        double rw = q0w * w + q0x * x + q0y * y + q0z * z;
        double rx = q0w * x - q0x * w - q0y * z + q0z * y;
        if (rw < 0) {
            rw = -rw;
            rx = -rx;
        }
        return wrap(Math.toDegrees(2.0 * Math.atan2(rx, rw)));
    }

    /** The twist of r = q0^-1 * q about the fitted axis (AX, AY, AZ): 2 atan2(r_vec . a, r_w), wrapped. */
    private double turnAboutAxisDeg(double w, double x, double y, double z) {
        double rw = q0w * w + q0x * x + q0y * y + q0z * z;
        double rx = q0w * x - q0x * w - q0y * z + q0z * y;
        double ry = q0w * y + q0x * z - q0y * w - q0z * x;
        double rz = q0w * z - q0x * y + q0y * x - q0z * w;
        double n = Math.sqrt(AX * AX + AY * AY + AZ * AZ);
        double p = (rx * AX + ry * AY + rz * AZ) / n;
        if (rw < 0) {
            rw = -rw;
            p = -p;
        }
        return wrap(Math.toDegrees(2.0 * Math.atan2(p, rw)));
    }

    private static double wrap(double deg) {
        double d = ((deg % 360.0) + 540.0) % 360.0 - 180.0;
        return d;
    }
}
