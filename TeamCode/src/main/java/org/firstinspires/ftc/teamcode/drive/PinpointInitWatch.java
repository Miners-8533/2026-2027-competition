package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;
import java.util.function.Supplier;

/**
 * PINPOINT INIT WATCH (user, 2026-12-10: "the robot should not be moving at all during init. If we see movement we can recalibrate"; built, NOT run).
 *
 * Why: the 20:01 Daryl auto's Pinpoint heading gained a steady +0.70 deg/s against the hub IMU from the start (21 deg by the park), and the TeleOp that adopted it kept the same rate:
 * a bad gyro bias from the IMU calibration at INIT (resetPosAndIMU needs the robot still; that INIT lasted 2.2 s after two aborted runs). The 19:48 run, 31 s in INIT, was clean.
 *
 * What: called every INIT loop after the pose update. The robot must not move in INIT, so
 * <ul>
 *   <li>MOVED: the position changed more than MOVE_IN, or the heading turned faster than MAX_CREEP_DPS: the robot was moved. Once it has been still for STILL_SEC, the Pinpoint's IMU is
 *       recalibrated (the robot still) and the pose reseeded.</li>
 *   <li>CREEP: the position stayed but the heading changed more than CREEP_DEG, slowly: a bad gyro bias. Recalibrated and reseeded at once (the robot is still).</li>
 * </ul>
 * The reseed pose comes from the opmode: the expected start pose in the autos (the robot is placed there), the pose before the recalibration in the TeleOp (a continued auto pose
 * stays where it was; only the gyro is fixed). Nothing is changed after Start. Each recalibration is logged and shown on the INIT screen.
 */
@Config
public class PinpointInitWatch {

    /** false: INIT is only watched for the screen text, never recalibrated. */
    public static boolean ENABLED = true;
    /** A position change beyond this (in) is a move. */
    public static double MOVE_IN = 0.25;
    /** A heading change beyond this (deg) with the position still is a creep (a bad gyro bias: 0.7 deg/s on 2026-12-10 20:01 shows within a second). */
    public static double CREEP_DEG = 0.5;
    /** A heading turning faster than this (deg/s) is a hand move, not a creep. */
    public static double MAX_CREEP_DPS = 5.0;
    /** After a move, the robot must be still this long before the recalibration. */
    public static double STILL_SEC = 1.0;
    /** At most this many recalibrations per INIT (after that only the warning). */
    public static int MAX_RECALS = 10;

    private final PinpointLocalizer loc;
    private final String who;
    private double refX, refY, refH, refT;
    private double lastH, lastT;
    private boolean haveRef = false, moved = false;
    private double lastMoveT;
    private int recals = 0;
    private String lastText = "watching (keep the robot still)";

    public PinpointInitWatch(PinpointLocalizer loc, String who) {
        this.loc = loc;
        this.who = who;
    }

    /** Takes the current pose as the reference (after the opmode itself wrote a pose: an alliance change, a discarded auto pose). */
    public void reference() {
        haveRef = false;
        moved = false;
    }

    /** One INIT loop: call after the pose update. seedAfter: the pose written after a recalibration. */
    public void update(Supplier<Pose2d> seedAfter) {
        double now = System.nanoTime() / 1e9;
        Pose2d p = loc.getPose();
        double h = Math.toDegrees(p.heading.toDouble());
        if (!haveRef) {
            setRef(p, now);
            return;
        }
        double dIn = Math.hypot(p.position.x - refX, p.position.y - refY);
        double dH = Math.toDegrees(Rotation2d.normalize(Math.toRadians(h - refH)));
        double dt = now - lastT;
        double rate = dt > 1e-3 ? Math.abs(Math.toDegrees(Rotation2d.normalize(Math.toRadians(h - lastH)))) / dt : 0.0;
        lastH = h;
        lastT = now;

        if (dIn > MOVE_IN || rate > MAX_CREEP_DPS) {
            if (!moved) RunLog.event(String.format(Locale.US, "PINPOINT INIT WATCH (%s): the robot MOVED in INIT (%.2f in, %+.1f deg, turning %.1f deg/s): it is recalibrated once still for %.1f s",
                    who, dIn, dH, rate, STILL_SEC));
            moved = true;
            lastMoveT = now;
            setRef(p, now);   // follow the move: still is measured from where it stops
            lastText = "MOVED: keep the robot still (it recalibrates once still)";
            return;
        }
        if (moved) {
            if (now - lastMoveT >= STILL_SEC) recalibrate(seedAfter, String.format(Locale.US, "the robot was moved and has been still for %.1f s", now - lastMoveT));
            return;
        }
        if (Math.abs(dH) > CREEP_DEG) {
            recalibrate(seedAfter, String.format(Locale.US, "the heading crept %+.2f deg in %.1f s (%+.2f deg/s) with the robot still: a bad gyro bias", dH, now - refT, dH / Math.max(1e-3, now - refT)));
        }
    }

    private void recalibrate(Supplier<Pose2d> seedAfter, String why) {
        moved = false;
        if (!ENABLED || recals >= MAX_RECALS) {
            lastText = (recals >= MAX_RECALS ? "WARNING: still drifting after " + recals + " recalibrations: check the Pinpoint" : "would recalibrate (switched off)") + ": " + why;
            RunLog.event("PINPOINT INIT WATCH (" + who + "): " + lastText);
            setRef(loc.getPose(), System.nanoTime() / 1e9);
            return;
        }
        Pose2d seed = seedAfter.get();
        Pose2d before = loc.getPose();
        long t0 = System.nanoTime();
        boolean ok = loc.recalibrateAndSeed(seed);
        recals++;
        Pose2d after = loc.getPose();
        lastText = String.format(Locale.US, "RECALIBRATED %d time(s), last: %s%s", recals, why, ok ? "" : "   WARNING: the reseed did not read back: restart the opmode");
        RunLog.event(String.format(Locale.US, "PINPOINT INIT WATCH (%s): RECALIBRATED #%d (IMU recalibrated, the robot still): %s | pose before (%.2f, %.2f, %.1f deg), seeded (%.2f, %.2f, %.1f deg), read back %s, %.0f ms",
                who, recals, why, before.position.x, before.position.y, before.heading.toDegrees(), seed.position.x, seed.position.y, seed.heading.toDegrees(),
                ok ? String.format(Locale.US, "OK (%.2f, %.2f, %.1f deg)", after.position.x, after.position.y, after.heading.toDegrees()) : "NOT CONFIRMED", (System.nanoTime() - t0) / 1e6));
        setRef(after, System.nanoTime() / 1e9);
    }

    private void setRef(Pose2d p, double now) {
        refX = p.position.x;
        refY = p.position.y;
        refH = Math.toDegrees(p.heading.toDouble());
        refT = now;
        lastH = refH;
        lastT = now;
        haveRef = true;
    }

    /** For the INIT screen. */
    public String text() {
        return lastText;
    }

    /** For the Start line. */
    public int recalibrations() {
        return recals;
    }

    /** The heading change since the last reference (deg): how much it has crept while still. */
    public String startLine() {
        Pose2d p = loc.getPose();
        double dH = haveRef ? Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - Math.toRadians(refH))) : Double.NaN;
        return String.format(Locale.US, "PINPOINT INIT WATCH (%s) at Start: %d recalibration(s) in INIT; heading %+.2f deg over the last %.1f s still%s", who, recals,
                dH, haveRef ? System.nanoTime() / 1e9 - refT : 0.0, moved ? "; the robot was MOVING at Start" : "");
    }
}
