package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.Actions;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * PINPOINT DRIFT TEST (2026-12-08, user; built, NOT run): measures how far the Pinpoint's pose drifts, against a physical truth: the robot squared into a field corner.
 *
 * Why: the five TeleOps of 2026-12-08 19:46 to 20:14 (hub clock) were reseeded at the start wall with heading errors of +1.0, +4.5, +19.5, +1.7, +3.1 and +12.3 deg, ALWAYS POSITIVE (a
 * one-way drift: a gyro bias or scale error, not bumps), and the misses followed it (28 % missed under 3 deg of estimated drift, 54 % at 8 deg and more). Every one of those TeleOps had
 * ADOPTED the device from the auto without recalibrating the IMU. Ruling kept (user, 2026-11): the pose is not corrected in software; this only measures.
 *
 * SETUP: the robot squared in the corner nearest the TeleOp default start, at the same heading: BACK against the rear wall (the start wall) and LEFT SIDE against the Blue Wall, facing into the field
 * (blue frame pose (-63.40, 64.15, 0)). The red corner turned 180 deg works the same (the field is the same turned 180 deg). The field must be clear along the laps (the rear launch spot, the hive's
 * outside, the audience launch spot). No mechanisms run.
 *
 * INIT: D-pad left = CALIBRATE (reset the device and recalibrate its IMU, the robot still: what an auto does), D-pad right = ADOPT (keep the device's IMU as it is and only write the corner pose:
 * what the TeleOp does after an auto, and what the D-pad reseed does). Run it once each way.
 *
 * THE TRUTH CHECK ("square"): a leg to 3 in off both walls, then a push back and left (robot frame, no turn command) at SQUARE_POWER for SQUARE_SEC, the motors off, SQUARE_REST_SEC still, and the
 * Pinpoint pose against the corner pose is logged ("DRIFT CHECK"). With RESEED_AFTER_CHECK the corner pose is then written (position and heading, the IMU not recalibrated), so each check measures one phase.
 *
 * PHASES: (1) STILL_SEC standing in the corner (gyro bias at rest); (2) a drive to the spin spot, SPIN_TURNS turns counter-clockwise in place, back to the corner, square; (3) the same clockwise; (4) LAPS
 * laps corner -> rear launch spot -> helper -> audience launch spot -> east helper -> rear launch spot -> corner at LAP_POWER, square after each. The summary line ("DRIFT SUMMARY") gives the rest drift
 * (deg/min), the spin errors split into the part that follows the turn direction (a SCALE error, % of the turn) and the part that does not, and each lap's error with its distance and turning.
 * The legs are in tools/hive/DuoPathCheck.java (the "P" legs) and clear the hive's supports.
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@Autonomous(name = "Pinpoint Drift Test", group = "Bringup")
public class PinpointDriftTest extends LinearOpMode {

    public static double STILL_SEC = 30.0;
    public static int SPIN_TURNS = 5;
    public static double SPIN_POWER = 0.5, SPIN_STOP_EARLY_DEG = 15.0, SPIN_MAX_SEC = 20.0;
    public static int LAPS = 3;
    public static double LAP_POWER = 0.8, LEG_TIMEOUT_SEC = 5.0, LEG_POS_TOL_IN = 2.0, LEG_HEADING_TOL_DEG = 5.0;
    public static double SQUARE_GAP_IN = 3.0, SQUARE_POWER = 0.3, SQUARE_SEC = 1.5, SQUARE_REST_SEC = 0.5;
    public static boolean RESEED_AFTER_CHECK = true;
    /** The spin spot and the lap points, blue frame (copies in DuoPathCheck: change both). The rear launch spot is the Hat Trick's (-48, 36); the helpers and the audience spot are the Solo's. */
    public static double SPIN_X = -48.0, SPIN_Y = 36.0;
    public static double REAR_X = -48.0, REAR_Y = 36.0, REAR_HEADING_DEG = -30.6;
    public static double HELPER_X = 36.0, HELPER_Y = 40.0;
    public static double AUD_X = 56.0, AUD_Y = 36.0, AUD_HEADING_DEG = -142.09;

    private MecanumDrive drive;
    private Pose2d corner, cornerPre;
    private final List<String> summary = new ArrayList<>();
    private double pathIn, turnedDeg;   // driven since the last check (from the Pinpoint's own pose, for the per-lap figures)
    private Pose2d lastPose;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Pinpoint Drift Test", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (drive != null) drive.stop();
            RunLog.close();
        }
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        double half = FieldGeometry.HALF_IN;
        corner = new Pose2d(-(half - profile.originFromBackIn), half - profile.originFromSideIn(), 0.0);
        cornerPre = new Pose2d(corner.position.x + SQUARE_GAP_IN, corner.position.y - SQUARE_GAP_IN, 0.0);

        boolean adopt = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) adopt = false;
            if (gamepad1.dpad_right) adopt = true;
            telemetry.addLine("PINPOINT DRIFT TEST: back to the rear wall, left side to the Blue Wall, facing the field (the corner by the start pose).");
            telemetry.addLine("Clear the field along the laps. No mechanisms run.");
            telemetry.addData("Mode (D-pad left / right)", adopt ? "ADOPT: keep the IMU, write the corner pose" : "CALIBRATE: reset and recalibrate the IMU");
            telemetry.addData("Corner pose", "(%.2f, %.2f, 0)", corner.position.x, corner.position.y);
            telemetry.addData("Plan", "still %.0f s, spin %d turns each way, %d laps; about %.0f s", STILL_SEC, SPIN_TURNS, LAPS, STILL_SEC + 2 * (SPIN_TURNS * 2.2 + 10) + LAPS * 22);
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;
        RunLog.started();

        drive = new MecanumDrive(hardwareMap, corner, adopt);   // CALIBRATE: reset, recalibrate the IMU and seed the corner; ADOPT: nothing written yet
        PinpointLocalizer loc = (PinpointLocalizer) drive.localizer;
        RunLog.event(String.format(Locale.US, "DRIFT TEST mode %s asked; PINPOINT START mode %s, %s", adopt ? "ADOPT" : "CALIBRATE", loc.startMode, loc.startNote));
        if (loc.startMode == PinpointLocalizer.StartMode.ADOPTED) {
            drive.updatePoseEstimate();
            Pose2d d = drive.getPose();
            RunLog.event(String.format(Locale.US, "DRIFT TEST adopted the device at (%.2f, %.2f, %.1f deg); the corner pose is written (the IMU is NOT recalibrated)", d.position.x, d.position.y, d.heading.toDegrees()));
            drive.setPose(corner);
        }
        RunLog.setSampler("x,y,hdg_deg,cmd_fwd,cmd_left,cmd_turn,phase," + PinpointLocalizer.SAMPLE_COLUMNS, 100, () -> {
            Pose2d p = drive.getPose();
            PoseVelocity2d c = drive.getLastCommand();
            return String.format(Locale.US, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%s", p.position.x, p.position.y, p.heading.toDegrees(), c.linearVel.x, c.linearVel.y, c.angVel, phase, drive.pinpointRow());
        });
        summary.add("mode " + (loc.startMode == PinpointLocalizer.StartMode.ADOPTED ? "ADOPT" : "CALIBRATE"));
        rest(0.5);
        lastPose = drive.getPose();

        // (1) standing still
        phase = "still";
        Pose2d p0 = drive.getPose();
        rest(STILL_SEC);
        Pose2d p1 = drive.getPose();
        double restDeg = Math.toDegrees(Rotation2d.normalize(p1.heading.toDouble() - p0.heading.toDouble()));
        String still = String.format(Locale.US, "still %.0f s: heading %+.2f deg (%+.2f deg/min), moved %.2f in", STILL_SEC, restDeg, restDeg * 60.0 / Math.max(STILL_SEC, 1e-6),
                Math.hypot(p1.position.x - p0.position.x, p1.position.y - p0.position.y));
        RunLog.event("DRIFT CHECK " + still);
        summary.add(still);
        resetPath();

        // (2), (3) spins
        double[] spinErr = new double[2];
        for (int k = 0; k < 2 && opModeIsActive(); k++) {
            int dir = k == 0 ? 1 : -1;
            phase = dir > 0 ? "spin_ccw" : "spin_cw";
            drive(new Pose2d(SPIN_X, SPIN_Y, 0.0), "to the spin spot");
            spin(dir);
            drive(new Pose2d(SPIN_X, SPIN_Y, 0.0), "back on the spin spot");
            drive(cornerPre, "to the corner");
            spinErr[k] = square((dir > 0 ? "after " + SPIN_TURNS + " turns counter-clockwise" : "after " + SPIN_TURNS + " turns clockwise"))[2];
        }
        double total = SPIN_TURNS * 360.0;
        double scalePart = (spinErr[0] - spinErr[1]) / 2.0, commonPart = (spinErr[0] + spinErr[1]) / 2.0;
        String spins = String.format(Locale.US, "spins: ccw %+.2f deg, cw %+.2f deg -> follows the turn %+.2f deg (SCALE %+.3f %% of the turn), same both ways %+.2f deg (bias and the drives)",
                spinErr[0], spinErr[1], scalePart, total > 0 ? 100.0 * scalePart / total : 0.0, commonPart);
        RunLog.event("DRIFT CHECK " + spins);
        summary.add(spins);

        // (4) laps
        for (int lap = 1; lap <= LAPS && opModeIsActive(); lap++) {
            phase = "lap" + lap;
            drive(new Pose2d(REAR_X, REAR_Y, Math.toRadians(REAR_HEADING_DEG)), "lap " + lap + ": rear launch spot");
            drive(new Pose2d(HELPER_X, HELPER_Y, Math.toRadians(AUD_HEADING_DEG)), "lap " + lap + ": helper");
            drive(new Pose2d(AUD_X, AUD_Y, Math.toRadians(AUD_HEADING_DEG)), "lap " + lap + ": audience launch spot");
            drive(new Pose2d(HELPER_X, HELPER_Y, Math.PI), "lap " + lap + ": east helper");
            drive(new Pose2d(REAR_X, REAR_Y, Math.toRadians(REAR_HEADING_DEG)), "lap " + lap + ": rear launch spot");
            drive(cornerPre, "lap " + lap + ": to the corner");
            double path = pathIn, turned = turnedDeg;
            double[] e = square("after lap " + lap);
            summary.add(String.format(Locale.US, "lap %d: %+.2f deg, %.2f in (%.0f in driven, %.0f deg turned)", lap, e[2], Math.hypot(e[0], e[1]), path, turned));
        }
        phase = "done";
        RunLog.event("DRIFT SUMMARY " + String.join(" | ", summary));
        while (opModeIsActive()) {
            telemetry.addLine("Done. DRIFT SUMMARY:");
            for (String s : summary) telemetry.addLine(s);
            telemetry.update();
            drive.updatePoseEstimate();
            RunLog.tick();
            sleep(50);
        }
    }

    private String phase = "init";

    /** Waits still for {@code sec}, the pose read and the log kept up. */
    private void rest(double sec) {
        drive.setDrivePowers(PoseVelocity2d.zero());
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            track();
            telemetry.addData("Phase", phase);
            telemetry.addData("Pose", "(%.2f, %.2f, %.2f deg)", drive.getPose().position.x, drive.getPose().position.y, drive.getPose().heading.toDegrees());
            telemetry.update();
            RunLog.tick();
            sleep(10);
        }
    }

    private void track() {
        drive.updatePoseEstimate();
        Pose2d p = drive.getPose();
        if (lastPose != null) {
            pathIn += Math.hypot(p.position.x - lastPose.position.x, p.position.y - lastPose.position.y);
            turnedDeg += Math.abs(Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - lastPose.heading.toDouble())));
        }
        lastPose = p;
    }

    private void resetPath() {
        pathIn = 0.0;
        turnedDeg = 0.0;
        lastPose = drive.getPose();
    }

    private void drive(Pose2d target, String label) {
        DriveToPose leg = new DriveToPose(drive, target).withMaxOutput(LAP_POWER).withTolerance(LEG_POS_TOL_IN, LEG_HEADING_TOL_DEG).withTimeout(LEG_TIMEOUT_SEC);
        RunLog.event(String.format(Locale.US, "DRIFT TEST drive: %s -> (%.1f, %.1f, %.1f deg)", label, target.position.x, target.position.y, target.heading.toDegrees()));
        Actions.runBlocking(this, new Action() {
            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = leg.run(packet);
                track();
                return running;
            }
        });
        drive.setDrivePowers(PoseVelocity2d.zero());
    }

    /** Turns in place {@code dir} (+1 counter-clockwise) for SPIN_TURNS turns by the Pinpoint, stopping SPIN_STOP_EARLY_DEG short to coast. */
    private void spin(int dir) {
        double goal = SPIN_TURNS * 360.0 - SPIN_STOP_EARLY_DEG, done = 0.0;
        drive.updatePoseEstimate();
        double last = drive.getPose().heading.toDouble();
        ElapsedTime t = new ElapsedTime();
        RunLog.event(String.format(Locale.US, "DRIFT TEST spin: %d turns %s at %.2f", SPIN_TURNS, dir > 0 ? "counter-clockwise" : "clockwise", SPIN_POWER));
        while (opModeIsActive() && done < goal && t.seconds() < SPIN_MAX_SEC) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), dir * SPIN_POWER));
            track();
            double h = drive.getPose().heading.toDouble();
            done += Math.abs(Math.toDegrees(Rotation2d.normalize(h - last)));
            last = h;
            RunLog.tick();
        }
        drive.setDrivePowers(PoseVelocity2d.zero());
        rest(0.6);
        RunLog.event(String.format(Locale.US, "DRIFT TEST spin done: %.0f deg by the Pinpoint in %.1f s%s", done, t.seconds(), t.seconds() >= SPIN_MAX_SEC ? " (TIME LIMIT)" : ""));
    }

    /** The truth check: pushes back and left into the corner, rests, and logs the Pinpoint against the corner pose. Returns {dx, dy, dheading deg}. */
    private double[] square(String label) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SQUARE_SEC) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-SQUARE_POWER, SQUARE_POWER), 0.0));   // robot frame: back and to the left, no turn: the walls square it
            track();
            RunLog.tick();
        }
        drive.setDrivePowers(PoseVelocity2d.zero());
        rest(SQUARE_REST_SEC);
        Pose2d p = drive.getPose();
        double dx = p.position.x - corner.position.x, dy = p.position.y - corner.position.y;
        double dh = Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - corner.heading.toDouble()));
        RunLog.event(String.format(Locale.US, "DRIFT CHECK %s: Pinpoint (%.2f, %.2f, %.2f deg), corner (%.2f, %.2f, 0): error x %+.2f, y %+.2f in, heading %+.2f deg | since the last check %.0f in driven, %.0f deg turned%s",
                label, p.position.x, p.position.y, p.heading.toDegrees(), corner.position.x, corner.position.y, dx, dy, dh, pathIn, turnedDeg,
                RESEED_AFTER_CHECK ? "; the corner pose is written (the IMU not recalibrated)" : ""));
        if (RESEED_AFTER_CHECK) drive.setPose(corner);
        drive.updatePoseEstimate();
        resetPath();
        return new double[]{dx, dy, dh};
    }
}
