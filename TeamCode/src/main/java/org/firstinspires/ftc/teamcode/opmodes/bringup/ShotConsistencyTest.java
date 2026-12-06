package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpCompetition;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchMap;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.MixedSalvo;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Shot Consistency Test (2026-12-05, built, not run): how alike are the ELEMENTS of one salvo when the flywheel runs OPEN LOOP at a power set by hand? The flywheel gets no speed control at all
 * ({@link Flywheel#setManualPower}: the power you set is the power written, the encoder is only read and logged; the wheel counts as STEADY when the power has not changed for
 * Flywheel.MANUAL_STEADY_SEC, 2.5 s), so any element-to-element spread is the wheel's own: the dip as each element
 * passes and how far it recovers before the next one. The real intake, ramp, pusher and salvo run as in the TeleOp ({@link Mechanisms}), so a launch is the real thing. You judge where the shots land
 * by eye; the log records the wheel's speed for every element. Load a group of ONE kind (all pollen or all nectar; B sets the flywheel servo to match), spin up, wait for STEADY, fire.
 *
 * DRIVING: field-oriented as in the TeleOp (BLUE assumed, the usual start against the rear wall, as in the Launch Tuner). The cell is the closer of blue's two, from the pose; the TARGET LOCK (right bumper
 * on the driver's pad) turns the robot to it with the 2-D launch grid's aim where the grid has data (else the formula), exactly as the TeleOp's lock does. The screen shows the distance, the grid's saved
 * speed and aim for the spot, for reference: the wheel itself runs at the power you set.
 *
 * POWER or VOLTS: in POWER mode the written power is the set power. In VOLTS mode the set power means "at REFERENCE_VOLTS (12)" and the written power is that times REFERENCE_VOLTS over the battery
 * (at most MAX_POWER), so the wheel gets the same VOLTS as the battery sags. The power ramps (RAMP_PER_SEC) so a step does not slam the wheel.
 *
 * Controls (the power ones work from EITHER pad, so one person can run it):
 *   Gamepad 1   left stick / right stick X: drive / turn, FIELD-oriented      Left trigger (hold): precision (30 %)      Right bumper: target lock on / off
 *               A: fire a salvo (with the lock on it waits for ALIGNED, at most LAUNCH_ALIGN_WAIT_SEC)                   Left bumper (hold): outtake
 *               Back: clear a pusher fault; HOLD 1 s to reseed the pose to the start pose (square the robot on the rear wall first)
 *   Either pad  D-pad up / down: set power +/- COARSE_STEP (0.05)      D-pad right / left: +/- FINE_STEP (0.01)      X: spin up / stop (stop = power 0, the wheel coasts)
 *               Y: POWER mode / VOLTS mode      B: flywheel servo POLLEN / NECTAR (the group you are launching)      Gamepad 2 A: fire (no wait for the lock)      Gamepad 2 left trigger: outtake
 * (Never Start; no stick buttons.)
 *
 * PER ELEMENT: from the pusher's angle each element's predicted exit is known (the same model the mixed salvo uses, for the number of elements the counter reads, or ASSUME_ELEMENTS when it reads none).
 * For element k the log records the wheel's filtered speed when the arm is PRE_DEG before its exit (what it meets) and the lowest speed from there to POST_DEG after the exit (the dip it causes). A SHOT
 * line per salvo lists them and their spread; sample rows are written on every loop during a salvo, so the speed as each element leaves can also be read from the rows. At the end a SHOT TABLE per
 * setting gives, by element position, the mean speed it met and its dip, and the spread of the speeds within a salvo.
 */
@Config
@TeleOp(name = "Shot Consistency Test", group = "Bring-up")
public class ShotConsistencyTest extends LinearOpMode {

    public static double COARSE_STEP = 0.05, FINE_STEP = 0.01;
    public static double START_POWER = 0.50, MAX_POWER = 0.90;
    /** The most the written power may change per second (the wheel is not slammed to a new power). */
    public static double RAMP_PER_SEC = 1.0;
    /** In VOLTS mode the set power is the power at this battery voltage. */
    public static double REFERENCE_VOLTS = 12.0;
    /** The usual blue start: against the rear wall facing the audience wall (the Launch Tuner's). */
    public static double START_X_IN = -63.4, START_Y_IN = 16.5, START_HEADING_DEG = 0.0;
    public static double LAUNCH_ALIGN_WAIT_SEC = 1.5;
    public static double RESEED_HOLD_SEC = 1.0;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double TURN_SCALE = 0.5, PRECISION_SCALE = 0.30;
    /** Per element: the speed it meets is read when the arm is this far before its predicted exit; its dip is the lowest speed from there to POST_DEG after the exit. */
    public static double PRE_DEG = 25.0, POST_DEG = 30.0;
    /** The number of elements when the counter reads none or is not valid. */
    public static int ASSUME_ELEMENTS = 4;
    public static double SAMPLE_MS = 200.0;
    private static final double VOLTAGE_PERIOD_SEC = 0.5;
    private static final int MAX_ELEMENTS = 6;

    /** One salvo. */
    private static final class Shot {
        int no, n;
        char kind = 'P';
        String key;
        double setPower, writtenPower, volts, speedBefore, amps, distance, lockErr = Double.NaN;
        final double[] pre = new double[MAX_ELEMENTS];
        final double[] low = new double[MAX_ELEMENTS];
        final double[] exit = new double[MAX_ELEMENTS];
        final boolean[] preSet = new boolean[MAX_ELEMENTS];

        Shot() {
            Arrays.fill(pre, Double.NaN);
            Arrays.fill(low, Double.NaN);
            Arrays.fill(exit, Double.NaN);
        }

        double dip(int k) {
            return Double.isNaN(pre[k]) || Double.isNaN(low[k]) ? Double.NaN : pre[k] - low[k];
        }

        double[] values() {
            double[] v = new double[n];
            int c = 0;
            for (int k = 0; k < n; k++) if (!Double.isNaN(pre[k])) v[c++] = pre[k];
            return Arrays.copyOf(v, c);
        }
    }

    private static double mean(double[] v) {
        double s = 0.0;
        for (double d : v) s += d;
        return v.length == 0 ? Double.NaN : s / v.length;
    }

    private static double stdev(double[] v) {
        if (v.length < 2) return 0.0;
        double m = mean(v), s = 0.0;
        for (double d : v) s += (d - m) * (d - m);
        return Math.sqrt(s / (v.length - 1));
    }

    private static double range(double[] v) {
        if (v.length == 0) return Double.NaN;
        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        for (double d : v) {
            lo = Math.min(lo, d);
            hi = Math.max(hi, d);
        }
        return hi - lo;
    }

    private static String elementsText(Shot s) {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < s.n; k++) {
            if (k > 0) b.append("  ");
            b.append(String.format(Locale.US, "%d: %s/%s", k + 1, Double.isNaN(s.pre[k]) ? "-" : String.format(Locale.US, "%.0f", s.pre[k]),
                    Double.isNaN(s.dip(k)) ? "-" : String.format(Locale.US, "-%.0f", s.dip(k))));
        }
        return b.toString();
    }

    private static Pose2d startPose() {
        return new Pose2d(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));
    }

    private static double battery(VoltageSensor sensor) {
        return sensor == null ? Double.NaN : sensor.getVoltage();
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Shot Consistency Test", hardwareMap);
        try {
            runTest();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private void runTest() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose());
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE);
        if (mechanisms.flywheel == null) {
            telemetry.addLine("No flywheel on this robot: nothing to test.");
            telemetry.update();
            while (!isStopRequested()) sleep(50);
            return;
        }
        Flywheel fly = mechanisms.flywheel;
        fly.setManualPower(0.0);                    // open loop, and off until X
        mechanisms.setUseLaunchMap(false);
        mechanisms.setSpeedSetByOpMode(true);       // no "launch map empty" warning
        mechanisms.setAutoStopAfterSalvo(false);
        mechanisms.setBlueAlliance(true);           // assumed: blue
        mechanisms.setAutoTarget(true);             // the cell follows the pose (the closer of blue's two), as in the TeleOp
        mechanisms.setIntakeAlwaysOn(true);         // IN whatever the count; only the left bumper runs it OUT
        mechanisms.setOpenCell(HiveTarget.BLUE_REAR);
        mechanisms.setSpinRequested(true);
        FlywheelPosition servo = mechanisms.flywheelPosition;
        boolean servoOk = servo != null && servo.isConfigured();

        VoltageSensor batterySensor = null;
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) batterySensor = sensors.next();

        while (!isStarted() && !isStopRequested()) {
            drive.updatePoseEstimate();
            if (mechanisms.counter != null) mechanisms.counter.update();   // reads only; nothing moves in INIT
            Pose2d p = drive.getPose();
            Pose2d want = startPose();
            boolean poseOk = Math.hypot(p.position.x - want.position.x, p.position.y - want.position.y) < 1.5;
            telemetry.addData("Battery", "%.2f V", battery(batterySensor));
            telemetry.addData("Start pose to use", "X %.1f, Y %.2f in, heading %.0f deg (START_X_IN, START_Y_IN, START_HEADING_DEG in the Dashboard); BLUE assumed", want.position.x, want.position.y, Math.toDegrees(want.heading.toDouble()));
            telemetry.addData("Pinpoint pose", "%.1f, %.1f, %.0f deg   %s", p.position.x, p.position.y, p.heading.toDegrees(), poseOk ? "OK" : "WARNING: not at the start pose");
            telemetry.addData("Flywheel servo", servoOk ? "present" : "NOT configured: B does nothing");
            telemetry.addData("Mechanisms present", mechanisms.describe());
            telemetry.addLine("Open loop: the flywheel gets the POWER you set, no speed control. X spins up, D-pad sets the power, A fires when STEADY.");
            telemetry.addLine("Put the robot at the start pose and keep still while the Pinpoint calibrates; the pusher at its HOLD, the track empty. Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP shot consistency test, flywheel OPEN LOOP (manual power), start power %.2f, steps %.2f / %.2f, max %.2f, ramp %.2f/s, reference %.1f V, ready %.1f s after the power last changed, per element read %.0f deg before the exit to %.0f after, start pose (%.1f, %.1f, %.0f deg), BLUE assumed, battery %.2f V, %s",
                START_POWER, COARSE_STEP, FINE_STEP, MAX_POWER, RAMP_PER_SEC, REFERENCE_VOLTS, Flywheel.MANUAL_STEADY_SEC, PRE_DEG, POST_DEG,
                START_X_IN, START_Y_IN, START_HEADING_DEG, battery(batterySensor), mechanisms.describe()));
        if (servoOk) servo.set(FlywheelPosition.Element.POLLEN);

        // what the sample rows show
        final double[] logPower = new double[2];   // set, written
        final String[] logMode = {"POWER"};
        final double[] logVolts = {Double.NaN};
        final double[] logPose = new double[3];
        final String[] logCell = {""};
        final double[] logDistance = {Double.NaN};
        RunLog.setSampler("x,y,hdg_deg,cell,distance,power_set,power_written,mode,volts,steady_s,fly_filtered," + Mechanisms.SAMPLE_COLUMNS, (long) SAMPLE_MS,
                () -> String.format(Locale.US, "%.1f,%.1f,%.1f,%s,%.1f,%.3f,%.3f,%s,%.2f,%.2f,%.0f,%s", logPose[0], logPose[1], logPose[2], logCell[0], logDistance[0], logPower[0], logPower[1],
                        logMode[0], logVolts[0], fly.getSteadySeconds(), fly.getFilteredVelocity(), mechanisms.sampleRow()));

        TargetLock targetLock = new TargetLock();
        double driverForwardRad = Math.toRadians(TeleOpCompetition.BLUE_DRIVER_FORWARD_DEG);
        double setPower = Math.max(0.0, Math.min(MAX_POWER, START_POWER));
        double written = 0.0;
        boolean spinOn = false, voltsMode = false, burst = false, nectar = false;
        boolean lockOn = false, launchWaiting = false;
        ElapsedTime launchAlignClock = new ElapsedTime();
        double volts = battery(batterySensor);
        ElapsedTime voltClock = new ElapsedTime();
        ElapsedTime loopClock = new ElapsedTime();
        boolean backDown = false, reseeded = false;
        ElapsedTime backHold = new ElapsedTime();
        double latchedSpeed = 0.0;                 // the speed the wheel was last steady at: the setpoint the Mechanisms class compares against
        boolean salvoWas = false;
        int salvoNo = 0;
        Shot current = null;
        List<Shot> shots = new ArrayList<>();
        String notice = "";
        ElapsedTime noticeClock = new ElapsedTime();
        String lastMechNotice = "";
        ElapsedTime mechNoticeClock = new ElapsedTime();
        ElapsedTime sinceFire = new ElapsedTime();
        boolean fireOutstanding = false;

        while (opModeIsActive()) {
            double dt = Math.min(0.2, loopClock.seconds());
            loopClock.reset();
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPose();
            double heading = pose.heading.toDouble();
            if (voltClock.seconds() > VOLTAGE_PERIOD_SEC) {
                voltClock.reset();
                try {
                    volts = battery(batterySensor);
                } catch (RuntimeException ignored) {
                }
            }

            // ---- driver: field-oriented drive, as in the TeleOp ----
            double scale = gamepad1.left_trigger > TRIGGER_THRESHOLD ? PRECISION_SCALE : 1.0;
            double up = -gamepad1.left_stick_y * scale;
            double right = gamepad1.left_stick_x * scale;
            double fieldX = up * Math.cos(driverForwardRad) + right * Math.cos(driverForwardRad - Math.PI / 2.0);
            double fieldY = up * Math.sin(driverForwardRad) + right * Math.sin(driverForwardRad - Math.PI / 2.0);
            double robotForward = fieldX * Math.cos(heading) + fieldY * Math.sin(heading);
            double robotLeft = -fieldX * Math.sin(heading) + fieldY * Math.cos(heading);

            if (gamepad1.rightBumperWasPressed()) {
                lockOn = !lockOn;
                if (!lockOn) {
                    targetLock.release();
                    launchWaiting = false;
                }
                RunLog.event("COMMAND target lock " + (lockOn ? "ON" : "off") + " (driver right bumper)");
            }
            HiveTarget cell = mechanisms.getOpenCell();
            double distance = cell.distanceFrom(pose);
            LaunchGridMap.Result grid = LaunchGridMap.lookup(cell, pose.position.x, pose.position.y);
            double gridResidual = grid.hasValues() ? grid.residualDeg : Double.NaN;
            double turn;
            double lockErr = Double.NaN;
            if (lockOn) {
                turn = targetLock.turn(pose, 0.0, cell, TargetLock.farCellExtraLeftIn(cell, true), 0.0, 0.0, dt, gridResidual);
                lockErr = targetLock.errorDeg();
            } else {
                turn = -gamepad1.right_stick_x * TURN_SCALE * scale;
            }
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(robotForward, robotLeft), turn));
            if (gamepad1.backWasPressed()) mechanisms.clearPusherStall();
            if (gamepad1.back) {
                if (!backDown) {
                    backDown = true;
                    reseeded = false;
                    backHold.reset();
                }
                if (!reseeded && backHold.seconds() >= RESEED_HOLD_SEC) {
                    drive.setPose(startPose());
                    reseeded = true;
                    RunLog.event("POSE reseeded to the start pose");
                }
            } else {
                backDown = false;
            }
            mechanisms.setManualOuttake(gamepad1.left_bumper || gamepad2.left_trigger > TRIGGER_THRESHOLD);

            // ---- the set power (either pad) ----
            double before = setPower;
            boolean dUp = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
            boolean dDown = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
            boolean dRight = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
            boolean dLeft = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
            if (dUp) setPower += COARSE_STEP;
            if (dDown) setPower -= COARSE_STEP;
            if (dRight) setPower += FINE_STEP;
            if (dLeft) setPower -= FINE_STEP;
            setPower = Math.max(0.0, Math.min(MAX_POWER, Math.round(setPower * 1000.0) / 1000.0));
            if (setPower != before) RunLog.event(String.format(Locale.US, "COMMAND set power %.3f -> %.3f (%s mode) at %.1f in from %s", before, setPower, voltsMode ? "VOLTS" : "POWER", distance, cell));
            if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) {
                voltsMode = !voltsMode;
                RunLog.event(String.format(Locale.US, "COMMAND mode -> %s (reference %.1f V, battery %.2f V)", voltsMode ? "VOLTS" : "POWER", REFERENCE_VOLTS, volts));
            }
            if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) {
                if (!servoOk) {
                    notice = "no flywheel servo configured";
                    noticeClock.reset();
                } else {
                    nectar = !nectar;
                    servo.set(nectar ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);
                    RunLog.event("COMMAND flywheel servo -> " + (nectar ? "NECTAR" : "POLLEN"));
                }
            }
            if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) {
                spinOn = !spinOn;
                if (!spinOn) written = 0.0;
                RunLog.event(String.format(Locale.US, "COMMAND flywheel %s at set power %.3f (%s mode, battery %.2f V)", spinOn ? "SPIN UP" : "STOP", setPower, voltsMode ? "VOLTS" : "POWER", volts));
            }
            double wanted = 0.0;
            if (spinOn) {
                wanted = voltsMode && !Double.isNaN(volts) && volts > 5.0 ? setPower * REFERENCE_VOLTS / volts : setPower;
                wanted = Math.max(0.0, Math.min(MAX_POWER, wanted));
            }
            double step = RAMP_PER_SEC * dt;
            written = wanted > written ? Math.min(wanted, written + step) : Math.max(wanted, written - step);
            fly.setManualPower(written);

            // the setpoint the Mechanisms class compares against: where the wheel last was steady (a rough guess until it is)
            boolean steady = fly.isInLaunchBand();
            if (steady && !mechanisms.isSalvoActive()) latchedSpeed = fly.getFilteredVelocity();
            mechanisms.setManualSetpoint(latchedSpeed > 0.0 ? latchedSpeed : Math.max(1.0, written * Flywheel.OPEN_LOOP_TOP_SPEED));

            // ---- fire ----
            boolean fire = false;
            if (gamepad1.aWasPressed()) {
                if (lockOn && !targetLock.isAligned()) {
                    launchWaiting = true;
                    launchAlignClock.reset();
                } else {
                    fire = true;
                }
            }
            if (launchWaiting) {
                if (!lockOn) {
                    launchWaiting = false;
                } else if (targetLock.isAligned()) {
                    launchWaiting = false;
                    fire = true;
                } else if (launchAlignClock.seconds() > LAUNCH_ALIGN_WAIT_SEC) {
                    launchWaiting = false;
                    notice = String.format(Locale.US, "launch dropped: not aligned after %.1f s", LAUNCH_ALIGN_WAIT_SEC);
                    noticeClock.reset();
                    RunLog.event("LAUNCH queue dropped: " + notice);
                }
            }
            if (gamepad2.aWasPressed()) fire = true;
            if (fire) {
                if (!spinOn) {
                    notice = "the flywheel is off: press X first";
                    noticeClock.reset();
                    RunLog.event("FIRE ignored: the flywheel is off (press X first)");
                } else {
                    RunLog.event(String.format(Locale.US, "LAUNCH requested: %s at %.1f in, pose (%.1f, %.1f, %.0f deg), set power %.3f written %.3f (%s mode), battery %.2f V, wheel %.0f ticks/s, %s, servo %s, lock %s",
                            cell, distance, pose.position.x, pose.position.y, pose.heading.toDegrees(), setPower, written, voltsMode ? "VOLTS" : "POWER", volts, fly.getFilteredVelocity(),
                            steady ? "STEADY" : "NOT steady yet: the launch waits for it", nectar ? "NECTAR" : "POLLEN", lockOn ? String.format(Locale.US, "on err %+.1f deg", lockErr) : "off"));
                    mechanisms.requestLaunch();
                    sinceFire.reset();
                    fireOutstanding = true;
                }
            }

            // ---- the per-salvo, per-element log ----
            boolean salvoNow = mechanisms.isSalvoActive();
            if (salvoNow && !salvoWas) {
                current = new Shot();
                current.no = salvoNo + 1;
                current.kind = nectar ? 'N' : 'P';
                current.key = String.format(Locale.US, "%s %s %.2f", nectar ? "nectar" : "pollen", voltsMode ? "volts" : "power", setPower);
                current.setPower = setPower;
                current.writtenPower = written;
                current.volts = volts;
                current.speedBefore = fly.getFilteredVelocity();
                current.amps = fly.getCurrentAmps();
                current.distance = distance;
                current.lockErr = lockErr;
                boolean counted = mechanisms.counter != null && mechanisms.counter.isValid() && mechanisms.counter.count() > 0;
                current.n = Math.max(1, Math.min(MAX_ELEMENTS, counted ? mechanisms.counter.count() : ASSUME_ELEMENTS));
                StringBuilder letters = new StringBuilder();
                for (int k = 0; k < current.n; k++) letters.append(current.kind);
                List<FlywheelPosition.Element> order = MixedSalvo.fromLetters(letters.toString());
                for (int k = 0; k < current.n; k++) current.exit[k] = MixedSalvo.predictedExitDeg(order, k);
                RunLog.event(String.format(Locale.US, "SALVO %d started: %d %s element(s) (%s), predicted exits %s", current.no, current.n, current.kind == 'N' ? "nectar" : "pollen",
                        counted ? "the counter" : "ASSUMED, the counter reads none", Arrays.toString(Arrays.copyOf(current.exit, current.n))));
            }
            if (salvoNow && current != null && mechanisms.pusher != null) {
                double angle = mechanisms.pusher.getAnglePastHoldDeg();
                for (int k = 0; k < current.n; k++) {
                    double e = current.exit[k];
                    if (!current.preSet[k] && angle >= e - PRE_DEG) {
                        current.preSet[k] = true;
                        current.pre[k] = fly.getFilteredVelocity();
                        current.low[k] = fly.getVelocity();
                    }
                    if (current.preSet[k] && angle <= e + POST_DEG) {
                        current.low[k] = Math.min(current.low[k], fly.getVelocity());
                    }
                }
            }
            if (!salvoNow && salvoWas && current != null) {
                salvoNo++;
                double[] v = current.values();
                shots.add(current);
                RunLog.event(String.format(Locale.US, "SHOT %d: %s | %d element(s) | %.1f in from the cell, lock %s | set power %.3f, written %.3f, battery %.2f V, flywheel %.1f A | wheel at the start %.0f | per element (speed met / dip): %s | speed met: mean %.0f, spread (st dev) %.0f, range %.0f, last less first %+.0f",
                        current.no, current.key, current.n, current.distance, Double.isNaN(current.lockErr) ? "off" : String.format(Locale.US, "%+.1f deg", current.lockErr), current.setPower, current.writtenPower,
                        current.volts, current.amps, current.speedBefore, elementsText(current), mean(v), stdev(v), range(v), v.length > 1 ? v[v.length - 1] - v[0] : 0.0));
                current = null;
            }
            salvoWas = salvoNow;
            if (salvoNow != burst) {
                burst = salvoNow;
                RunLog.setBurst(burst);   // one row per loop during a salvo: the wheel's speed as each element leaves
            }

            logPose[0] = pose.position.x;
            logPose[1] = pose.position.y;
            logPose[2] = pose.heading.toDegrees();
            logCell[0] = cell.name();
            logDistance[0] = distance;
            logPower[0] = setPower;
            logPower[1] = written;
            logMode[0] = voltsMode ? "VOLTS" : "POWER";
            logVolts[0] = volts;

            mechanisms.setPusherLockWanted(lockOn);   // as in the TeleOp: the pusher parks during a target lock
            mechanisms.update(pose);
            RunLog.tick();

            // ---- STATUS: why a launch is not going, said on the screen (first line) ----
            String mechNotice = mechanisms.getNotice();
            if (mechNotice != null && !mechNotice.isEmpty() && !mechNotice.equals(lastMechNotice)) {
                lastMechNotice = mechNotice;
                mechNoticeClock.reset();
            }
            if (salvoNow) fireOutstanding = false;
            List<String> why = new ArrayList<>();
            if (!spinOn) why.add("the flywheel is OFF (X spins it up)");
            else if (Math.abs(written - wanted) > 0.001) why.add(String.format(Locale.US, "the power is still ramping (%.2f of %.2f)", written, wanted));
            else if (!steady) why.add(String.format(Locale.US, "the wheel is settling (%.1f of %.1f s since the power changed, speed %.0f, needs 200)", fly.getSteadySeconds(), Flywheel.MANUAL_STEADY_SEC, fly.getFilteredVelocity()));
            if (launchWaiting) why.add("waiting for the target lock to be ALIGNED");
            if (servoOk && !servo.isSettled()) why.add("the flywheel servo is still moving");
            if (mechanisms.pusher != null && mechanisms.pusher.isStalled()) why.add("the PUSHER is FAULTED (Back clears it)");
            else if (mechanisms.pusher != null && !mechanisms.pusher.isStopped() && !salvoNow) why.add("the pusher is still moving");
            String status = salvoNow ? "SALVO RUNNING"
                    : fireOutstanding && sinceFire.seconds() < 6.0 ? (why.isEmpty() ? "LAUNCH QUEUED, starting" : "LAUNCH QUEUED, held: " + String.join("; ", why))
                    : why.isEmpty() ? "READY: A fires" : "NOT READY: " + String.join("; ", why);
            telemetry.addData("STATUS", status);
            if (!lastMechNotice.isEmpty() && mechNoticeClock.seconds() < 12.0) telemetry.addData("LAST PROBLEM (" + (int) mechNoticeClock.seconds() + " s ago)", lastMechNotice);

            double mapSpeed = grid.hasValues() ? grid.speed : LaunchMap.velocityFor(distance);
            telemetry.addData("Cell (from the pose)", "%s, %.1f in   pose %.1f / %.1f / %.0f deg", cell, distance, pose.position.x, pose.position.y, pose.heading.toDegrees());
            telemetry.addData("Saved launch speed / aim here (reference)", "%.0f ticks/s%s", mapSpeed, grid.hasValues() ? String.format(Locale.US, ", grid aim %+.1f deg from the bearing", grid.residualDeg) : " (1-D map, no grid data)");
            telemetry.addData("Target lock", lockOn ? String.format(Locale.US, "ON, error %+.1f deg%s", lockErr, targetLock.isAligned() ? "  ALIGNED" : "") : "off");
            telemetry.addData("SET POWER", "%.2f   (%s mode%s)   written %.3f   battery %.2f V   servo %s", setPower, voltsMode ? "VOLTS" : "POWER", voltsMode ? String.format(Locale.US, ", at %.0f V", REFERENCE_VOLTS) : "", written, volts, nectar ? "NECTAR" : "POLLEN");
            telemetry.addData("Flywheel", "%s   %.0f ticks/s (filtered %.0f)   %s   %.1f A", spinOn ? "SPINNING" : "OFF", fly.getVelocity(), fly.getFilteredVelocity(),
                    steady ? "STEADY" : String.format(Locale.US, "settling (%.1f of %.1f s since the power changed)", fly.getSteadySeconds(), Flywheel.MANUAL_STEADY_SEC), fly.getCurrentAmps());
            if (launchWaiting) telemetry.addData("Launch", "QUEUED until ALIGNED (%.1f s left)", Math.max(0.0, LAUNCH_ALIGN_WAIT_SEC - launchAlignClock.seconds()));
            telemetry.addData("Salvos", "%d", salvoNo);
            if (!notice.isEmpty() && noticeClock.seconds() < 3.0) telemetry.addLine("NOTICE: " + notice);
            int from = Math.max(0, shots.size() - 4);
            for (int i = from; i < shots.size(); i++) {
                Shot s = shots.get(i);
                double[] v = s.values();
                telemetry.addLine(String.format(Locale.US, "#%d %s: %s | spread %.0f", s.no, s.key, elementsText(s), stdev(v)));
            }
            mechanisms.log(telemetry);
            telemetry.addLine("GP1: stick drive (field), LT precision, RB lock, A fire, LB outtake, Back fault/reseed | either pad: D-pad up/down +-0.05, right/left +-0.01, X spin/stop, Y power/volts, B pollen/nectar | GP2 A fire");
            telemetry.update();
        }

        // ---- the table at the end ----
        Map<String, List<Shot>> bySetting = new LinkedHashMap<>();
        for (Shot s : shots) {
            List<Shot> list = bySetting.get(s.key);
            if (list == null) {
                list = new ArrayList<>();
                bySetting.put(s.key, list);
            }
            list.add(s);
        }
        RunLog.event("SHOT TABLE: " + shots.size() + " salvos at " + bySetting.size() + " setting(s); per element position: mean speed met (mean dip), then the spread of the speeds within a salvo");
        for (Map.Entry<String, List<Shot>> e : bySetting.entrySet()) {
            List<Shot> list = e.getValue();
            StringBuilder pos = new StringBuilder();
            for (int k = 0; k < MAX_ELEMENTS; k++) {
                double sp = 0.0, sd = 0.0;
                int c = 0, cd = 0;
                for (Shot s : list) {
                    if (k < s.n && !Double.isNaN(s.pre[k])) {
                        sp += s.pre[k];
                        c++;
                        if (!Double.isNaN(s.dip(k))) {
                            sd += s.dip(k);
                            cd++;
                        }
                    }
                }
                if (c > 0) pos.append(String.format(Locale.US, "  el%d %.0f (dip %.0f, n=%d)", k + 1, sp / c, cd > 0 ? sd / cd : Double.NaN, c));
            }
            double withinSum = 0.0, rangeSum = 0.0;
            List<Double> means = new ArrayList<>();
            double wheelStart = 0.0, voltSum = 0.0;
            for (Shot s : list) {
                double[] v = s.values();
                withinSum += stdev(v) / list.size();
                rangeSum += range(v) / list.size();
                means.add(mean(v));
                wheelStart += s.speedBefore / list.size();
                voltSum += s.volts / list.size();
            }
            double[] mm = new double[means.size()];
            for (int i = 0; i < mm.length; i++) mm[i] = means.get(i);
            RunLog.event(String.format(Locale.US, "SHOT TABLE %s: %d salvo(s), mean battery %.2f V, wheel at the start %.0f |%s | within a salvo: mean spread (st dev) %.0f, mean range %.0f | salvo to salvo: spread of the mean speed met %.0f",
                    e.getKey(), list.size(), voltSum, wheelStart, pos, withinSum, rangeSum, stdev(mm)));
        }
        drive.stop();
        mechanisms.setIntakeRequested(false);
        mechanisms.setManualOuttake(false);
        fly.setManualPower(-1.0);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }
}
