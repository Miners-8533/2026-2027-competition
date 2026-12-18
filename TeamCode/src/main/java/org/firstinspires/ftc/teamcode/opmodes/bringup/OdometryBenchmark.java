package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.HubImu;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.Actions;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * ODOMETRY BENCHMARK v1 (user, 2026-12-17; built, NOT run): measures the main Pinpoint against a physical truth, the robot squared into a field corner, with no one at the controls.
 * A fixed script (the same segments, powers, corners and order every run) so a later odometry setup can run exactly the same benchmark and be compared one to one.
 *
 * A TeleOp-class opmode on purpose: an autonomous is stopped by the Driver Station's 30 s timer (that is what cut both Pinpoint Drift Test runs of 2026-12-08 after the still phase).
 * No leg timeouts and no stop for a pose off the field (user): the team watches and presses Stop. The only control is gamepad1 A, which writes a "BENCH MARK" line (an event seen, e.g. a hit).
 * No mechanisms run. Keep the field clear of game elements; the field elements (four flowers, the hive) are avoided by the paths.
 *
 * SETUP: blue frame, heading 0 (facing the audience wall) the whole time except the spins, the laps and the zigzag. Start squared in corner A: BACK to the rear wall, LEFT SIDE to the Blue Wall (the
 * corner by the TeleOp start pose). The four corners, all at heading 0:
 *   A blue-rear     back to the rear wall,     left side to the Blue Wall
 *   B red-rear      back to the rear wall,     right side to the Red Wall
 *   C blue-audience FRONT to the audience wall, left side to the Blue Wall
 *   D red-audience  FRONT to the audience wall, right side to the Red Wall
 * The corner poses come from the field and robot sizes below (tape values go in FIELD_X_IN, FIELD_Y_IN, ROBOT_LENGTH_IN, ROBOT_WIDTH_IN; the tracking centre's place from CAD).
 *
 * THE TRUTH CHECK: drive to 3 in off both walls of the corner, push into it (robot frame, no turn command) at SQUARE_POWER for SQUARE_SEC, motors off, SQUARE_REST_SEC still, then a "BENCH CHECK"
 * line (key=value, read by tools/logs/odo_bench.py): the Pinpoint pose against the corner pose, the raw pod ticks and their change since the last reseed, the hub IMU's turn, the distance driven
 * and degrees turned since the last check. Then (normally) the corner pose is written (the IMU is NOT recalibrated), so each check measures one segment.
 *
 * SEGMENTS (SEGMENTS picks which, in order):
 *   0 squaring repeatability: 5 times out 8 in and back into A, no reseed in between (the truth's own spread: the floor under every other number)
 *   1 still STILL_SEC in A (gyro drift at rest)
 *   2 spins: SPIN_TURNS counter-clockwise, then clockwise, at the spin spot; A after each (heading scale apart from bias)
 *   3 corner tours: A -> C -> D -> B -> A at TOUR_POWER, heading 0, a check and reseed in every corner, TOURS times (the pod scales: A->C and D->B are the X pod forward and back, C->D and
 *     B->A the Y pod; the true distances are the field minus the robot)
 *   4 laps: the auto-style lap (rear launch spot, helper, audience spot, helper, rear spot) at each LAP_POWERS, forward then reversed, A after each (real-use error against speed)
 *   5 wall bumps: back into the rear wall at each BUMP_POWERS, A after each (impacts)
 *   6 zigzag: ZIGZAG_ROUNDS of fast sharp legs at full power between the rear wall and the hive, then A (fast turns, where the reads froze in matches)
 *   7 long run: LONG_LAPS laps with no check in between, then one check in A (how the error builds with nothing correcting it)
 *
 * INIT: D-pad left = CALIBRATE (reset the device, recalibrate its IMU, seed A: what an auto does), D-pad right = ADOPT (keep the device's IMU, only write A: what the TeleOp does after an auto).
 * The log is a bringup run log (pull_logs.py); it writes a sample row EVERY loop (burst) and the hub IMU every IMU_PERIOD_MS.
 */
@Config
@TeleOp(name = "Odometry Benchmark", group = "Bringup")
public class OdometryBenchmark extends LinearOpMode {

    public static final String BENCH_ID = "ODO-BENCH v1";
    /** Which segments run, in this order (digits 0 to 7). */
    public static String SEGMENTS = "01234567";
    /** A free note for the log's setup line (pod condition, battery number, who measured what): edit it in the Dashboard before INIT. */
    public static String NOTE = "";

    /** Tape values (inches): inside wall face to inside wall face, rear to audience (X) and Red to Blue (Y); the robot's bumper-to-bumper length (front-back) and width. */
    public static double FIELD_X_IN = 142.0, FIELD_Y_IN = 142.0;
    public static double ROBOT_LENGTH_IN = 17.48, ROBOT_WIDTH_IN = 13.70;
    /** The tracking centre from the back bumper face (CAD; ChassisProfile.ROBOT_1 originFromBackIn). It sits midway between the sides. */
    public static double ORIGIN_FROM_BACK_IN = 7.598;

    public static double SQUARE_GAP_IN = 3.0, SQUARE_POWER = 0.3, SQUARE_SEC = 1.5, SQUARE_REST_SEC = 0.5;
    public static int REPEAT_SQUARES = 5;
    public static double REPEAT_OUT_IN = 8.0;
    public static double STILL_SEC = 60.0;
    public static int SPIN_TURNS = 5;
    public static double SPIN_POWER = 0.5, SPIN_STOP_EARLY_DEG = 15.0;
    public static double SPIN_X = -48.0, SPIN_Y = 36.0;
    public static int TOURS = 2;
    public static double TOUR_POWER = 0.5;
    /** Tour lanes (blue frame), clear of the flowers: along the rear wall at x LANE_REAR_X, along the audience wall at x LANE_AUD_X, along the Blue / Red Walls at |y| LANE_SIDE_Y. */
    public static double LANE_REAR_X = -54.0, LANE_AUD_X = 52.0, LANE_SIDE_Y = 55.0;
    public static String LAP_POWERS = "0.5,0.8,1.0";
    /** The lap points (the Pinpoint Drift Test's, checked as the path check's P legs). */
    public static double REAR_X = -48.0, REAR_Y = 36.0, REAR_HEADING_DEG = -30.6;
    public static double HELPER_X = 36.0, HELPER_Y = 40.0;
    public static double AUD_X = 56.0, AUD_Y = 36.0, AUD_HEADING_DEG = -142.09;
    public static String BUMP_POWERS = "0.5,0.8,1.0";
    public static double BUMP_Y = 45.0, BUMP_FROM_X = -50.0, BUMP_SEC = 0.6;
    public static int ZIGZAG_ROUNDS = 2;
    public static double ZIGZAG_POWER = 1.0;
    public static int LONG_LAPS = 5;
    public static double LONG_POWER = 0.8;
    /** The approach to a corner (3 in off both walls) only has to be close: the push squares the robot. 2.0 in stalled the first run 2.1 in out (2026-12-17 20:48). */
    public static double CORNER_TOL_IN = 4.0;
    /** The drive's static friction term on every leg (DriveToPose.withStiction): a small correction still moves the robot instead of stalling under the dead zone. */
    public static boolean LEG_STICTION = true;
    public static double LEG_POWER = 0.6, LEG_POS_TOL_IN = 2.0, LEG_HEADING_TOL_DEG = 4.0, PASS_TOL_IN = 4.0, PASS_HEADING_TOL_DEG = 15.0;
    /** The hub IMU is read at most this often (one read is about 7 ms; the TeleOp uses 200). */
    public static double IMU_PERIOD_MS = 40.0;

    private static final double NO_TIMEOUT_SEC = 1e6;

    private MecanumDrive drive;
    private PinpointLocalizer loc;
    private HubImu hub;
    private Pose2d cA, cB, cC, cD;
    private String seg = "-", phase = "init", lastResult = "";
    private int checks = 0, marks = 0;
    private boolean lastA = false;
    private double pathIn, turnedDeg;
    private Pose2d lastPose;
    private int encX0, encY0;            // raw ticks at the last reseed
    private double imu0 = Double.NaN;    // the hub IMU's turn at the last reseed
    private double power = LEG_POWER;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Odometry Benchmark", hardwareMap);
        double imuPeriodBefore = HubImu.PERIOD_MS;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            HubImu.PERIOD_MS = imuPeriodBefore;   // a static setting: give the other opmodes theirs back
            if (drive != null) drive.stop();
            RunLog.close();
        }
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        double hx = FIELD_X_IN / 2.0, hy = FIELD_Y_IN / 2.0, back = ORIGIN_FROM_BACK_IN, front = ROBOT_LENGTH_IN - ORIGIN_FROM_BACK_IN, side = ROBOT_WIDTH_IN / 2.0;
        cA = new Pose2d(-(hx - back), hy - side, 0.0);
        cB = new Pose2d(-(hx - back), -(hy - side), 0.0);
        cC = new Pose2d(hx - front, hy - side, 0.0);
        cD = new Pose2d(hx - front, -(hy - side), 0.0);

        boolean adopt = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) adopt = false;
            if (gamepad1.dpad_right) adopt = true;
            telemetry.addLine(BENCH_ID + ": square the robot in corner A: BACK to the rear wall, LEFT SIDE to the Blue Wall, facing the audience.");
            telemetry.addLine("Field clear of game elements. No mechanisms run. No timeouts: watch it and press Stop if needed. A = mark an event.");
            telemetry.addData("Mode (D-pad left / right)", adopt ? "ADOPT: keep the IMU, write corner A" : "CALIBRATE: reset and recalibrate the IMU");
            telemetry.addData("Segments", SEGMENTS);
            telemetry.addData("Corner A", "(%.2f, %.2f, 0)", cA.position.x, cA.position.y);
            telemetry.addData("Field / robot (in)", "%.2f x %.2f / %.2f x %.2f", FIELD_X_IN, FIELD_Y_IN, ROBOT_LENGTH_IN, ROBOT_WIDTH_IN);
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;
        RunLog.started();

        HubImu.PERIOD_MS = IMU_PERIOD_MS;
        drive = new MecanumDrive(hardwareMap, cA, adopt);
        loc = (PinpointLocalizer) drive.localizer;
        RunLog.event(String.format(Locale.US, "BENCH START mode %s asked; PINPOINT START mode %s, %s", adopt ? "ADOPT" : "CALIBRATE", loc.startMode, loc.startNote));
        if (loc.startMode == PinpointLocalizer.StartMode.ADOPTED) {
            drive.updatePoseEstimate();
            Pose2d d = drive.getPose();
            RunLog.event(String.format(Locale.US, "BENCH adopted the device at (%.2f, %.2f, %.2f deg); corner A is written (the IMU is NOT recalibrated)", d.position.x, d.position.y, d.heading.toDegrees()));
            drive.setPose(cA);
        }
        drive.startPoseHealthLog(hardwareMap);
        hub = drive.hubImu();
        logSetup(profile, adopt);

        RunLog.setSampler("x,y,hdg_deg,cmd_fwd,cmd_left,cmd_turn,seg,phase," + PinpointLocalizer.SAMPLE_COLUMNS + "," + HubImu.SAMPLE_COLUMNS, 100, () -> {
            Pose2d p = drive.getPose();
            PoseVelocity2d c = drive.getLastCommand();
            return String.format(Locale.US, "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%s,%s,%s,%s", p.position.x, p.position.y, p.heading.toDegrees(), c.linearVel.x, c.linearVel.y, c.angVel, seg, phase,
                    drive.pinpointRow(), drive.poseHealthRow());
        });
        RunLog.setBurst(true);   // a row every loop, not every 100 ms

        rest(0.5);
        reseed(cA);

        for (char ch : SEGMENTS.toCharArray()) {
            if (!opModeIsActive()) break;
            switch (ch) {
                case '0': segRepeat(); break;
                case '1': segStill(); break;
                case '2': segSpins(); break;
                case '3': segTours(); break;
                case '4': segLaps(); break;
                case '5': segBumps(); break;
                case '6': segZigzag(); break;
                case '7': segLong(); break;
                default: break;
            }
        }
        seg = "-";
        phase = "done";
        drive.logPoseHealthEnd();
        RunLog.event(String.format(Locale.US, "BENCH DONE: %d checks, %d marks", checks, marks));
        while (opModeIsActive()) {
            drive.setDrivePowers(PoseVelocity2d.zero());
            tickAll();
            telemetry.addLine("Done: " + checks + " checks. Pull the logs and run tools/logs/odo_bench.py.");
            telemetry.addData("Last", lastResult);
            telemetry.update();
            sleep(20);
        }
    }

    // ----- segments -----

    private void segRepeat() {
        seg = "0";
        for (int i = 1; i <= REPEAT_SQUARES && opModeIsActive(); i++) {
            phase = "repeat" + i;
            leg(new Pose2d(cA.position.x + REPEAT_OUT_IN, cA.position.y - REPEAT_OUT_IN, 0.0), "out of A", LEG_POWER, false);
            approach(cA, 'A', LEG_POWER);
            square(cA, 'A', "repeat " + i, false);   // no reseed: the spread of these poses is the truth's own repeatability
        }
        reseed(cA);
    }

    private void segStill() {
        seg = "1";
        phase = "still";
        rest(STILL_SEC);
        check(cA, 'A', "still " + (int) STILL_SEC + " s", true);
    }

    private void segSpins() {
        seg = "2";
        for (int k = 0; k < 2 && opModeIsActive(); k++) {
            int dir = k == 0 ? 1 : -1;
            phase = dir > 0 ? "spin_ccw" : "spin_cw";
            leg(new Pose2d(SPIN_X, SPIN_Y, 0.0), "to the spin spot", LEG_POWER, false);
            spin(dir);
            leg(new Pose2d(SPIN_X, SPIN_Y, 0.0), "back on the spin spot", LEG_POWER, false);
            toCorner(cA, 'A', (dir > 0 ? "spins ccw " : "spins cw ") + SPIN_TURNS, LEG_POWER);
        }
    }

    private void segTours() {
        seg = "3";
        double p = TOUR_POWER;
        for (int t = 1; t <= TOURS && opModeIsActive(); t++) {
            phase = "tour" + t;
            // A -> C along the Blue Wall lane (the X pod forward)
            leg(new Pose2d(pre(cA).position.x, LANE_SIDE_Y, 0.0), "tour: off A to the Blue Wall lane", p, true);
            leg(new Pose2d(pre(cC).position.x, LANE_SIDE_Y, 0.0), "tour: along the Blue Wall lane", p, true);
            toCorner(cC, 'C', "tour " + t + " A->C (X pod forward)", p);
            // C -> D along the audience lane (the Y pod)
            leg(new Pose2d(LANE_AUD_X, pre(cC).position.y, 0.0), "tour: off C to the audience lane", p, true);
            leg(new Pose2d(LANE_AUD_X, pre(cD).position.y, 0.0), "tour: along the audience lane", p, true);
            toCorner(cD, 'D', "tour " + t + " C->D (Y pod)", p);
            // D -> B along the Red Wall lane (the X pod back)
            leg(new Pose2d(pre(cD).position.x, -LANE_SIDE_Y, 0.0), "tour: off D to the Red Wall lane", p, true);
            leg(new Pose2d(pre(cB).position.x, -LANE_SIDE_Y, 0.0), "tour: along the Red Wall lane", p, true);
            toCorner(cB, 'B', "tour " + t + " D->B (X pod back)", p);
            // B -> A along the rear lane (the Y pod back)
            leg(new Pose2d(LANE_REAR_X, pre(cB).position.y, 0.0), "tour: off B to the rear lane", p, true);
            leg(new Pose2d(LANE_REAR_X, pre(cA).position.y, 0.0), "tour: along the rear lane", p, true);
            toCorner(cA, 'A', "tour " + t + " B->A (Y pod back)", p);
        }
    }

    private void segLaps() {
        seg = "4";
        for (double p : powers(LAP_POWERS)) {
            for (int rev = 0; rev < 2 && opModeIsActive(); rev++) {
                phase = String.format(Locale.US, "lap_%.1f%s", p, rev == 1 ? "_rev" : "");
                lap(p, rev == 1);
                toCorner(cA, 'A', String.format(Locale.US, "lap at %.1f%s", p, rev == 1 ? " reversed" : ""), p);
            }
        }
    }

    private void segBumps() {
        seg = "5";
        for (double p : powers(BUMP_POWERS)) {
            if (!opModeIsActive()) break;
            phase = String.format(Locale.US, "bump_%.1f", p);
            leg(new Pose2d(BUMP_FROM_X, BUMP_Y, 0.0), "to the bump start", LEG_POWER, false);
            RunLog.event(String.format(Locale.US, "BENCH bump: back into the rear wall at %.2f for %.2f s", p, BUMP_SEC));
            ElapsedTime t = new ElapsedTime();
            while (opModeIsActive() && t.seconds() < BUMP_SEC) {
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-p, 0.0), 0.0));
                tickAll();
            }
            drive.setDrivePowers(PoseVelocity2d.zero());
            rest(0.3);
            toCorner(cA, 'A', String.format(Locale.US, "bump at %.1f", p), LEG_POWER);
        }
    }

    private void segZigzag() {
        seg = "6";
        double[][] pts = {{-40, 50, 90}, {-52, 32, -90}, {-34, 46, 180}, {-50, 52, 0}, {-36, 32, -135}, {-48, 44, 45}};
        for (int r = 1; r <= ZIGZAG_ROUNDS && opModeIsActive(); r++) {
            phase = "zigzag" + r;
            for (double[] q : pts) leg(new Pose2d(q[0], q[1], Math.toRadians(q[2])), "zigzag", ZIGZAG_POWER, true);
        }
        toCorner(cA, 'A', "zigzag x" + ZIGZAG_ROUNDS, LEG_POWER);
    }

    private void segLong() {
        seg = "7";
        for (int i = 1; i <= LONG_LAPS && opModeIsActive(); i++) {
            phase = "long" + i;
            lap(LONG_POWER, i % 2 == 0);
        }
        toCorner(cA, 'A', "long run: " + LONG_LAPS + " laps, no check between", LONG_POWER);
    }

    // ----- pieces -----

    /** The auto-style lap from corner A's side: the rear launch spot, the helper, the audience spot, the helper, the rear spot (reversed: the other way round). */
    private void lap(double p, boolean reversed) {
        Pose2d rear = new Pose2d(REAR_X, REAR_Y, Math.toRadians(REAR_HEADING_DEG));
        Pose2d helperIn = new Pose2d(HELPER_X, HELPER_Y, Math.toRadians(AUD_HEADING_DEG));
        Pose2d aud = new Pose2d(AUD_X, AUD_Y, Math.toRadians(AUD_HEADING_DEG));
        Pose2d helperOut = new Pose2d(HELPER_X, HELPER_Y, Math.PI);
        Pose2d[] fwd = {rear, helperIn, aud, helperOut, rear};
        Pose2d[] back = {rear, helperOut, aud, helperIn, rear};
        for (Pose2d q : reversed ? back : fwd) {
            if (!opModeIsActive()) return;
            leg(q, "lap", p, false);
        }
    }

    /** 3 in off both walls of the corner, toward the field. */
    private Pose2d pre(Pose2d c) {
        double sx = c.position.x < 0 ? 1.0 : -1.0, sy = c.position.y < 0 ? 1.0 : -1.0;
        return new Pose2d(c.position.x + sx * SQUARE_GAP_IN, c.position.y + sy * SQUARE_GAP_IN, 0.0);
    }

    private void toCorner(Pose2d c, char name, String label, double p) {
        approach(c, name, Math.min(p, LEG_POWER));
        square(c, name, label, true);
    }

    /** Pushes into the corner (robot frame, heading 0 = field frame), rests, checks; reseed writes the corner pose afterwards. */
    private void square(Pose2d c, char name, String label, boolean reseed) {
        String before = phase;
        phase = "square_" + name;
        double vx = c.position.x < 0 ? -SQUARE_POWER : SQUARE_POWER, vy = c.position.y < 0 ? -SQUARE_POWER : SQUARE_POWER;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SQUARE_SEC) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(vx, vy), 0.0));
            tickAll();
        }
        drive.setDrivePowers(PoseVelocity2d.zero());
        rest(SQUARE_REST_SEC);
        check(c, name, label, reseed);
        phase = before;
    }

    /** The BENCH CHECK line (key=value; tools/logs/odo_bench.py reads it), then the reseed. */
    private void check(Pose2d c, char name, String label, boolean reseed) {
        if (!opModeIsActive()) return;
        drive.updatePoseEstimate();
        if (hub != null) hub.readNow();
        Pose2d p = drive.getPose();
        double dx = p.position.x - c.position.x, dy = p.position.y - c.position.y;
        double dh = Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - c.heading.toDouble()));
        int ex = loc.encX(), ey = loc.encY();
        double imu = hub == null ? Double.NaN : hub.axisYawDeg();
        checks++;
        String line = String.format(Locale.US, "BENCH CHECK n=%d seg=%s label=\"%s\" corner=%c true_x=%.3f true_y=%.3f true_h=%.3f pp_x=%.3f pp_y=%.3f pp_h=%.3f err_x=%.3f err_y=%.3f err_h=%.3f "
                        + "enc_x=%d enc_y=%d d_enc_x=%d d_enc_y=%d imu_turn=%.3f path_in=%.1f turned_deg=%.1f power=%.2f reseed=%d status=%s volt=%.2f",
                checks, seg, label, name, c.position.x, c.position.y, c.heading.toDegrees(), p.position.x, p.position.y, p.heading.toDegrees(), dx, dy, dh,
                ex, ey, ex - encX0, ey - encY0, Double.isNaN(imu) || Double.isNaN(imu0) ? Double.NaN : imu - imu0, pathIn, turnedDeg, power, reseed ? 1 : 0,
                loc.getDeviceStatus(), RunLog.batteryVolts());
        RunLog.event(line);
        lastResult = String.format(Locale.US, "%s: x %+.2f, y %+.2f in, h %+.2f deg", label, dx, dy, dh);
        if (reseed) reseed(c);
        else resetPath();
    }

    /** Writes the corner pose (the IMU is not recalibrated) and starts the next segment's counts. */
    private void reseed(Pose2d c) {
        drive.setPose(c);
        drive.updatePoseEstimate();
        encX0 = loc.encX();
        encY0 = loc.encY();
        if (hub != null && hub.readNow()) imu0 = hub.axisYawDeg();
        resetPath();
    }

    /** To 3 in off both walls of the corner, within CORNER_TOL_IN. */
    private void approach(Pose2d c, char name, double p) {
        leg(pre(c), "to corner " + name, p, false, CORNER_TOL_IN);
    }

    private void leg(Pose2d target, String label, double p, boolean pass) {
        leg(target, label, p, pass, pass ? PASS_TOL_IN : LEG_POS_TOL_IN);
    }

    private void leg(Pose2d target, String label, double p, boolean pass, double tolIn) {
        power = p;
        DriveToPose leg = new DriveToPose(drive, target).withMaxOutput(p).withTimeout(NO_TIMEOUT_SEC)
                .withTolerance(tolIn, pass ? PASS_HEADING_TOL_DEG : LEG_HEADING_TOL_DEG).withStiction(LEG_STICTION);
        if (pass) leg = leg.withSettle(0.0);
        RunLog.event(String.format(Locale.US, "BENCH leg: %s -> (%.1f, %.1f, %.1f deg) at %.2f%s", label, target.position.x, target.position.y, target.heading.toDegrees(), p, pass ? " (passing)" : ""));
        final DriveToPose run = leg;
        Actions.runBlocking(this, new Action() {
            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = run.run(packet);
                tickAll();
                return running && opModeIsActive();
            }
        });
        if (!pass) drive.setDrivePowers(PoseVelocity2d.zero());
    }

    /** SPIN_TURNS turns in place by the Pinpoint ({@code dir} +1 counter-clockwise), stopping SPIN_STOP_EARLY_DEG short to coast. */
    private void spin(int dir) {
        double goal = SPIN_TURNS * 360.0 - SPIN_STOP_EARLY_DEG, done = 0.0;
        drive.updatePoseEstimate();
        double last = drive.getPose().heading.toDouble();
        ElapsedTime t = new ElapsedTime();
        power = SPIN_POWER;
        RunLog.event(String.format(Locale.US, "BENCH spin: %d turns %s at %.2f", SPIN_TURNS, dir > 0 ? "counter-clockwise" : "clockwise", SPIN_POWER));
        while (opModeIsActive() && done < goal) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), dir * SPIN_POWER));
            tickAll();
            double h = drive.getPose().heading.toDouble();
            done += Math.abs(Math.toDegrees(Rotation2d.normalize(h - last)));
            last = h;
        }
        drive.setDrivePowers(PoseVelocity2d.zero());
        rest(0.6);
        RunLog.event(String.format(Locale.US, "BENCH spin done: %.0f deg by the Pinpoint in %.1f s", done, t.seconds()));
    }

    private void rest(double sec) {
        drive.setDrivePowers(PoseVelocity2d.zero());
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            tickAll();
            sleep(5);
        }
    }

    /** One loop: the pose, the path counts, the mark button, telemetry and the log row. */
    private void tickAll() {
        drive.updatePoseEstimate();
        Pose2d p = drive.getPose();
        if (lastPose != null) {
            pathIn += Math.hypot(p.position.x - lastPose.position.x, p.position.y - lastPose.position.y);
            turnedDeg += Math.abs(Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - lastPose.heading.toDouble())));
        }
        lastPose = p;
        boolean a = gamepad1.a;
        if (a && !lastA) {
            marks++;
            RunLog.event(String.format(Locale.US, "BENCH MARK %d (gamepad1 A) in segment %s, %s, pose (%.2f, %.2f, %.2f deg)", marks, seg, phase, p.position.x, p.position.y, p.heading.toDegrees()));
        }
        lastA = a;
        telemetry.addData("Segment / phase", "%s / %s", seg, phase);
        telemetry.addData("Pose", "(%.2f, %.2f, %.2f deg)", p.position.x, p.position.y, p.heading.toDegrees());
        telemetry.addData("Checks / marks", "%d / %d", checks, marks);
        telemetry.addData("Last check", lastResult);
        telemetry.update();
        RunLog.tick();
    }

    private void resetPath() {
        pathIn = 0.0;
        turnedDeg = 0.0;
        lastPose = drive.getPose();
    }

    private static double[] powers(String list) {
        String[] parts = list.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }

    /** The setup line: everything needed to compare this run with a later one (the build commit is the log's second line). */
    private void logSetup(ChassisProfile profile, boolean adopt) {
        String conn;
        int version;
        try {
            conn = loc.pinpoint.getConnectionInfo();
            version = loc.pinpoint.getDeviceVersion();
        } catch (RuntimeException e) {
            conn = "?";
            version = -1;
        }
        RunLog.event(String.format(Locale.US, "BENCH SETUP id=\"%s\" segments=%s mode=%s profile=%s pinpoint=\"pinpoint\" connection=\"%s\" device_version=%d x_offset_mm=%.2f y_offset_mm=%.2f "
                        + "x_dir=%s y_dir=%s pod=%s ticks_per_mm=19.894367 yaw_scalar=unset field_x_in=%.3f field_y_in=%.3f robot_length_in=%.3f robot_width_in=%.3f origin_from_back_in=%.3f "
                        + "corner_A=(%.3f,%.3f) corner_B=(%.3f,%.3f) corner_C=(%.3f,%.3f) corner_D=(%.3f,%.3f) square=%.2fx%.2fs imu_period_ms=%.0f volt=%.2f note=\"%s\"",
                BENCH_ID, SEGMENTS, adopt ? "ADOPT" : "CALIBRATE", profile.label(), conn, version, PinpointLocalizer.PARAMS.xOffsetMM, PinpointLocalizer.PARAMS.yOffsetMM,
                PinpointLocalizer.PARAMS.xDirection, PinpointLocalizer.PARAMS.yDirection, PinpointLocalizer.PARAMS.podType, FIELD_X_IN, FIELD_Y_IN, ROBOT_LENGTH_IN, ROBOT_WIDTH_IN,
                ORIGIN_FROM_BACK_IN, cA.position.x, cA.position.y, cB.position.x, cB.position.y, cC.position.x, cC.position.y, cD.position.x, cD.position.y, SQUARE_POWER, SQUARE_SEC,
                IMU_PERIOD_MS, RunLog.readBatteryNow(), NOTE.replace('"', '\'')));
    }
}
