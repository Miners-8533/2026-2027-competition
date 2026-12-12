package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
import org.firstinspires.ftc.teamcode.subsystems.BoostPulser;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchLaw;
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
 * Shot Consistency Test (2026-12-05; ran eight times, 2026-12-05 23:14 to 2026-12-06 00:26, hub clock): how alike are the ELEMENTS of one salvo when the flywheel runs OPEN LOOP at a power set by hand? The flywheel gets no speed control at all
 * ({@link Flywheel#setManualPower}: the power you set is the power written, the encoder is only read and logged; the wheel counts as STEADY when the power has not changed for
 * Flywheel.MANUAL_STEADY_SEC, 2.5 s), so any element-to-element spread is the wheel's own: the dip as each element
 * passes and how far it recovers before the next one. The real intake, ramp, pusher and salvo run as in the TeleOp ({@link Mechanisms}), so a launch is the real thing. You judge where the shots land
 * by eye; the log records the wheel's speed for every element. Load a group of ONE kind (all pollen or all nectar; B sets the flywheel servo to match), spin up, wait for STEADY, fire.
 *
 * DRIVING: field-oriented as in the TeleOp (BLUE assumed, the usual start against the rear wall, as in the Launch Grid Tuner). The cell is the closer of blue's two, from the pose; the TARGET LOCK (right bumper
 * on the driver's pad) turns the robot to it with the 2-D launch grid's aim where the grid has data (else the formula), exactly as the TeleOp's lock does. The screen shows the distance, the grid's saved
 * speed and aim for the spot, for reference: the wheel itself runs at the power you set.
 *
 * POWER or VOLTS: in POWER mode the written power is the set power. In VOLTS mode the set power means "at REFERENCE_VOLTS (12)" and the written power is that times REFERENCE_VOLTS over the battery
 * (at most MAX_POWER), so the wheel gets the same VOLTS as the battery sags. The power ramps (RAMP_PER_SEC) so a step does not slam the wheel.
 *
 * CLOSED-LOOP MODES (2026-12-05): Y (either pad) cycles OPEN LOOP (the above), BANG-BANG (the Flywheel's default, and the TeleOp's controller until 2026-12-06, when the TeleOp went to the seeded band) and SEEDED BAND (Flywheel.CONTROL_MODE's alternative: a narrow band around the
 * power the open-loop map says holds the target at the battery voltage now, with a slow trim, and an element BOOST window around each element's predicted exit). In the closed modes the D-pad sets the TARGET
 * SPEED (up/down 50, right/left 10 ticks/s), the launch waits for the wheel to be in the normal launch band, and the SHOT line and key carry the mode, the target and how far the speeds met were from it.
 * POWER MAP: gamepad 2 Back (or RUN_POWER_MAP) runs the wheel open loop through MAP_START to MAP_END, measures the speed at each, fits the seed constants and applies them for the run (Back again aborts).
 *
 * Controls (the power ones work from EITHER pad, so one person can run it):
 *   Gamepad 1   left stick / right stick X: drive / turn, FIELD-oriented      Left trigger (hold): precision (30 %)      Right bumper: target lock on / off
 *               A: fire a salvo (with the lock on it waits for ALIGNED, at most LAUNCH_ALIGN_WAIT_SEC)                   Left bumper (hold): outtake
 *               Back: clear a pusher fault; HOLD 1 s to reseed the pose to the start pose (square the robot on the rear wall first)
 *   Either pad  D-pad up / down: set power +/- COARSE_STEP (0.05)      D-pad right / left: +/- FINE_STEP (0.01)      X: spin up / stop (stop = power 0, the wheel coasts)
 *               Y: control mode OPEN / BANG / SEEDED / V2      Right trigger: element boost on / off (SEEDED) or pulses on / off (V2)      B: flywheel servo POLLEN / NECTAR (the group you are launching)      Gamepad 2 right bumper: POWER / VOLTS mode      Gamepad 2 left bumper: PARK FORWARD on / off (a nectar launch parks the arm at the launch-ready position first)      Gamepad 2 A: fire (no wait for the lock)      Gamepad 2 left trigger: outtake
 * (Never Start; no stick buttons.)
 *
 * The pusher does NOT park forward in this opmode (the target lock only aims the robot), so every salvo starts from the HOLD and the intake loads again at once. The one exception, since 2026-12-06, is PARK FORWARD (on by default, PARK_FORWARD_DEFAULT): a NECTAR launch first parks the arm at the launch-ready position.
 * SEEDED FROM THE MAP (2026-12-10, the user; built, not run): in the closed modes each mode's target starts from the best expected shot at the robot's pose, the way that law launches in competition: BANG and
 * SEEDED from the map speed as tuned (the tuner and autos, and today's TeleOp), V2 from the converted speed (LaunchLaw.v2MapSpeed); the D-pad is then a TRIM on top, kept per mode. Each mode keeps what it
 * has learned (SEEDED's trim, V2's correction) across mode switches. Before every salvo in a closed mode the wheel must have been in the launch band FIRST_WARMUP_SEC on the mode's first use and STEADY_WAIT_SEC
 * after (the same for every mode); A pressed earlier queues the launch until then. The target lock is off at Start: the video study launches square on the rear wall from the standard start pose.
 * The SHOT line logs the map speeds, the seed, the trim, the target, the wheel speed the law is expected to run at, the heading before and after, the time in the band, and each element's exit time.
 * PER ELEMENT: from the pusher's angle each element's predicted exit is known (the same model the mixed salvo uses, for the number of elements the track sensors read, or ASSUME_ELEMENTS when they read none).
 * For element k the log records the wheel's filtered speed when the arm is PRE_DEG before its exit (what it meets) and the lowest speed from there to POST_DEG after the exit (the dip it causes). A SHOT
 * line per salvo lists them and their spread; sample rows are written on every loop during a salvo, so the speed as each element leaves can also be read from the rows. At the end a SHOT TABLE per
 * setting gives, by element position, the mean speed it met and its dip, and the spread of the speeds within a salvo.
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
// shown again 2026-12-10 (hidden 2026-12-07): the SEEDED V2 comparison before LaunchLaw is switched
@TeleOp(name = "Shot Consistency Test", group = "Bring-up")
public class ShotConsistencyTest extends LinearOpMode {

    public static double COARSE_STEP = 0.05, FINE_STEP = 0.01;
    public static double START_POWER = 0.50, MAX_POWER = 0.90;
    /** The most the written power may change per second (the wheel is not slammed to a new power). */
    public static double RAMP_PER_SEC = 1.0;
    /** In VOLTS mode the set power is the power at this battery voltage. */
    public static double REFERENCE_VOLTS = 12.0;
    /** The usual blue start: against the rear wall facing the audience wall (the Launch Grid Tuner's and the TeleOp's: y 16.0 since 2026-11-18; this opmode still had 16.5 until 2026-12-07). */
    public static double START_X_IN = -63.4, START_Y_IN = 16.0, START_HEADING_DEG = 0.0;
    public static double LAUNCH_ALIGN_WAIT_SEC = 1.5;
    public static double RESEED_HOLD_SEC = 1.0;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double TURN_SCALE = 0.5, PRECISION_SCALE = 0.30;
    /** Per element: the speed it meets is read when the arm is this far before its predicted exit; its dip is the lowest speed from there to POST_DEG after the exit. */
    public static double PRE_DEG = 25.0, POST_DEG = 30.0;
    /** The number of elements when the track sensors read none or the counter is not valid. */
    public static int ASSUME_ELEMENTS = 4;
    public static double SAMPLE_MS = 200.0;
    /** CLOSED-LOOP modes (Y cycles OPEN / BANG-BANG / SEEDED BAND; the right trigger toggles the element boost): the target speed, and the D-pad steps on it (up/down coarse, right/left fine). */
    /** The control mode at Start (Y cycles them): 0 OPEN, 1 BANG, 2 SEEDED, 3 V2 (the SEEDED_V2 law with its element pulses, 2026-12-10; built, not run). V2 by default, to compare it with BANG and SEEDED. */
    public static int START_CONTROL_MODE = 3;
    /** 2026-12-10 (the user): in the closed modes the target is the map's best expected shot at the pose for the mode (BANG and SEEDED: as tuned; V2: converted) plus a per-mode D-pad trim. False: the D-pad sets the target from START_TARGET_SPEED as before. */
    public static boolean SEED_FROM_MAP = true;
    /** The same warm-up for every closed mode: the wheel in the launch band this long before a salvo, FIRST_WARMUP_SEC on the mode's first use (its learning settles), STEADY_WAIT_SEC after. */
    public static double FIRST_WARMUP_SEC = 6.0, STEADY_WAIT_SEC = 1.0;   // 6 and 1 from 10 and 2 (user, 2026-12-10: quick); V2 settles 0.6 s, its trim time constant is 2 s
    /**
     * THE STUDY (2026-12-10, the user: "cycle through the modes ... with less intervention"; built, not run). True: at Start the opmode runs the comparison by itself: the wheel spins up at once, the kind is
     * STUDY_KIND (the servo set to match), the modes come in the order of STUDY_MODES (1 BANG, 2 SEEDED, 3 V2), STUDY_SALVOS_PER_MODE each, and the mode moves on after every COMPLETE salvo (every element
     * measured, no pusher fault; an incomplete one is repeated in the same mode). The operator only loads and presses A: the launch waits for the warm-ups (STUDY_PREWARM_SEC of spin before the first salvo, then
     * the usual ones); fewer than STUDY_ELEMENTS sensed asks for a second A. Y, B, the D-pad and the triggers are ignored (no mode or trim by mistake); X still stops and restarts the wheel. Nothing fires
     * by itself: hands are at the intake. Part 1: POLLEN with 3,1,2 (V2, BANG, SEEDED); part 2 (nectar, one law) is set here after the pollen run is reviewed.
     */
    public static boolean STUDY = true;
    // part 2 (user, 2026-12-10, after the pollen study 191730: V2 chosen): NECTAR with V2 only, 3 per salvo (a full nectar load);
    // the pollen part was POLLEN, "3,1,2", 4 elements
    // part 3 (user, 2026-12-10 late): the PUSHER SPEED study, POLLEN, V2 only, 4 per salvo, 8 salvos per pusher power (STUDY_PUSH_POWERS); the nectar part was NECTAR, "3", 5 salvos, 3 elements
    public static String STUDY_KIND = "POLLEN";
    public static String STUDY_MODES = "3";
    public static int STUDY_SALVOS_PER_MODE = 8, STUDY_ELEMENTS = 4;
    /**
     * THE PUSHER SPEED STUDY (2026-12-10 late, user: "a study to see how pusher velocity affects our shot consistency", 20 minutes or less, as automated as possible; built, NOT run). Non-empty: the study's
     * conditions are these pusher powers (Pusher.SWEEP_POWER and APPROACH_POWER, the salvo's forward power; 0.30 in the comp code) instead of the flywheel modes, with the flywheel in the FIRST mode of
     * STUDY_MODES the whole run. STUDY_SALVOS_PER_MODE complete salvos per power, in BALANCED rounds (A B C D, then D C B A, ...) so battery sag and warm-up do not line up with one power. The power changes
     * only between salvos; both powers go back to what they were when the opmode ends. The fast approach (APPROACH_BOOST_POWER) runs as in the comp code where it applies. The SHOT key carries
     * "push 0.30" (the SHOT TABLE groups by it) and every SHOT line the arm's measured speed at each element's exit (deg/s). Empty: the mode study as before.
     * About 10 minutes: 32 salvos at about 8 to 10 s each (the 191730 study fired one every 8 s) plus the first 20 s spin.
     */
    public static String STUDY_PUSH_POWERS = "0.22,0.30,0.38,0.46";
    public static double STUDY_PREWARM_SEC = 20.0, STUDY_CONFIRM_SEC = 5.0;   // 20 s from 60 (user, 2026-12-10: as quick as possible)
    /** AUTO FIRE in the study (2026-12-10, the user: the robot does not move or aim, the loader stands clear): once STUDY_ELEMENTS are sensed and the count has held STUDY_AUTO_FIRE_SEC (hands clear: the
     *  intake and the launcher are both at the front), the salvo is requested by itself (it still waits for the warm-ups). B (either pad) pauses and resumes it; A still fires by hand. It re-arms only after
     *  the track has read fewer than STUDY_ELEMENTS since the last salvo. */
    public static boolean STUDY_AUTO_FIRE = true;
    public static double STUDY_AUTO_FIRE_SEC = 0.5;   // 0.5 from 3 (user, 2026-12-10: no hands-clear wait needed, the loader stands safe): only lets the count settle
    /** SEEDED BAND's expected wheel speed, for the log only: about the reading step below the target plus this (the 2026-12-10 study). */
    public static double SEEDED_ABOVE_STEP = 10.0;
    public static double START_TARGET_SPEED = 1500.0, TARGET_COARSE = 50.0, TARGET_FINE = 10.0, MAX_TARGET_SPEED = 2100.0;
    /** SEEDED BAND only: the upper command is raised to center + the margin of the element's kind from BOOST_PRE_*_DEG before each element's predicted exit to BOOST_POST_*_DEG after it (the values per kind are below). */
    public static boolean BOOST_ENABLED = true;
    /** Per kind (2026-12-06, from the 00:00 and 00:13 runs: the last element's dip bottoms out 20 to 45 deg AFTER its exit, so the 10 deg window ended too soon; the boosted command was 0.93): the margin over the center, and the window from PRE before an element's predicted exit to POST after it. */
    public static double BOOST_MARGIN_POLLEN = 0.35, BOOST_PRE_POLLEN_DEG = 25.0, BOOST_POST_POLLEN_DEG = 40.0;
    public static double BOOST_MARGIN_NECTAR = 0.40, BOOST_PRE_NECTAR_DEG = 30.0, BOOST_POST_NECTAR_DEG = 40.0;
    /** POWER MAP run (gamepad 2 Back, or set this true in the Dashboard): open loop at each power from MAP_START to MAP_END, MAP_SETTLE_SEC to settle, MAP_MEASURE_SEC to measure; fits speed = a x (power x volts) - b
     *  and applies Flywheel.SEED_TICKS_PER_VOLT = a, SEED_DEAD_VOLTS = b / a for this run (copy them into Flywheel.java to keep them). */
    public static boolean RUN_POWER_MAP = false;
    /** PARK FORWARD (gamepad 2 left bumper toggles it): a NECTAR launch first parks the arm at the launch-ready position (Pusher.LAUNCH_READY_DEG, through the pusher lock, the way the autos do) and fires from there. The 2026-12-06 00:00 run
     *  jammed every nectar sweep from the HOLD at 108 deg past it; the one TeleOp nectar sweep that worked started with the arm already at 130 deg. PARK_WAIT_SEC is how long to wait for the lock before launching from the HOLD anyway. */
    public static boolean PARK_FORWARD_DEFAULT = true;
    public static double PARK_WAIT_SEC = 3.0;
    public static double MAP_START = 0.40, MAP_END = 0.90, MAP_STEP = 0.05, MAP_SETTLE_SEC = 3.0, MAP_MEASURE_SEC = 1.0;
    private static final double VOLTAGE_PERIOD_SEC = 0.5;
    private static final int MAX_ELEMENTS = 6;

    /** One salvo. */
    private static final class Shot {
        int no, n;
        char kind = 'P';
        String key, mode = "OPEN";
        double target = Double.NaN;
        double setPower, writtenPower, volts, speedBefore, amps, distance, lockErr = Double.NaN;
        final double[] pre = new double[MAX_ELEMENTS];
        final double[] low = new double[MAX_ELEMENTS];
        final double[] exit = new double[MAX_ELEMENTS];
        final boolean[] preSet = new boolean[MAX_ELEMENTS];
        double tableSpeed = Double.NaN, v2Speed = Double.NaN, seed = Double.NaN, nectarAdd, trimSpeed, expected = Double.NaN, headStart, headEnd = Double.NaN, bandSec = Double.NaN;
        final double[] exitMs = new double[MAX_ELEMENTS];
        final double[] exitArmDps = new double[MAX_ELEMENTS];   // the arm's measured speed when it passed each element's exit, deg/s (the pusher speed study)
        double pushPower = Double.NaN;
        final ElapsedTime clock = new ElapsedTime();
        double holdBaseTicks;   // the HOLD this salvo started from, as an unwrapped tick count: the angle past it keeps growing through the whole salvo (the pusher's own angle wraps at 180 deg)

        Shot() {
            Arrays.fill(pre, Double.NaN);
            Arrays.fill(low, Double.NaN);
            Arrays.fill(exitArmDps, Double.NaN);
            Arrays.fill(exit, Double.NaN);
            Arrays.fill(exitMs, Double.NaN);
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

    /** The pusher speed study's part of the SHOT line: the power and the arm's speed at each exit (empty outside it). */
    private static String armText(Shot s) {
        if (Double.isNaN(s.pushPower)) return "";
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < s.n; k++) b.append(k > 0 ? " " : "").append(Double.isNaN(s.exitArmDps[k]) ? "-" : String.format(Locale.US, "%.0f", s.exitArmDps[k]));
        return String.format(Locale.US, " | PUSH power %.2f, arm at exits deg/s [%s]", s.pushPower, b);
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

    /** The SHOT line's seed, heading, warm-up and exit-time part (2026-12-10): what the target was built from and the times to line the video up with. */
    private static String seedText(Shot s) {
        StringBuilder ex = new StringBuilder();
        for (int k = 0; k < s.n; k++) {
            if (k > 0) ex.append(", ");
            ex.append(Double.isNaN(s.exitMs[k]) ? "-" : String.format(Locale.US, "%.0f", s.exitMs[k]));
        }
        String seed = Double.isNaN(s.tableSpeed) ? "" : String.format(Locale.US, " | map as tuned %.0f, converted for V2 %.1f, nectar %+.0f, seed %s, trim %+.0f, target %.0f, expected wheel about %.0f",
                s.tableSpeed, s.v2Speed, s.nectarAdd, Double.isNaN(s.seed) ? "off (D-pad target)" : String.format(Locale.US, "%.1f", s.seed), s.trimSpeed, s.target, s.expected);
        return seed + String.format(Locale.US, " | heading %.1f -> %.1f deg | %s in the band before the launch | exits at ms after the start: %s",
                s.headStart, s.headEnd, Double.isNaN(s.bandSec) ? "-" : String.format(Locale.US, "%.1f s", s.bandSec), ex);
    }

    private static int[] studyModes() {
        List<Integer> m = new ArrayList<>();
        for (String t : STUDY_MODES.split(",")) {
            try {
                int c = Integer.parseInt(t.trim());
                if (c >= 1 && c <= 3) m.add(c);
            } catch (NumberFormatException ignored) {
            }
        }
        if (m.isEmpty()) m.add(3);
        int[] a = new int[m.size()];
        for (int i = 0; i < a.length; i++) a[i] = m.get(i);
        return a;
    }

    private static String studyModeNames() {
        final String[] names = {"OPEN", "BANG", "SEEDED", "V2"};
        StringBuilder b = new StringBuilder();
        for (int c : studyModes()) b.append(b.length() > 0 ? ", " : "").append(names[c]);
        return b.toString();
    }

    /** The pusher powers of the pusher speed study (STUDY_PUSH_POWERS), empty when it is not one. */
    private static double[] studyPushPowers() {
        List<Double> m = new ArrayList<>();
        if (STUDY_PUSH_POWERS != null) for (String t : STUDY_PUSH_POWERS.split(",")) {
            try {
                double v = Double.parseDouble(t.trim());
                if (v >= 0.10 && v <= 0.80) m.add(v);
            } catch (NumberFormatException ignored) {
            }
        }
        double[] a = new double[m.size()];
        for (int i = 0; i < a.length; i++) a[i] = m.get(i);
        return a;
    }

    /** The balanced visiting order of n conditions over rounds: 0 1 .. n-1, then n-1 .. 1 0, and so on. */
    private static int[] balancedOrder(int n, int rounds) {
        int[] a = new int[n * rounds];
        for (int r = 0; r < rounds; r++) for (int i = 0; i < n; i++) a[r * n + i] = r % 2 == 0 ? i : n - 1 - i;
        return a;
    }

    private static String powersText(double[] pw) {
        StringBuilder b = new StringBuilder();
        for (double v : pw) b.append(b.length() > 0 ? ", " : "").append(String.format(Locale.US, "%.2f", v));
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
        mechanisms.setLaunchGrid(false, "Shot Consistency Test");
        mechanisms.setNectarDeltaByDistance(TeleOpCompetition.NECTAR_DELTA_BY_DISTANCE);   // a nectar seed adds the TeleOp's nectar speed (by the distance), 2026-12-10   // the grid would override the target speed in the closed-loop modes; the aim here is read from the grid directly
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
            if (STUDY && studyPushPowers().length > 0) telemetry.addLine(String.format(Locale.US, "PUSHER SPEED STUDY: %s, %d per salvo, flywheel %s, pusher powers %s, %d salvos each (balanced order), about 10 min. At Start the wheel SPINS UP AT ONCE. Start the video first. Load %d: it fires by itself.",
                    STUDY_KIND, STUDY_ELEMENTS, studyModeNames().split(",")[0], powersText(studyPushPowers()), STUDY_SALVOS_PER_MODE, STUDY_ELEMENTS));
            else if (STUDY) telemetry.addLine(String.format(Locale.US, "STUDY: %s, modes %s, %d salvos each. At Start the wheel SPINS UP AT ONCE. Start the video first. You only load %d and press A; the screen says the mode.",
                    STUDY_KIND, studyModeNames(), STUDY_SALVOS_PER_MODE, STUDY_ELEMENTS));
            telemetry.addLine("Put the robot at the start pose and keep still while the Pinpoint calibrates; the pusher at its HOLD, the track empty. Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP shot consistency test, flywheel OPEN LOOP (manual power), start power %.2f, steps %.2f / %.2f, max %.2f, ramp %.2f/s, reference %.1f V, ready %.1f s after the power last changed, per element read %.0f deg before the exit to %.0f after, start pose (%.1f, %.1f, %.0f deg), BLUE assumed, battery %.2f V, %s",
                START_POWER, COARSE_STEP, FINE_STEP, MAX_POWER, RAMP_PER_SEC, REFERENCE_VOLTS, Flywheel.MANUAL_STEADY_SEC, PRE_DEG, POST_DEG,
                START_X_IN, START_Y_IN, START_HEADING_DEG, battery(batterySensor), mechanisms.describe()));
        if (servoOk) servo.set(FlywheelPosition.Element.POLLEN);
        final boolean studyNectar = STUDY && STUDY_KIND.trim().toUpperCase(Locale.US).startsWith("N");
        if (studyNectar && servoOk) servo.set(FlywheelPosition.Element.NECTAR);

        // what the sample rows show
        final double[] logPower = new double[2];   // set, written
        final String[] logMode = {"OPEN"};
        final double[] logVolts = {Double.NaN};
        final double[] logPose = new double[3];
        final String[] logCell = {""};
        final double[] logDistance = {Double.NaN};
        RunLog.setSampler("x,y,hdg_deg,cell,distance,power_set,power_written,mode,volts,steady_s,fly_filtered,fly_target,fly_trim,fly_seed," + Mechanisms.SAMPLE_COLUMNS, (long) SAMPLE_MS,
                () -> String.format(Locale.US, "%.1f,%.1f,%.1f,%s,%.1f,%.3f,%.3f,%s,%.2f,%.2f,%.0f,%.0f,%.3f,%.3f,%s", logPose[0], logPose[1], logPose[2], logCell[0], logDistance[0], logPower[0], logPower[1],
                        logMode[0], logVolts[0], fly.getSteadySeconds(), fly.getFilteredVelocity(), fly.getTargetVelocity(), fly.getTrim(), fly.getSeedPower(), mechanisms.sampleRow()));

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
        int ctrl = Math.max(0, Math.min(3, START_CONTROL_MODE));   // 0 OPEN LOOP, 1 BANG-BANG, 2 SEEDED BAND, 3 SEEDED V2 (2026-12-10)
        final String[] ctrlNames = {"OPEN", "BANG", "SEEDED", "V2"};
        BoostPulser pulser = new BoostPulser(fly);   // V2's element pulses (the same scheduler the TeleOp, autos and tuners use through ElementTracker)
        String pulseText = "";
        if (ctrl >= 2) fly.resetTrim();   // at Start only: each mode keeps what it learns across switches (2026-12-10)
        double targetSpeed = START_TARGET_SPEED;
        final double[] modeTrim = new double[4];      // the D-pad trim per mode when SEED_FROM_MAP
        final boolean[] warmed = new boolean[4];      // the mode has had its first warm-up
        double seedSpeed = START_TARGET_SPEED;        // the map's best expected shot for the mode, held through a salvo
        ElapsedTime bandClock = new ElapsedTime();    // how long the wheel has been in the launch band (reset outside it, in a salvo, on a mode or trim change)
        boolean warmWaiting = false;                  // A pressed before the warm-up was done: the launch waits for it
        double bandAtFire = Double.NaN;
        // THE STUDY (2026-12-10)
        final double[] pushPowers = STUDY ? studyPushPowers() : new double[0];
        final boolean pushStudy = pushPowers.length > 0;
        final double savedSweep = Pusher.SWEEP_POWER, savedApproach = Pusher.APPROACH_POWER;   // put back when the opmode ends
        final int[] pushSeq = pushStudy ? balancedOrder(pushPowers.length, STUDY_SALVOS_PER_MODE) : new int[0];
        int pushPos = 0;
        final int[] studyOrder;
        if (pushStudy) {   // one condition per pusher power, all in the first mode of STUDY_MODES
            studyOrder = new int[pushPowers.length];
            Arrays.fill(studyOrder, studyModes()[0]);
        } else {
            studyOrder = studyModes();
        }
        final int[] studyDone = new int[studyOrder.length];
        int studyIdx = 0;
        boolean studyFinished = false, confirmPending = false;
        boolean autoFireOn = STUDY_AUTO_FIRE, autoArmed = true;
        ElapsedTime fullClock = new ElapsedTime();   // how long the count has held at STUDY_ELEMENTS or more
        ElapsedTime studyClock = new ElapsedTime(), confirmClock = new ElapsedTime();
        if (STUDY) {
            ctrl = studyOrder[0];
            nectar = studyNectar;
            spinOn = true;
            if (pushStudy) {
                Pusher.SWEEP_POWER = pushPowers[pushSeq[0]];
                Pusher.APPROACH_POWER = pushPowers[pushSeq[0]];
                studyIdx = pushSeq[0];
                RunLog.event(String.format(Locale.US, "PUSH STUDY started: pusher powers %s (comp %.2f / %.2f), %d salvos each in balanced rounds, flywheel %s; first power %.2f",
                        powersText(pushPowers), savedSweep, savedApproach, STUDY_SALVOS_PER_MODE, ctrlNames[ctrl], Pusher.SWEEP_POWER));
            }
            RunLog.event(String.format(Locale.US, "STUDY started: %s, modes %s, %d salvos each, %d elements per salvo, %.0f s of spin before the first salvo; first mode %s",
                    studyNectar ? "NECTAR" : "POLLEN", studyModeNames(), STUDY_SALVOS_PER_MODE, STUDY_ELEMENTS, STUDY_PREWARM_SEC, ctrlNames[ctrl]));
        }
        boolean rtWas = false;
        boolean parkOn = PARK_FORWARD_DEFAULT;      // gamepad 2 left bumper toggles it
        boolean parkWaiting = false, parkActive = false;   // waiting for the lock to finish before the launch is requested / the launch-ready request is open (until the salvo starts)
        ElapsedTime parkClock = new ElapsedTime();
        boolean boostOn = BOOST_ENABLED || STUDY;   // the study holds the boost/pulses on            // right trigger toggles it for the run (BOOST_ENABLED is where it starts)
        // the power map run
        boolean mapActive = false;
        int mapStep = 0, mapPhase = 0, mapN = 0;
        double mapSumV = 0.0, mapSumVolts = 0.0, mapPower = 0.0;
        ElapsedTime mapClock = new ElapsedTime();
        List<double[]> mapPts = new ArrayList<>();
        String mapText = "";

        try {
            while (opModeIsActive()) {
                double dt = Math.min(0.2, loopClock.seconds());
                loopClock.reset();
                drive.updatePoseEstimate();
                Pose2d pose = drive.getPose();
                double heading = pose.heading.toDouble();
                if (voltClock.seconds() > (mapActive ? 0.1 : VOLTAGE_PERIOD_SEC)) {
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

                // ---- the control mode (Y, either pad), the element boost (right trigger, either pad), and the set power or target speed (D-pad, either pad) ----
                boolean rtNow = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
                if (STUDY && rtNow && !rtWas) {
                    notice = "the study holds the boost/pulses on";
                    noticeClock.reset();
                } else if (rtNow && !rtWas) {
                    boostOn = !boostOn;
                    RunLog.event(String.format(Locale.US, "COMMAND element boost -> %s (counts in SEEDED BAND only; control mode %s)", boostOn ? "ON" : "off", ctrlNames[ctrl]));
                }
                rtWas = rtNow;
                if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) {
                    if (STUDY) {
                        notice = "the study chooses the mode";
                        noticeClock.reset();
                    } else if (mechanisms.isSalvoActive() || mapActive) {
                        notice = "mode cannot change during a salvo or the power map run";
                        noticeClock.reset();
                    } else {
                        ctrl = (ctrl + 1) % 4;
                        bandClock.reset();
                        warmWaiting = false;
                        RunLog.event(String.format(Locale.US, "COMMAND control mode -> %s (%s, set power %.3f, battery %.2f V, learning kept: SEEDED trim %+.3f, V2 trim %+.3f)", ctrlNames[ctrl],
                                SEED_FROM_MAP && ctrl != 0 ? String.format(Locale.US, "trim %+.0f ticks/s on the map", modeTrim[ctrl]) : String.format(Locale.US, "target %.0f ticks/s", targetSpeed), setPower, volts, fly.getTrim(), fly.getV2Trim()));
                    }
                }
                double before = setPower;
                double beforeTarget = targetSpeed;
                boolean dUp = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
                boolean dDown = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
                boolean dRight = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
                boolean dLeft = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
                if (STUDY && (dUp || dDown || dRight || dLeft)) {
                    dUp = dDown = dRight = dLeft = false;
                    notice = "the study holds the targets (no trims)";
                    noticeClock.reset();
                }
                if (ctrl == 0) {
                    if (dUp) setPower += COARSE_STEP;
                    if (dDown) setPower -= COARSE_STEP;
                    if (dRight) setPower += FINE_STEP;
                    if (dLeft) setPower -= FINE_STEP;
                    setPower = Math.max(0.0, Math.min(MAX_POWER, Math.round(setPower * 1000.0) / 1000.0));
                    if (setPower != before) RunLog.event(String.format(Locale.US, "COMMAND set power %.3f -> %.3f (%s mode) at %.1f in from %s", before, setPower, voltsMode ? "VOLTS" : "POWER", distance, cell));
                } else if (SEED_FROM_MAP) {
                    // the target is the map's best expected shot for this mode plus the mode's own trim (2026-12-10)
                    double tableSpeed = grid.hasValues() ? grid.tableSpeed : LaunchMap.velocityFor(distance);
                    double v2Seed = grid.hasValues() ? grid.v2Speed : LaunchLaw.v2MapSpeed(tableSpeed, LaunchLaw.TUNED_BANG);
                    // a NECTAR group (B) adds the TeleOp's nectar speed, as competition does for every law (V2 adds it to the converted pollen speed)
                    if (!mechanisms.isSalvoActive()) seedSpeed = (ctrl == 3 ? v2Seed : tableSpeed) + (nectar ? mechanisms.nectarDeltaAt(distance) : 0.0);
                    double beforeTrim = modeTrim[ctrl];
                    if (dUp) modeTrim[ctrl] += TARGET_COARSE;
                    if (dDown) modeTrim[ctrl] -= TARGET_COARSE;
                    if (dRight) modeTrim[ctrl] += TARGET_FINE;
                    if (dLeft) modeTrim[ctrl] -= TARGET_FINE;
                    targetSpeed = Math.max(0.0, Math.min(MAX_TARGET_SPEED, seedSpeed + modeTrim[ctrl]));
                    if (modeTrim[ctrl] != beforeTrim) {
                        bandClock.reset();
                        RunLog.event(String.format(Locale.US, "COMMAND %s trim %+.0f -> %+.0f ticks/s: map seed %.0f, target %.0f, at %.1f in from %s", ctrlNames[ctrl], beforeTrim, modeTrim[ctrl], seedSpeed, targetSpeed, distance, cell));
                    }
                } else {
                    if (dUp) targetSpeed += TARGET_COARSE;
                    if (dDown) targetSpeed -= TARGET_COARSE;
                    if (dRight) targetSpeed += TARGET_FINE;
                    if (dLeft) targetSpeed -= TARGET_FINE;
                    targetSpeed = Math.max(0.0, Math.min(MAX_TARGET_SPEED, targetSpeed));
                    if (targetSpeed != beforeTarget) {
                        bandClock.reset();
                        RunLog.event(String.format(Locale.US, "COMMAND target speed %.0f -> %.0f ticks/s (%s) at %.1f in from %s", beforeTarget, targetSpeed, ctrlNames[ctrl], distance, cell));
                    }
                }
                if (gamepad2.leftBumperWasPressed()) {
                    parkOn = !parkOn;
                    RunLog.event("COMMAND park forward for nectar launches -> " + (parkOn ? "ON" : "off"));
                }
                if (gamepad2.rightBumperWasPressed()) {
                    voltsMode = !voltsMode;
                    RunLog.event(String.format(Locale.US, "COMMAND mode -> %s (reference %.1f V, battery %.2f V)", voltsMode ? "VOLTS" : "POWER", REFERENCE_VOLTS, volts));
                }
                if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) {
                    if (STUDY) {
                        autoFireOn = !autoFireOn;
                        notice = "AUTO FIRE " + (autoFireOn ? "ON" : "PAUSED") + " (B); the study holds the kind (" + (nectar ? "NECTAR" : "POLLEN") + ")";
                        noticeClock.reset();
                        RunLog.event("STUDY auto fire " + (autoFireOn ? "ON" : "PAUSED") + " (B)");
                    } else if (!servoOk) {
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
                    if (!spinOn) {
                        written = 0.0;
                        warmWaiting = false;
                    }
                    RunLog.event(String.format(Locale.US, "COMMAND flywheel %s at set power %.3f (%s mode, battery %.2f V)", spinOn ? "SPIN UP" : "STOP", setPower, voltsMode ? "VOLTS" : "POWER", volts));
                }
                // ---- the power map run (gamepad 2 Back, or RUN_POWER_MAP) ----
                boolean mapBack = gamepad2.backWasPressed() && !STUDY;   // no power map run during the study
                if ((RUN_POWER_MAP || mapBack) && !mapActive && !mechanisms.isSalvoActive()) {
                    RUN_POWER_MAP = false;
                    mapActive = true;
                    mapStep = 0;
                    mapPhase = 0;
                    mapPts.clear();
                    mapText = "";
                    RunLog.event(String.format(Locale.US, "POWER MAP started: open loop, power %.2f to %.2f in steps of %.2f, %.1f s settle + %.1f s measure each, battery %.2f V (the robot must stay still; the flywheel runs on its own)",
                            MAP_START, MAP_END, MAP_STEP, MAP_SETTLE_SEC, MAP_MEASURE_SEC, volts));
                } else if (mapActive && mapBack) {
                    mapActive = false;
                    RunLog.event("POWER MAP aborted (gamepad 2 Back)");
                }
                RUN_POWER_MAP = false;
                boolean closed = ctrl != 0 && !mapActive;
                double wanted = 0.0;
                if (mapActive) {
                    mapPower = MAP_START + mapStep * MAP_STEP;
                    if (mapPower > MAP_END + 1e-6) {
                        // done: least squares speed = a x (power x volts) + c
                        int n = mapPts.size();
                        double sx = 0, sy = 0, sxx = 0, sxy = 0;
                        for (double[] pt : mapPts) {
                            sx += pt[1];
                            sy += pt[2];
                            sxx += pt[1] * pt[1];
                            sxy += pt[1] * pt[2];
                        }
                        double den = n * sxx - sx * sx;
                        if (n >= 3 && Math.abs(den) > 1e-9) {
                            double a = (n * sxy - sx * sy) / den;
                            double c = (sy - a * sx) / n;
                            double dead = -c / a;
                            double maxRes = 0.0;
                            for (double[] pt : mapPts) maxRes = Math.max(maxRes, Math.abs(pt[2] - (a * pt[1] + c)));
                            boolean sane = a > 100.0 && a < 400.0 && dead > -1.0 && dead < 4.0;
                            if (sane) {
                                Flywheel.SEED_TICKS_PER_VOLT = a;
                                Flywheel.SEED_DEAD_VOLTS = dead;
                            }
                            mapText = String.format(Locale.US, "fit: speed = %.1f x (power x volts - %.2f V), largest residual %.0f ticks/s, %s", a, dead, maxRes, sane ? "APPLIED to Flywheel.SEED_TICKS_PER_VOLT / SEED_DEAD_VOLTS (copy them into Flywheel.java to keep them)" : "REJECTED (out of the expected range), not applied");
                        } else {
                            mapText = "fit failed: too few points";
                        }
                        RunLog.event("POWER MAP finished: " + mapText);
                        mapActive = false;
                        spinOn = false;
                    } else {
                        wanted = Math.min(MAX_POWER, mapPower);
                        if (mapPhase == 0 && Math.abs(written - wanted) < 0.001) {
                            mapPhase = 1;
                            mapClock.reset();
                        } else if (mapPhase == 1 && mapClock.seconds() >= MAP_SETTLE_SEC) {
                            mapPhase = 2;
                            mapClock.reset();
                            mapN = 0;
                            mapSumV = 0.0;
                            mapSumVolts = 0.0;
                        } else if (mapPhase == 2) {
                            mapSumV += fly.getVelocity();
                            mapSumVolts += volts;
                            mapN++;
                            if (mapClock.seconds() >= MAP_MEASURE_SEC && mapN > 0) {
                                double mv = mapSumV / mapN, mvolts = mapSumVolts / mapN;
                                mapPts.add(new double[]{mapPower, mapPower * mvolts, mv});
                                RunLog.event(String.format(Locale.US, "POWER MAP point %d: power %.3f, battery %.2f V (power x volts %.2f), speed %.0f ticks/s (%d samples)", mapPts.size(), mapPower, mvolts, mapPower * mvolts, mv, mapN));
                                mapStep++;
                                mapPhase = 0;
                            }
                        }
                    }
                } else if (spinOn) {
                    wanted = voltsMode && !Double.isNaN(volts) && volts > 5.0 ? setPower * REFERENCE_VOLTS / volts : setPower;
                    wanted = Math.max(0.0, Math.min(MAX_POWER, wanted));
                }
                double step = RAMP_PER_SEC * dt;
                if (closed) {
                    written = 0.0;
                    fly.setManualPower(-1.0);
                    fly.setControlModeOverride(ctrl == 3 ? Flywheel.MODE_SEEDED_V2 : ctrl == 2 ? "SEEDED_BAND" : "BANG_BANG");
                    mechanisms.setManualSetpoint(targetSpeed);
                    mechanisms.setSpinRequested(spinOn);
                } else {
                    written = wanted > written ? Math.min(wanted, written + step) : Math.max(wanted, written - step);
                    fly.setManualPower(written);
                    mechanisms.setSpinRequested(true);
                }

                // the setpoint the Mechanisms class compares against: where the wheel last was steady (a rough guess until it is); in the closed-loop modes it is the target
                boolean steady = fly.isInLaunchBand();
                if (!(closed && spinOn && steady && !mechanisms.isSalvoActive())) bandClock.reset();
                if (closed && bandClock.seconds() >= FIRST_WARMUP_SEC) warmed[ctrl] = true;
                double warmNeed = closed && !warmed[ctrl] ? FIRST_WARMUP_SEC : STEADY_WAIT_SEC;
                boolean warm = !closed || bandClock.seconds() >= warmNeed;
                boolean prewarmed = !STUDY || studyClock.seconds() >= STUDY_PREWARM_SEC;
                if (!spinOn) studyClock.reset();   // the study's spin before the first salvo counts from the last spin-up
                if (salvoNo > 0) prewarmed = true;   // only before the first salvo
                warm = warm && prewarmed;
                if (!closed) {
                    if (steady && !mechanisms.isSalvoActive()) latchedSpeed = fly.getFilteredVelocity();
                    mechanisms.setManualSetpoint(latchedSpeed > 0.0 ? latchedSpeed : Math.max(1.0, written * Flywheel.OPEN_LOOP_TOP_SPEED));
                }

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
                if (fire && mapActive) {
                    notice = "the power map run is going: wait for it, or gamepad 2 Back aborts it";
                    noticeClock.reset();
                    fire = false;
                }
                int sensedLoop = 0;
                if (STUDY && mechanisms.counter != null && mechanisms.counter.isValid()) {
                    for (char ch : mechanisms.counter.sensedLetters().toCharArray()) if (ch != '.' && ch != 'A') sensedLoop++;
                }
                boolean fullNow = sensedLoop >= STUDY_ELEMENTS && !mechanisms.isSalvoActive();
                if (!fullNow) {
                    fullClock.reset();
                    if (sensedLoop < STUDY_ELEMENTS && !mechanisms.isSalvoActive()) autoArmed = true;
                }
                double autoLeft = STUDY_AUTO_FIRE_SEC - fullClock.seconds();
                if (STUDY && autoFireOn && autoArmed && fullNow && autoLeft <= 0.0 && !studyFinished && spinOn && !warmWaiting && !fireOutstanding) {
                    fire = true;
                    RunLog.event(String.format(Locale.US, "STUDY AUTO FIRE: %d sensed for %.1f s", sensedLoop, fullClock.seconds()));
                }
                if (fire && STUDY) autoArmed = false;   // one launch per load
                if (fire && STUDY && studyFinished) {
                    fire = false;
                    notice = "the study is DONE: stop the opmode and pull the logs";
                    noticeClock.reset();
                }
                if (fire && STUDY && !warmWaiting) {
                    int sensedNow = 0;
                    if (mechanisms.counter != null && mechanisms.counter.isValid()) {
                        for (char ch : mechanisms.counter.sensedLetters().toCharArray()) if (ch != '.' && ch != 'A') sensedNow++;
                    }
                    if (sensedNow < STUDY_ELEMENTS && !(confirmPending && confirmClock.seconds() < STUDY_CONFIRM_SEC)) {
                        fire = false;
                        confirmPending = true;
                        confirmClock.reset();
                        notice = String.format(Locale.US, "only %d of %d sensed: load %d, or press A again within %.0f s to fire anyway", sensedNow, STUDY_ELEMENTS, STUDY_ELEMENTS, STUDY_CONFIRM_SEC);
                        noticeClock.reset();
                        RunLog.event("STUDY launch held: " + notice);
                    } else {
                        confirmPending = false;
                    }
                }
                if (fire && spinOn && !warm) {
                    // the same warm-up for every mode (2026-12-10): the launch waits until the wheel has been in the band long enough
                    fire = false;
                    if (!warmWaiting) RunLog.event(String.format(Locale.US, "LAUNCH queued for the warm-up: %s, %.1f of %.1f s in the band", ctrlNames[ctrl], bandClock.seconds(), warmNeed));
                    warmWaiting = true;
                } else if (warmWaiting) {
                    if (!spinOn || !closed) warmWaiting = false;
                    else if (warm) {
                        warmWaiting = false;
                        fire = true;
                    }
                }
                if (fire) bandAtFire = closed ? bandClock.seconds() : Double.NaN;
                if (fire) {
                    if (!spinOn) {
                        notice = "the flywheel is off: press X first";
                        noticeClock.reset();
                        RunLog.event("FIRE ignored: the flywheel is off (press X first)");
                    } else {
                        RunLog.event(String.format(Locale.US, "LAUNCH requested: %s at %.1f in, pose (%.1f, %.1f, %.0f deg), set power %.3f written %.3f (%s mode%s), battery %.2f V, wheel %.0f ticks/s, %s, servo %s, lock %s",
                                cell, distance, pose.position.x, pose.position.y, pose.heading.toDegrees(), setPower, ctrl == 0 ? written : fly.getLastPower(), voltsMode ? "VOLTS" : "POWER",
                                ctrl == 0 ? "" : String.format(Locale.US, ", %s target %.0f", ctrlNames[ctrl], targetSpeed), volts, fly.getFilteredVelocity(),
                                steady ? "STEADY" : "NOT steady yet: the launch waits for it", nectar ? "NECTAR" : "POLLEN", lockOn ? String.format(Locale.US, "on err %+.1f deg", lockErr) : "off"));
                        if (parkOn && nectar && !mechanisms.isPusherLocked() && !parkActive) {
                            RunLog.event(String.format(Locale.US, "PARK FORWARD: the arm is %.1f deg past the HOLD; asking for the launch-ready position (%.0f deg) before the nectar launch", mechanisms.pusher != null ? mechanisms.pusher.getAnglePastHoldDeg() : Double.NaN, Pusher.LAUNCH_READY_DEG));
                            mechanisms.requestLaunchReady();
                            parkActive = true;
                            parkWaiting = true;
                            parkClock.reset();
                        } else {
                            mechanisms.requestLaunch();
                        }
                        sinceFire.reset();
                        fireOutstanding = true;
                    }
                }

                // ---- park forward: the launch is requested once the arm is locked at the launch-ready position ----
                if (parkWaiting) {
                    if (mechanisms.isPusherLocked()) {
                        parkWaiting = false;
                        RunLog.event(String.format(Locale.US, "PARK FORWARD: locked at %.1f deg past the HOLD after %.2f s; launching from there", mechanisms.pusher != null ? mechanisms.pusher.getAnglePastHoldDeg() : Double.NaN, parkClock.seconds()));
                        mechanisms.requestLaunch();
                        sinceFire.reset();
                    } else if (parkClock.seconds() > PARK_WAIT_SEC) {
                        parkWaiting = false;
                        notice = "park forward: the arm did not lock in " + PARK_WAIT_SEC + " s, launching from the HOLD";
                        noticeClock.reset();
                        RunLog.event("PARK FORWARD: the pusher lock did not engage in " + PARK_WAIT_SEC + " s (" + mechanisms.getNotice() + "); launching from the HOLD");
                        mechanisms.requestLaunch();
                        sinceFire.reset();
                    }
                }
                if (parkActive && !parkWaiting && (mechanisms.isSalvoActive() || sinceFire.seconds() > 10.0)) parkActive = false;   // the salvo started (the launch-ready request ends by itself), or the launch was dropped

                // ---- the per-salvo, per-element log ----
                boolean salvoNow = mechanisms.isSalvoActive();
                if (salvoNow && !salvoWas) {
                    current = new Shot();
                    current.no = salvoNo + 1;
                    current.kind = nectar ? 'N' : 'P';
                    current.mode = ctrlNames[ctrl];
                    current.target = ctrl == 0 ? Double.NaN : targetSpeed;
                    current.key = ctrl == 0 ? String.format(Locale.US, "%s open %s %.2f", nectar ? "nectar" : "pollen", voltsMode ? "volts" : "power", setPower)
                            : String.format(Locale.US, "%s %s target %.0f%s", nectar ? "nectar" : "pollen", ctrlNames[ctrl].toLowerCase(Locale.US), targetSpeed, ctrl >= 2 ? (boostOn ? " boost" : " noboost") : "");
                    if (mechanisms.pusher != null && mechanisms.pusher.getAnglePastHoldDeg() > 60.0) current.key += " parked";
                    if (pushStudy) {
                        current.pushPower = Pusher.SWEEP_POWER;
                        current.key += String.format(Locale.US, " push %.2f", Pusher.SWEEP_POWER);
                    }   // the salvo started from the launch-ready position, not the HOLD
                    current.setPower = setPower;
                    current.writtenPower = ctrl == 0 ? written : fly.getLastPower();
                    current.volts = volts;
                    current.speedBefore = fly.getFilteredVelocity();
                    current.amps = fly.getCurrentAmps();
                    current.distance = distance;
                    current.lockErr = lockErr;
                    current.headStart = pose.heading.toDegrees();
                    current.bandSec = bandAtFire;
                    current.clock.reset();
                    if (ctrl != 0) {
                        current.tableSpeed = grid.hasValues() ? grid.tableSpeed : LaunchMap.velocityFor(distance);
                        current.v2Speed = grid.hasValues() ? grid.v2Speed : LaunchLaw.v2MapSpeed(current.tableSpeed, LaunchLaw.TUNED_BANG);
                        current.seed = SEED_FROM_MAP ? seedSpeed : Double.NaN;
                        current.nectarAdd = nectar ? mechanisms.nectarDeltaAt(distance) : 0.0;
                        current.trimSpeed = SEED_FROM_MAP ? modeTrim[ctrl] : 0.0;
                        current.expected = ctrl == 1 ? LaunchLaw.bangToTrue(targetSpeed)
                                : ctrl == 2 ? Math.ceil(targetSpeed / LaunchLaw.BANG_STEP) * LaunchLaw.BANG_STEP - LaunchLaw.BANG_STEP + SEEDED_ABOVE_STEP
                                : targetSpeed;
                    }
                    int sensed = 0;
                    if (mechanisms.counter != null && mechanisms.counter.isValid()) {
                        for (char ch : mechanisms.counter.sensedLetters().toCharArray()) if (ch != '.' && ch != 'A') sensed++;   // the letters the sensors read: P, N, O (other) or ? are elements
                    }
                    boolean counted = sensed > 0;
                    current.n = Math.max(1, Math.min(MAX_ELEMENTS, counted ? sensed : ASSUME_ELEMENTS));
                    current.holdBaseTicks = mechanisms.pusher == null ? 0.0 : mechanisms.pusher.getUnwrappedTicks() - mechanisms.pusher.getAnglePastHoldDeg() * Pusher.TICKS_PER_REV / 360.0;
                    StringBuilder letters = new StringBuilder();
                    for (int k = 0; k < current.n; k++) letters.append(current.kind);
                    List<FlywheelPosition.Element> order = MixedSalvo.fromLetters(letters.toString());
                    for (int k = 0; k < current.n; k++) current.exit[k] = MixedSalvo.predictedExitDeg(order, k);
                    if (ctrl == 3 && boostOn) {
                        boolean[] nec = new boolean[current.n];
                        java.util.Arrays.fill(nec, current.kind == 'N');
                        pulser.begin(Arrays.copyOf(current.exit, current.n), nec, null);
                    }
                    RunLog.event(String.format(Locale.US, "SALVO %d started: %d %s element(s) (%s), predicted exits %s", current.no, current.n, current.kind == 'N' ? "nectar" : "pollen",
                            counted ? "the sensors" : "ASSUMED, the sensors read none", Arrays.toString(Arrays.copyOf(current.exit, current.n))));
                }
                if (salvoNow && current != null && mechanisms.pusher != null) {
                    double angle = (mechanisms.pusher.getUnwrappedTicks() - current.holdBaseTicks) * 360.0 / Pusher.TICKS_PER_REV;   // degrees past the HOLD the salvo started from, not wrapped
                    for (int k = 0; k < current.n; k++) {
                        double e = current.exit[k];
                        if (!current.preSet[k] && angle >= e - PRE_DEG) {
                            current.preSet[k] = true;
                            current.pre[k] = fly.getFilteredVelocity();
                            current.low[k] = fly.getVelocity();
                        }
                        if (Double.isNaN(current.exitMs[k]) && angle >= e) {
                            current.exitMs[k] = current.clock.milliseconds();
                            current.exitArmDps[k] = mechanisms.pusher.getVelocityTicksPerSec() * 360.0 / Pusher.TICKS_PER_REV;
                        }
                        if (current.preSet[k] && angle <= e + POST_DEG) {
                            current.low[k] = Math.min(current.low[k], fly.getVelocity());
                        }
                    }
                }
                boolean boostNow = false;
                if (salvoNow && current != null && mechanisms.pusher != null && ctrl == 2 && boostOn) {
                    double angle = (mechanisms.pusher.getUnwrappedTicks() - current.holdBaseTicks) * 360.0 / Pusher.TICKS_PER_REV;
                    for (int k = 0; k < current.n; k++) {
                        if (angle >= current.exit[k] - (current.kind == 'N' ? BOOST_PRE_NECTAR_DEG : BOOST_PRE_POLLEN_DEG) && angle <= current.exit[k] + (current.kind == 'N' ? BOOST_POST_NECTAR_DEG : BOOST_POST_POLLEN_DEG)) boostNow = true;
                    }
                }
                fly.setBoostMargin(nectar ? BOOST_MARGIN_NECTAR : BOOST_MARGIN_POLLEN);
                fly.setBoost(boostNow);
                if (pulser.isActive()) {
                    if (salvoNow && current != null && mechanisms.pusher != null && ctrl == 3) {
                        pulser.update((mechanisms.pusher.getUnwrappedTicks() - current.holdBaseTicks) * 360.0 / Pusher.TICKS_PER_REV);
                    } else {
                        pulser.end();
                        pulseText = " | PULSES " + pulser.summary() + String.format(Locale.US, " | V2 trim %+.3f, averaged error %+.1f", fly.getV2Trim(), fly.getV2AvgError());
                    }
                }
                if (!salvoNow && salvoWas && current != null) {
                    salvoNo++;
                    current.headEnd = pose.heading.toDegrees();
                    double[] v = current.values();
                    shots.add(current);
                    RunLog.event(String.format(Locale.US, "SHOT %d: %s | %d element(s) | %.1f in from the cell, lock %s | set power %.3f, written %.3f, battery %.2f V, flywheel %.1f A | wheel at the start %.0f | per element (speed met / dip): %s | speed met: mean %.0f, spread (st dev) %.0f, range %.0f, last less first %+.0f | mode %s%s",
                            current.no, current.key, current.n, current.distance, Double.isNaN(current.lockErr) ? "off" : String.format(Locale.US, "%+.1f deg", current.lockErr), current.setPower, current.writtenPower,
                            current.volts, current.amps, current.speedBefore, elementsText(current), mean(v), stdev(v), range(v), v.length > 1 ? v[v.length - 1] - v[0] : 0.0,
                            current.mode, Double.isNaN(current.target) ? "" : String.format(Locale.US, ", target %.0f, mean met minus target %+.0f, trim %+.3f", current.target, mean(v) - current.target, ctrl == 3 ? fly.getV2Trim() : fly.getTrim())) + pulseText
                            + seedText(current) + armText(current));
                    pulseText = "";
                    if (STUDY && !studyFinished) {
                        int measured = 0;
                        for (int k = 0; k < current.n; k++) if (current.preSet[k]) measured++;
                        boolean fault = mechanisms.pusher != null && mechanisms.pusher.isStalled();
                        boolean complete = current.n >= STUDY_ELEMENTS && measured >= STUDY_ELEMENTS && !fault;
                        if (complete) studyDone[studyIdx]++;
                        int total = 0, need = studyOrder.length * STUDY_SALVOS_PER_MODE;
                        for (int d : studyDone) total += d;
                        if (total >= need) {
                            studyFinished = true;
                        } else if (complete && pushStudy) {
                            pushPos = Math.min(pushPos + 1, pushSeq.length - 1);
                            studyIdx = pushSeq[pushPos];
                            Pusher.SWEEP_POWER = pushPowers[studyIdx];   // between salvos only: the salvo has ended
                            Pusher.APPROACH_POWER = pushPowers[studyIdx];
                            bandClock.reset();
                        } else if (complete) {
                            int next = studyIdx;
                            for (int i = 1; i <= studyOrder.length; i++) {
                                int j = (studyIdx + i) % studyOrder.length;
                                if (studyDone[j] < STUDY_SALVOS_PER_MODE) {
                                    next = j;
                                    break;
                                }
                            }
                            studyIdx = next;
                            ctrl = studyOrder[studyIdx];
                            bandClock.reset();
                        }
                        RunLog.event(String.format(Locale.US, "STUDY salvo %d %s (%d of %d elements measured%s); %d of %d done; %s", current.no, complete ? "COUNTED" : "NOT counted, repeated in the same mode",
                                measured, current.n, fault ? ", pusher fault" : "", total, need, studyFinished ? "the study is DONE" : "next " + ctrlNames[ctrl] + (pushStudy ? String.format(Locale.US, ", pusher power %.2f", Pusher.SWEEP_POWER) : "")));
                        if (!complete) {
                            notice = "last salvo incomplete: repeat it in " + ctrlNames[ctrl] + (pushStudy ? String.format(Locale.US, " at pusher power %.2f", Pusher.SWEEP_POWER) : "");
                            noticeClock.reset();
                        }
                    }
                    current = null;
                    bandAtFire = Double.NaN;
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
                logPower[1] = closed ? fly.getLastPower() : written;
                logMode[0] = ctrl == 0 ? (voltsMode ? "OPEN_VOLTS" : "OPEN_POWER") : ctrlNames[ctrl];
                logVolts[0] = volts;

                if (!parkActive) mechanisms.setPusherLockWanted(false);   // (park forward holds the launch-ready request open until the salvo starts) the target lock only aims the robot here: the pusher does NOT park forward (23:21 run: it re-parked at 152 deg after the first salvo, the lock still on, and the intake could not load)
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
                if (mapActive) why.add("the POWER MAP run is going");
                if (!spinOn && !mapActive) why.add("the flywheel is OFF (X spins it up)");
                else if (closed && !steady) why.add(String.format(Locale.US, "the wheel is outside the launch band (%.0f of target %.0f ticks/s)", fly.getFilteredVelocity(), targetSpeed));
                else if (!closed && Math.abs(written - wanted) > 0.001) why.add(String.format(Locale.US, "the power is still ramping (%.2f of %.2f)", written, wanted));
                else if (!closed && !steady) why.add(String.format(Locale.US, "the wheel is settling (%.1f of %.1f s since the power changed, speed %.0f, needs 200)", fly.getSteadySeconds(), Flywheel.MANUAL_STEADY_SEC, fly.getFilteredVelocity()));
                if (STUDY && spinOn && !prewarmed) why.add(String.format(Locale.US, "the first spin (%.0f of %.0f s)", studyClock.seconds(), STUDY_PREWARM_SEC));
                if (closed && spinOn && steady && !warm && prewarmed) why.add(String.format(Locale.US, "%s %s (%.1f of %.1f s in the band)", ctrlNames[ctrl], warmed[ctrl] ? "settling" : "FIRST WARM-UP", bandClock.seconds(), warmNeed));
                if (launchWaiting) why.add("waiting for the target lock to be ALIGNED");
                if (parkWaiting) why.add(String.format(Locale.US, "parking the arm at the launch-ready position (%.1f of %.1f s)", parkClock.seconds(), PARK_WAIT_SEC));
                if (servoOk && !servo.isSettled()) why.add("the flywheel servo is still moving");
                if (mechanisms.pusher != null && mechanisms.pusher.isStalled()) why.add("the PUSHER is FAULTED (Back clears it)");
                else if (mechanisms.pusher != null && !mechanisms.pusher.isStopped() && !salvoNow) why.add("the pusher is still moving");
                String status = salvoNow ? "SALVO RUNNING"
                        : warmWaiting ? "LAUNCH QUEUED until the warm-up is done: " + String.join("; ", why)
                        : fireOutstanding && sinceFire.seconds() < 6.0 ? (why.isEmpty() ? "LAUNCH QUEUED, starting" : "LAUNCH QUEUED, held: " + String.join("; ", why))
                        : why.isEmpty() ? "READY: A fires" : "NOT READY: " + String.join("; ", why);
                if (STUDY) {
                    int total = 0;
                    for (int d : studyDone) total += d;
                    telemetry.addLine(studyFinished ? "STUDY DONE: stop the opmode, stop the video, pull the logs"
                            : pushStudy ? String.format(Locale.US, ">>> PUSHER %.2f <<<   %s %s salvo %d of %d at this power, %d of %d in all", Pusher.SWEEP_POWER, ctrlNames[ctrl], nectar ? "NECTAR" : "POLLEN",
                            studyDone[studyIdx] + 1, STUDY_SALVOS_PER_MODE, total + 1, studyOrder.length * STUDY_SALVOS_PER_MODE)
                            : String.format(Locale.US, ">>> MODE CARD: %s <<<   %s salvo %d of %d in this mode, %d of %d in all", ctrlNames[ctrl], nectar ? "NECTAR" : "POLLEN",
                            studyDone[studyIdx] + 1, STUDY_SALVOS_PER_MODE, total + 1, studyOrder.length * STUDY_SALVOS_PER_MODE));
                    if (!studyFinished) telemetry.addLine(!autoFireOn ? "AUTO FIRE PAUSED (B resumes; A fires by hand)"
                            : !autoArmed ? "AUTO FIRE: launched; re-arms when the track is reloaded"
                            : fullNow ? String.format(Locale.US, "AUTO FIRE in %.1f s: HANDS CLEAR (B pauses)", Math.max(0.0, autoLeft))
                            : String.format(Locale.US, "AUTO FIRE: waiting for %d loaded (%d sensed)", STUDY_ELEMENTS, sensedLoop));
                }
                telemetry.addData("STATUS", status);
                if (!lastMechNotice.isEmpty() && mechNoticeClock.seconds() < 12.0) telemetry.addData("LAST PROBLEM (" + (int) mechNoticeClock.seconds() + " s ago)", lastMechNotice);

                double mapSpeed = grid.hasValues() ? grid.speed : LaunchMap.velocityFor(distance);
                telemetry.addData("Cell (from the pose)", "%s, %.1f in   pose %.1f / %.1f / %.0f deg", cell, distance, pose.position.x, pose.position.y, pose.heading.toDegrees());
                telemetry.addData("Saved launch speed / aim here (reference)", "%.0f ticks/s%s", mapSpeed, grid.hasValues() ? String.format(Locale.US, ", grid aim %+.1f deg from the bearing", grid.residualDeg) : " (1-D map, no grid data)");
                telemetry.addData("Target lock", lockOn ? String.format(Locale.US, "ON, error %+.1f deg%s", lockErr, targetLock.isAligned() ? "  ALIGNED" : "") : "off");
                telemetry.addData("CONTROL MODE (Y)", "%s", ctrl == 0 ? "OPEN LOOP: the power you set, no speed control" : ctrl == 1 ? "BANG-BANG (the tuner's and autos') to the target speed" : ctrl == 3 ? "SEEDED V2 to the target speed" + (boostOn ? ", element PULSES on" : ", pulses off") : "SEEDED BAND (the TeleOp's) to the target speed" + (boostOn ? ", element boost ON" : ", element boost off"));
                if (ctrl == 0) {
                    telemetry.addData("SET POWER", "%.2f   (%s mode%s)   written %.3f   battery %.2f V   servo %s", setPower, voltsMode ? "VOLTS" : "POWER", voltsMode ? String.format(Locale.US, ", at %.0f V", REFERENCE_VOLTS) : "", written, volts, nectar ? "NECTAR" : "POLLEN");
                } else {
                    if (SEED_FROM_MAP) telemetry.addData("TARGET = MAP + TRIM", "%.0f = %.0f (%s%s) %+.0f (D-pad, this mode's own)", targetSpeed, seedSpeed, ctrl == 3 ? "map converted for V2" : "map as tuned",
                            nectar ? String.format(Locale.US, " + nectar %.0f", mechanisms.nectarDeltaAt(distance)) : "", modeTrim[ctrl]);
                    telemetry.addData("TARGET SPEED", "%.0f ticks/s   command %.2f%s   battery %.2f V   servo %s", targetSpeed, fly.getLastPower(),
                            ctrl == 2 ? String.format(Locale.US, " (seed %.2f, trim %+.3f)", fly.getSeedPower(), fly.getTrim()) : ctrl == 3 ? String.format(Locale.US, " (seed %.2f, trim %+.3f, averaged error %+.0f)", fly.getSeedPower(), fly.getV2Trim(), fly.getV2AvgError()) : "", volts, nectar ? "NECTAR" : "POLLEN");
                }
                if (mapActive) telemetry.addData("POWER MAP", "point %d of %d: power %.2f, %s (gamepad 2 Back aborts)", mapStep + 1, (int) Math.round((MAP_END - MAP_START) / MAP_STEP) + 1, mapPower, mapPhase == 0 ? "ramping" : mapPhase == 1 ? "settling" : "measuring");
                else if (!mapText.isEmpty()) telemetry.addData("POWER MAP result", mapText);
                telemetry.addData("Flywheel", "%s   %.0f ticks/s (filtered %.0f)   %s   %.1f A", spinOn ? "SPINNING" : "OFF", fly.getVelocity(), fly.getFilteredVelocity(),
                        closed ? (steady ? "IN THE BAND" : "outside the band") : steady ? "STEADY" : String.format(Locale.US, "settling (%.1f of %.1f s since the power changed)", fly.getSteadySeconds(), Flywheel.MANUAL_STEADY_SEC), fly.getCurrentAmps());
                if (launchWaiting) telemetry.addData("Launch", "QUEUED until ALIGNED (%.1f s left)", Math.max(0.0, LAUNCH_ALIGN_WAIT_SEC - launchAlignClock.seconds()));
                telemetry.addData("PARK FORWARD (GP2 LB)", parkOn ? "ON: a nectar launch first parks the arm at the launch-ready position" : "off: every launch starts from the HOLD");
                telemetry.addData("Salvos", "%d", salvoNo);
                if (!notice.isEmpty() && noticeClock.seconds() < 3.0) telemetry.addLine("NOTICE: " + notice);
                int from = Math.max(0, shots.size() - 4);
                for (int i = from; i < shots.size(); i++) {
                    Shot s = shots.get(i);
                    double[] v = s.values();
                    telemetry.addLine(String.format(Locale.US, "#%d %s: %s | spread %.0f", s.no, s.key, elementsText(s), stdev(v)));
                }
                mechanisms.log(telemetry);
                telemetry.addLine("GP1: stick drive (field), LT precision, RB lock, A fire, LB outtake, Back fault/reseed | either pad: D-pad up/down coarse, right/left fine (power in OPEN, the mode's trim on the map's target in the closed modes), Y mode OPEN/BANG/SEEDED/V2, RT boost/pulses on/off, X spin/stop, B pollen/nectar | GP2 A fire, GP2 RB power/volts, GP2 LB park forward, GP2 Back power map");
                telemetry.update();
            }
        } finally {
            Pusher.SWEEP_POWER = savedSweep;   // the pusher speed study changed the static powers: never leave them for the next opmode
            Pusher.APPROACH_POWER = savedApproach;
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
        if (pulser.isActive()) pulser.end();
        fly.setControlModeOverride(null);
        fly.setBoost(false);
        fly.setBoostMargin(Double.NaN);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }
}
