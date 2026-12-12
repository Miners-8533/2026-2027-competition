package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MixedSalvo;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * FLYWHEEL CHARACTERIZATION (2026-12-09, user; built, NOT run): measures the flywheel itself, then the energy each element takes out of it, for a model-based controller
 * (feedforward with battery compensation + a slow PI + an energy pulse per element). The PC fit is tools/logs/fly_char.py.
 *
 * FAST AND LIGHT: the opmode drives the flywheel motor ITSELF (no Flywheel class, no speed control, no drive, no colour sensors, little telemetry). Every loop it reads the
 * flywheel's encoder COUNT with the time of that read (the midpoint of the call, in RunLog seconds), the battery and (CURRENT_EVERY_LOOP) the motor current, and writes one
 * sample row (burst). The speed is worked out on the PC from the counts and their own read times, so it is not limited to the hub's 20 ticks/s velocity steps.
 *
 * PART 1, THE WHEEL (gamepad 1 A; the track empty, the arm at the HOLD; B aborts). Three stages in a row, about 1.5 to 2 minutes:
 *   MAP     the drive volts (power x battery) step through MAP_VOLTS; at each the wheel settles (the speed changes less than STEADY_DELTA over 1 s, at least MAP_MIN_SETTLE_SEC,
 *           at most MAP_MAX_SETTLE_SEC), then MAP_MEASURE_SEC is averaged. Each step up is also a step response (the time constant).
 *   SQUARE  around SQUARE_CENTER_SPEED: the drive volts alternate +-SQUARE_STEP_VOLTS every SQUARE_HALF_SEC for SQUARE_CYCLES cycles (the time constant where we launch).
 *   COAST   from COAST_FROM_VOLTS, power 0 (FLOAT) for COAST_SEC or until the wheel is below 100 ticks/s (friction with no drive).
 * At the end a CHAR FIT line gives the steady map's line (speed = kV x (volts - dead)); the element shots use it in this run.
 *
 * PART 2, THE ELEMENTS (pollen first, then nectar). X: the kind (the flywheel servo moves to it). D-pad left / right: the speed level (ELEMENT_SPEEDS). D-pad up / down: how many
 * elements are loaded (1 to 4; logged as the truth of the shot). Right trigger (hold): intake in with the feed wheel; left trigger (hold): out. Y: a SHOT:
 *   the intake stops, the wheel goes to the level's drive volts (battery compensated) and waits until steady (ELEMENT_MIN_STEADY_SEC to ELEMENT_MAX_WAIT_SEC); a NECTAR load first
 *   moves the arm to its launch-ready angle (a nectar swept from the HOLD jams). Then the POWER IS FROZEN (no compensation at all, so every change of speed is the elements' and the
 *   battery's, both logged), the arm makes one salvo sweep, and RECORD_AFTER_SEC more is recorded at the frozen power. A CHAR SHOT line summarises it (speed before, lowest, after).
 *   The wheel then stays at the level's volts for the next shot; B stops it.
 * One element per shot gives the cleanest number; 2 to 4 give more data per load (the PC splits the steps). Aim the robot at a net or an open field: the elements really fly.
 * A speed that falls below JAM_FRACTION of the speed before the shot cuts the wheel's power and stops the arm (CHAR JAM line).
 *
 * AUTO SHOTS (2026-12-09, user: "Auto fire is fine"; AUTO_SHOTS, needs CS1 to CS4): Y starts them (after part 1). The intake runs until the track sensors hold the wanted number (D-pad up / down),
 * unchanged for TrackLoad.STEADY_SEC, then the shot fires with NO button; the KIND comes from the sensors (all pollen or all nectar; a mixed or unclear load holds it: push it out with the left trigger),
 * and (AUTO_LEVELS) the speed level moves on after every shot, so every level gets as many shots. The person only feeds elements. B stops it. KEEP CLEAR OF THE LAUNCHER while it runs.
 * Without the track sensors (or AUTO_SHOTS false) Y is one shot as typed (X kind, D-pad count and level).
 *
 * Gamepad 1 only (never Start, no stick buttons): A part 1, B abort / auto off / wheel off, X kind (by hand), Y auto shots (or one shot), D-pad level and count, triggers intake.
 * Log: kind BRINGUP, "Flywheel Characterization"; rows t_rd, ticks, power, bat_v, fly_amps, arm_ticks, salvo_deg, phase, step, shot, kind, n, rd_ms (how long the encoder read took: the
 * uncertainty of t_rd), hub_v (the hub's own velocity, HUB_VELOCITY_EVERY_LOOP: one more read, to check the count-based speed against it); TR and TRACK LOAD lines (the track sensors,
 * not read in part 1 or, with TRACK_IN_SHOT false, during a shot).
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Flywheel Characterization", group = "Bring-up")
public class FlywheelCharacterization extends LinearOpMode {

    /** Part 1 MAP: the drive volts, in order (a step the battery cannot give, power above MAX_POWER, is skipped and logged). */
    public static String MAP_VOLTS = "3,4,5,6,7,8,9,10,11";
    public static double MAP_MIN_SETTLE_SEC = 2.5, MAP_MAX_SETTLE_SEC = 8.0, MAP_MEASURE_SEC = 1.0;
    /** Steady: the speed (over SPEED_WINDOW_SEC) differs from 1 s earlier by less than this, ticks/s. */
    public static double STEADY_DELTA = 12.0;
    public static double SPEED_WINDOW_SEC = 0.10;
    public static double MAX_POWER = 0.98;
    /** Part 1 SQUARE. */
    public static double SQUARE_CENTER_SPEED = 1400.0, SQUARE_STEP_VOLTS = 1.0, SQUARE_HALF_SEC = 1.5;
    public static int SQUARE_CYCLES = 4;
    /** Part 1 COAST. */
    public static double COAST_FROM_VOLTS = 10.0, COAST_SEC = 8.0;
    /** Part 2: the speed levels (ticks/s) and the waits. */
    public static String ELEMENT_SPEEDS = "1200,1400,1600,1800";
    public static double ELEMENT_MIN_STEADY_SEC = 3.0, ELEMENT_MAX_WAIT_SEC = 10.0, RECORD_AFTER_SEC = 1.5;
    public static double JAM_FRACTION = 0.6;
    /**
     * LIGHT LOOP (2026-12-09, after the first run's loops of 21 to 24 ms, user): the current and the hub velocity are no longer read every loop (the hub velocity agreed with the count-based
     * speed), the battery is read every BATTERY_MS, and the power is written only when it changes. Each read or write is about 2.6 ms.
     */
    public static boolean CURRENT_EVERY_LOOP = false;
    public static double BATTERY_MS = 50.0;
    /** Sample rows while idle (ms); every loop while a part runs. */
    public static long IDLE_SAMPLE_MS = 50;
    public static double TELEMETRY_SEC = 0.2;
    /** The hub's own velocity every loop (column hub_v): one more hub command a loop. */
    public static boolean HUB_VELOCITY_EVERY_LOOP = false;
    /** AUTO SHOTS (the class note) and the levels moving on after each shot. */
    public static boolean AUTO_SHOTS = true, AUTO_LEVELS = true;
    /**
     * The track sensors during a shot: false (default) = not read from the freeze to the end of the shot, so the wheel's samples stay dense (a CS4 burst read is about 7 ms); the shot's load is
     * then the sensors' letters that stood before it. true = read as in a salvo (CS4 every loop), for the CS4 sweep check.
     */
    public static boolean TRACK_IN_SHOT = false;
    /** AUTO_START (2026-12-09, user: "the test can also just start right away"): part 1 starts at Start (the track must be EMPTY), and the auto shots start when it ends. No A or Y needed. */
    public static boolean AUTO_START = true;

    private enum Phase { IDLE, MAP, SQUARE, COAST, SHOT_SPIN, SHOT_READY, SHOT_SWEEP, SHOT_AFTER }

    private DcMotorEx motor;
    private VoltageSensor battery;
    private Pusher pusher;
    private FlywheelPosition position;
    private Intake intake;
    private FeedWheel feedWheel;

    // the newest reads
    private int ticks;
    private double readT, batV = 12.0, amps = Double.NaN, power = 0.0, readMs = 0.0, hubV = Double.NaN;
    private TrackLoad track;
    private double lastWritten = Double.NaN;
    private final ElapsedTime batteryClock = new ElapsedTime();
    private boolean autoOn = false, holdWarned = false;
    private String shotLetters = "";
    // speed from the counts: a ring of (time, count)
    private final double[] ringT = new double[512];
    private final int[] ringC = new int[512];
    private int ringN = 0, ringHead = 0;

    private Phase phase = Phase.IDLE;
    private int step = 0, shotNo = 0, loaded = 1, want = 1, levelIndex = 1;   // loaded: the shot's count (sensed in auto); want: the count auto shots wait for (D-pad)
    private FlywheelPosition.Element kind = FlywheelPosition.Element.POLLEN;
    private double driveVolts = 0.0;
    private boolean freeze = false;
    private final ElapsedTime phaseClock = new ElapsedTime();
    private double fitKv = Flywheel.SEED_TICKS_PER_VOLT, fitDead = Flywheel.SEED_DEAD_VOLTS;
    private boolean fitFromRun = false;
    private final List<double[]> mapPoints = new ArrayList<>();   // {volts, speed}
    private double steadySince = Double.NaN, measureSum = 0.0, ampSum = 0.0;
    private int measureN = 0;
    private double shotBefore, shotLowest, shotPower;
    private String status = "idle";

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Flywheel Characterization", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (motor != null) motor.setPower(0.0);
            RunLog.close();
        }
    }

    private void run() {
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        motor = hardwareMap.get(DcMotorEx.class, "fly_motor_enc");
        motor.setDirection(profile.flywheelDirection);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        pusher = new Pusher(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);   // the arm must rest at the HOLD at init
        pusher.setAutoCorrect(false);
        position = FlywheelPosition.tryCreate(hardwareMap);
        intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        feedWheel = FeedWheel.tryCreate(hardwareMap);
        track = TrackLoad.tryCreate(hardwareMap);
        double[] levels = parse(ELEMENT_SPEEDS);
        levelIndex = Math.min(levelIndex, levels.length - 1);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("FLYWHEEL CHARACTERIZATION. The arm must rest at the HOLD now (its zero is taken at init). " + (AUTO_START ? "The TRACK MUST BE EMPTY: part 1 starts at Start, then auto shots. " : "") + "Aim at a net: elements fly in part 2.");
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated" : "NOT CALIBRATED (TICKS_PER_REV)");
            telemetry.addData("Flywheel servo", position != null && position.isConfigured() ? "present" : "MISSING: part 2 cannot run");
            telemetry.addData("Battery", battery == null ? "NO voltage sensor" : String.format(Locale.US, "%.2f V", battery.getVoltage()));
            telemetry.addData("Track sensors", track != null ? (AUTO_SHOTS ? "present: Y starts AUTO SHOTS (KEEP CLEAR of the launcher)" : "present (auto shots off)") : "MISSING: shots by hand, the count typed");
            telemetry.addLine("After Start: A = part 1 (the wheel, track EMPTY), Y = " + (AUTO_SHOTS && track != null ? "auto shots" : "a shot") + " (part 2), B = abort / auto off / wheel off.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        RunLog.started();
        RunLog.setSampler("t_rd,ticks,power,bat_v,fly_amps,arm_ticks,salvo_deg,phase,step,shot,kind,n,rd_ms,hub_v", IDLE_SAMPLE_MS, () -> String.format(Locale.US,
                "%.4f,%d,%.4f,%.3f,%s,%.1f,%s,%s,%d,%d,%c,%d,%.2f,%s", readT, ticks, power, batV, Double.isNaN(amps) ? "" : String.format(Locale.US, "%.2f", amps),
                pusher.getUnwrappedTicks(), Double.isNaN(pusher.getSalvoProgressDeg()) ? "" : String.format(Locale.US, "%.1f", pusher.getSalvoProgressDeg()),
                phase, step, shotNo, kind == FlywheelPosition.Element.NECTAR ? 'N' : 'P', loaded, readMs, Double.isNaN(hubV) ? "" : String.format(Locale.US, "%.0f", hubV)));
        RunLog.event(String.format(Locale.US, "CHAR SETUP: MAP_VOLTS %s, settle %.1f..%.1f s, measure %.1f s, steady %.0f ticks/s per s; SQUARE %.0f ticks/s +-%.1f V, %.1f s, %d cycles; COAST from %.1f V, %.1f s; "
                        + "ELEMENT_SPEEDS %s, steady %.1f..%.1f s, after %.1f s; current every loop %s; seed map kV %.1f dead %.2f V (used until part 1 fits its own); flywheel ENCODER_SIGN %.0f",
                MAP_VOLTS, MAP_MIN_SETTLE_SEC, MAP_MAX_SETTLE_SEC, MAP_MEASURE_SEC, STEADY_DELTA, SQUARE_CENTER_SPEED, SQUARE_STEP_VOLTS, SQUARE_HALF_SEC, SQUARE_CYCLES, COAST_FROM_VOLTS, COAST_SEC,
                ELEMENT_SPEEDS, ELEMENT_MIN_STEADY_SEC, ELEMENT_MAX_WAIT_SEC, RECORD_AFTER_SEC, CURRENT_EVERY_LOOP, fitKv, fitDead, Flywheel.ENCODER_SIGN));
        RunLog.event(String.format(Locale.US, "CHAR AUTO: auto shots %s, levels move on after each shot %s, track sensors in a shot %s, hub velocity every loop %s",
                AUTO_SHOTS && track != null ? "available (Y starts them)" : AUTO_SHOTS ? "NOT available: no track sensors" : "off", AUTO_LEVELS, TRACK_IN_SHOT, HUB_VELOCITY_EVERY_LOOP));
        if (track != null) track.logSetup();
        if (position != null && position.isConfigured()) position.set(kind);
        ElapsedTime telemetryClock = new ElapsedTime();
        double[] mapVolts = parse(MAP_VOLTS);
        if (AUTO_START) {
            RunLog.event("CHAR AUTO START: part 1 now, then the auto shots" + (AUTO_SHOTS && track != null ? "" : " (NOT available: shots by Y)"));
            startMapStep(mapVolts);
        }

        while (opModeIsActive()) {
            readAll();
            pusher.setBatteryVolts(batV);
            pusher.update();
            boolean busy = phase != Phase.IDLE;
            RunLog.setBurst(busy);
            boolean part1 = phase == Phase.MAP || phase == Phase.SQUARE || phase == Phase.COAST;
            boolean inShot = phase == Phase.SHOT_SWEEP || phase == Phase.SHOT_AFTER || (phase == Phase.SHOT_SPIN && freeze);
            if (track != null && !part1 && (TRACK_IN_SHOT || !inShot)) track.update(pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN, phase == Phase.SHOT_SWEEP);

            // ---- buttons ----
            if (gamepad1.bWasPressed()) {
                if (busy) RunLog.event("CHAR ABORT in " + phase + " step " + step);
                if (phase == Phase.SHOT_SWEEP || phase == Phase.SHOT_READY) pusher.stopNow();
                if (!busy && autoOn) {
                    autoOn = false;
                    RunLog.event("CHAR AUTO OFF (B); the wheel keeps its volts (B again: off)");
                    status = "auto off";
                } else {
                    phase = Phase.IDLE;
                    driveVolts = 0.0;
                    freeze = false;
                    status = "aborted / wheel off";
                }
            }
            if (!busy && autoOn && gamepad1.aWasPressed()) RunLog.event("CHAR PART 1 refused: auto shots are on (B stops them; empty the track first)");
            else if (!busy && gamepad1.aWasPressed()) {
                mapPoints.clear();
                step = 0;
                startMapStep(mapVolts);
            }
            if (!busy && gamepad1.xWasPressed()) {
                kind = kind == FlywheelPosition.Element.POLLEN ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN;
                if (position != null && position.isConfigured()) position.set(kind);
                RunLog.event("CHAR KIND " + kind);
            }
            if (!busy && gamepad1.dpadRightWasPressed()) levelIndex = Math.min(levels.length - 1, levelIndex + 1);
            if (!busy && gamepad1.dpadLeftWasPressed()) levelIndex = Math.max(0, levelIndex - 1);
            if (!busy && gamepad1.dpadUpWasPressed()) loaded = want = Math.min(4, want + 1);
            if (!busy && gamepad1.dpadDownWasPressed()) loaded = want = Math.max(1, want - 1);
            boolean fireNow = false;
            if (!busy && gamepad1.yWasPressed()) {
                if (AUTO_SHOTS && track != null) {
                    autoOn = !autoOn;
                    RunLog.event("CHAR AUTO " + (autoOn ? "ON (Y): the intake runs to " + want + ", the shot fires by itself" : "OFF (Y)"));
                } else {
                    fireNow = true;
                }
            }
            boolean manualIn = gamepad1.right_trigger > 0.3, manualOut = gamepad1.left_trigger > 0.3, autoIn = false;
            if (!busy && autoOn && track != null && !manualIn && !manualOut) {
                boolean single = want == 1;   // ONE element: decided by its kind alone (TrackLoad.kind), not by the letters, which change as it slides
                char k = track.kind();
                if (single ? (k == 'M' || (k == '?' && track.kindSteadySec() >= 3.0)) : (track.count() > 0 && !track.pollenOnly() && !track.nectarOnly())) {
                    if (!holdWarned) RunLog.event("CHAR AUTO HELD: the track reads " + track.letters() + " (slots " + track.slots() + "): one kind per shot; push it out (left trigger)");
                    holdWarned = true;
                } else {
                    holdWarned = false;
                    autoIn = single ? k == '-' : track.count() < want;   // one element: the intake stops as soon as anything is seen
                    if (single ? ((k == 'P' || k == 'N') && track.kindSteadySec() >= TrackLoad.STEADY_SEC) : track.readyToFire(want, 0.0)) {
                        FlywheelPosition.Element sensed = (single ? k == 'N' : track.nectarOnly()) ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN;
                        if (sensed != kind) {
                            kind = sensed;
                            if (position != null && position.isConfigured()) position.set(kind);
                            RunLog.event("CHAR KIND " + kind + " (from the track sensors)");
                        }
                        fireNow = true;
                    }
                }
            }
            if (fireNow) {
                shotLetters = track == null ? "none" : track.letters().isEmpty() ? "-" : track.letters();
                int sensedN = track != null && track.isValid() ? track.count() : 0;
                if (position == null || !position.isConfigured() || !pusher.isCalibrated()) {
                    RunLog.event("CHAR SHOT refused: the flywheel servo or the pusher is not ready");
                    autoOn = false;
                } else {
                    loaded = autoOn && sensedN > 0 && want > 1 ? Math.min(4, sensedN) : want;   // one element: always 1 (a lone nectar reads on two sensors)
                    shotNo++;
                    driveVolts = voltsFor(levels[levelIndex]);
                    phase = Phase.SHOT_SPIN;
                    phaseClock.reset();
                    steadySince = Double.NaN;
                    status = String.format(Locale.US, "shot %d: spinning to %.0f", shotNo, levels[levelIndex]);
                    RunLog.event(String.format(Locale.US, "CHAR SHOT #%d asked %s: %s x%d at %.0f ticks/s (%.2f drive volts from the %s map), arm %.1f deg past the HOLD, sensors %s;",
                            shotNo, autoOn ? "AUTO" : "by hand (Y)", kind, loaded, levels[levelIndex], driveVolts, fitFromRun ? "run's" : "seed", pusher.getAnglePastHoldDeg(), shotLetters));
                    if (kind == FlywheelPosition.Element.NECTAR) {
                        List<FlywheelPosition.Element> load = new ArrayList<>(Collections.nCopies(loaded, FlywheelPosition.Element.NECTAR));
                        double ready = MixedSalvo.launchReadyDeg(load);
                        pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0);
                        RunLog.event(String.format(Locale.US, "CHAR NECTAR READY: the arm goes to %.0f deg past the HOLD", ready));
                    }
                }
            }
            boolean in = !busy && (manualIn || autoIn), out = !busy && manualOut;
            if (intake != null) {
                intake.setMode(in ? Intake.Mode.IN : out ? Intake.Mode.OUT : Intake.Mode.OFF);
                intake.update();
            }
            if (feedWheel != null) feedWheel.drive(in, out, false, in || out);   // only while a trigger is held: nothing extra reaches the track during a shot

            // ---- the phases ----
            double speed = speed();
            switch (phase) {
                case MAP: {
                    if (settled(speed, MAP_MIN_SETTLE_SEC, MAP_MAX_SETTLE_SEC)) {
                        measureSum += speed;
                        ampSum += Double.isNaN(amps) ? 0.0 : amps;
                        measureN++;
                        if (Double.isNaN(steadySince)) steadySince = phaseClock.seconds();
                        if (phaseClock.seconds() - steadySince >= MAP_MEASURE_SEC) {
                            double mean = measureSum / Math.max(1, measureN);
                            mapPoints.add(new double[]{driveVolts, mean});
                            RunLog.event(String.format(Locale.US, "CHAR MAP step %d: %.2f drive volts (power %.3f at %.2f V) -> %.1f ticks/s, %.2f A, settled after %.1f s",
                                    step, driveVolts, power, batV, mean, ampSum / Math.max(1, measureN), steadySince));
                            step++;
                            if (step < mapVolts.length) startMapStep(mapVolts);
                            else startSquare();
                        }
                    }
                    break;
                }
                case SQUARE: {
                    int half = (int) (phaseClock.seconds() / SQUARE_HALF_SEC);
                    if (half >= 2 * SQUARE_CYCLES + 1) {
                        startCoast();
                    } else {
                        double center = voltsFor(SQUARE_CENTER_SPEED);
                        driveVolts = half == 0 ? center : center + (half % 2 == 1 ? SQUARE_STEP_VOLTS : -SQUARE_STEP_VOLTS);
                        step = half;
                    }
                    break;
                }
                case COAST: {
                    if (step == 0) {   // spin up to the coast start
                        if (settled(speed, MAP_MIN_SETTLE_SEC, MAP_MAX_SETTLE_SEC)) {
                            step = 1;
                            phaseClock.reset();
                            driveVolts = 0.0;
                            RunLog.event(String.format(Locale.US, "CHAR COAST from %.1f ticks/s: power 0 (FLOAT)", speed));
                        }
                    } else if (phaseClock.seconds() >= COAST_SEC || speed < 100.0) {
                        RunLog.event(String.format(Locale.US, "CHAR COAST end at %.1f ticks/s after %.2f s", speed, phaseClock.seconds()));
                        fitMap();
                        phase = Phase.IDLE;
                        status = "part 1 done";
                        if (AUTO_START && AUTO_SHOTS && track != null && !autoOn) {
                            autoOn = true;
                            RunLog.event("CHAR AUTO ON after part 1 (AUTO_START): the intake runs to " + want + ", the shot fires by itself");
                            status = "part 1 done; auto shots: feed elements";
                        }
                    }
                    break;
                }
                case SHOT_SPIN: {
                    boolean armReady = kind == FlywheelPosition.Element.POLLEN || !pusher.isPositionMoveActive();
                    boolean steady = settled(speed, ELEMENT_MIN_STEADY_SEC, Double.POSITIVE_INFINITY);
                    if ((steady && armReady) || phaseClock.seconds() > ELEMENT_MAX_WAIT_SEC) {
                        if (!steady || !armReady) RunLog.event(String.format(Locale.US, "CHAR SHOT #%d: waited %.1f s (steady %s, arm ready %s): going anyway", shotNo, phaseClock.seconds(), steady, armReady));
                        freeze = true;
                        shotPower = power;
                        shotBefore = averageSpeed(0.3);
                        shotLowest = speed;
                        pusher.startSalvo();
                        phase = Phase.SHOT_SWEEP;
                        phaseClock.reset();
                        RunLog.event(String.format(Locale.US, "CHAR SHOT #%d sweep: power FROZEN at %.4f (battery %.2f V), speed %.1f ticks/s (mean of 0.3 s), arm %.1f deg past the HOLD, sensors %s; %s",
                                shotNo, shotPower, batV, shotBefore, pusher.getAnglePastHoldDeg(), shotLetters, pusher.getLastCommand()));
                    }
                    break;
                }
                case SHOT_SWEEP:
                case SHOT_AFTER: {
                    shotLowest = Math.min(shotLowest, speed);
                    if (speed < JAM_FRACTION * shotBefore && phaseClock.seconds() > 0.05) {
                        pusher.stopNow();
                        freeze = false;
                        driveVolts = 0.0;
                        phase = Phase.IDLE;
                        RunLog.event(String.format(Locale.US, "CHAR JAM shot #%d: speed %.1f below %.0f %% of %.1f; wheel power 0, arm stopped at %.1f deg past the HOLD", shotNo, speed, 100 * JAM_FRACTION, shotBefore, pusher.getAnglePastHoldDeg()));
                        status = "JAM: clear it, B, then go on";
                        break;
                    }
                    if (phase == Phase.SHOT_SWEEP && pusher.getState() != Pusher.State.SALVO && phaseClock.seconds() > 0.2) {
                        phase = Phase.SHOT_AFTER;
                        phaseClock.reset();
                        RunLog.event(String.format(Locale.US, "CHAR SHOT #%d sweep done: %s", shotNo, pusher.getLastResult()));
                    } else if (phase == Phase.SHOT_AFTER && phaseClock.seconds() >= RECORD_AFTER_SEC) {
                        double after = averageSpeed(0.2);
                        RunLog.event(String.format(Locale.US, "CHAR SHOT #%d done: %s x%d, power %.4f, speed before %.1f, lowest %.1f (%.1f below), %.1f s after the sweep %.1f, battery %.2f V",
                                shotNo, kind, loaded, shotPower, shotBefore, shotLowest, shotBefore - shotLowest, RECORD_AFTER_SEC, after, batV));
                        status = String.format(Locale.US, "shot %d: before %.0f, lowest %.0f, after %.0f", shotNo, shotBefore, shotLowest, after);
                        freeze = false;
                        phase = Phase.IDLE;   // the wheel stays at the level's volts
                        if (AUTO_LEVELS && autoOn) {
                            levelIndex = (levelIndex + 1) % levels.length;
                            driveVolts = voltsFor(levels[levelIndex]);   // on to the next level while the next load comes in
                        }
                    }
                    break;
                }
                default:
                    break;
            }

            // ---- the wheel's power ----
            if (!freeze) power = driveVolts <= 0.0 ? 0.0 : Math.round(1000.0 * Math.min(MAX_POWER, driveVolts / Math.max(6.0, batV))) / 1000.0;   // to 0.001: fewer writes
            if (power != lastWritten) {   // a write only at a change (the power is frozen in a shot)
                motor.setPower(power);
                lastWritten = power;
            }
            RunLog.tick();

            if (telemetryClock.seconds() >= TELEMETRY_SEC) {
                telemetryClock.reset();
                telemetry.addData("Status", status + "   (" + phase + " step " + step + ")");
                telemetry.addData("Wheel", String.format(Locale.US, "%.0f ticks/s, power %.3f, %.2f drive volts, battery %.2f V%s", speed, power, power * batV, batV, freeze ? ", FROZEN" : ""));
                telemetry.addData("Map", fitFromRun ? String.format(Locale.US, "this run: kV %.1f, dead %.2f V", fitKv, fitDead) : String.format(Locale.US, "seed: kV %.1f, dead %.2f V (A runs part 1)", fitKv, fitDead));
                if (track != null) telemetry.addData("Track", String.format(Locale.US, "%s (%s), standing %.1f s   auto shots %s", track.letters().isEmpty() ? "empty" : track.letters(), track.slots(), track.steadySec(),
                        autoOn ? "ON (B stops) KEEP CLEAR" : "off (Y starts)"));
                telemetry.addData("Shot set", String.format(Locale.US, "%s x%d at %.0f ticks/s (X kind, D-pad up/down count, left/right level)", kind, loaded, levels[levelIndex]));
                telemetry.addData("Arm", String.format(Locale.US, "%.1f deg past the HOLD, %s", pusher.getAnglePastHoldDeg(), pusher.getState()));
                telemetry.addLine("A part 1 | Y shot | B abort / wheel off | RT intake in, LT out");
                telemetry.update();
            }
        }
        RunLog.event(String.format(Locale.US, "CHAR END: %d shots, map %s", shotNo, fitFromRun ? String.format(Locale.US, "kV %.1f dead %.2f", fitKv, fitDead) : "not run"));
    }

    private void startMapStep(double[] mapVolts) {
        while (step < mapVolts.length && mapVolts[step] / Math.max(6.0, batV) > MAX_POWER) {
            RunLog.event(String.format(Locale.US, "CHAR MAP step %d skipped: %.1f V needs power above %.2f at %.2f V", step, mapVolts[step], MAX_POWER, batV));
            step++;
        }
        if (step >= mapVolts.length) {
            startSquare();
            return;
        }
        phase = Phase.MAP;
        driveVolts = mapVolts[step];
        phaseClock.reset();
        steadySince = Double.NaN;
        measureSum = ampSum = 0.0;
        measureN = 0;
        status = String.format(Locale.US, "part 1 MAP %.1f V", driveVolts);
        RunLog.event(String.format(Locale.US, "CHAR MAP step %d start: %.2f drive volts", step, driveVolts));
    }

    private void startSquare() {
        fitMap();
        phase = Phase.SQUARE;
        step = 0;
        phaseClock.reset();
        status = "part 1 SQUARE";
        RunLog.event(String.format(Locale.US, "CHAR SQUARE start: center %.2f drive volts (%.0f ticks/s), +-%.1f V, %.1f s halves, %d cycles", voltsFor(SQUARE_CENTER_SPEED), SQUARE_CENTER_SPEED,
                SQUARE_STEP_VOLTS, SQUARE_HALF_SEC, SQUARE_CYCLES));
    }

    private void startCoast() {
        phase = Phase.COAST;
        step = 0;
        driveVolts = COAST_FROM_VOLTS;
        phaseClock.reset();
        steadySince = Double.NaN;
        status = "part 1 COAST";
        RunLog.event(String.format(Locale.US, "CHAR COAST spin-up to %.1f drive volts", COAST_FROM_VOLTS));
    }

    /** Least squares speed = kV x (volts - dead) through the map steps above 4 V (the low ones sit on friction). */
    private void fitMap() {
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        int n = 0;
        for (double[] p : mapPoints) {
            if (p[0] < 4.0) continue;
            sx += p[0];
            sy += p[1];
            sxx += p[0] * p[0];
            sxy += p[0] * p[1];
            n++;
        }
        if (n < 3) return;
        double kv = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double b = (sy - kv * sx) / n;
        fitKv = kv;
        fitDead = -b / kv;
        fitFromRun = true;
        StringBuilder r = new StringBuilder();
        for (double[] p : mapPoints) r.append(String.format(Locale.US, " %.1fV:%+.0f", p[0], p[1] - kv * (p[0] - fitDead)));
        RunLog.event(String.format(Locale.US, "CHAR FIT steady map (%d steps of 4 V and up): speed = %.2f x (volts - %.3f); residuals%s (the seed was kV %.1f dead %.2f)",
                n, fitKv, fitDead, r, Flywheel.SEED_TICKS_PER_VOLT, Flywheel.SEED_DEAD_VOLTS));
    }

    private double voltsFor(double speed) {
        return speed / fitKv + fitDead;
    }

    /** The speed has changed less than STEADY_DELTA over the last second, and minSec has passed (or maxSec has: then true anyway). */
    private boolean settled(double speed, double minSec, double maxSec) {
        double t = phaseClock.seconds();
        if (t >= maxSec) return true;
        if (t < minSec) return false;
        double then = speedAt(readT - 1.0);
        return !Double.isNaN(then) && Math.abs(speed - then) < STEADY_DELTA;
    }

    private void readAll() {
        double t0 = clock();
        int c = motor.getCurrentPosition();
        double t1 = clock();
        readMs = 1000.0 * (t1 - t0);
        ticks = (int) Math.round(Flywheel.ENCODER_SIGN * c);
        readT = 0.5 * (t0 + t1);
        ringHead = (ringHead + 1) % ringT.length;
        ringT[ringHead] = readT;
        ringC[ringHead] = ticks;
        ringN = Math.min(ringN + 1, ringT.length);
        if (battery != null && batteryClock.milliseconds() >= BATTERY_MS) {
            batteryClock.reset();
            try {
                double v = battery.getVoltage();
                if (v > 5.0) batV = v;
            } catch (RuntimeException ignored) {
            }
        }
        if (HUB_VELOCITY_EVERY_LOOP) {
            try {
                hubV = Flywheel.ENCODER_SIGN * motor.getVelocity();
            } catch (RuntimeException ignored) {
            }
        }
        if (CURRENT_EVERY_LOOP) {
            try {
                amps = motor.getCurrent(CurrentUnit.AMPS);
            } catch (RuntimeException ignored) {
            }
        }
    }

    /** RunLog's seconds (the log's own time base), or nanoTime seconds when no log is open. */
    private static double clock() {
        double t = RunLog.seconds();
        return Double.isNaN(t) ? System.nanoTime() / 1e9 : t;
    }

    /** Speed over the last SPEED_WINDOW_SEC, from the counts and their read times. */
    private double speed() {
        return speedEndingAt(0, SPEED_WINDOW_SEC);
    }

    private double averageSpeed(double sec) {
        return speedEndingAt(0, sec);
    }

    /** The count rate over [end - window, end], end = the newest read back by `back` entries. */
    private double speedEndingAt(int back, double window) {
        if (ringN < 2) return 0.0;
        int i = (ringHead - back + ringT.length) % ringT.length;
        double tEnd = ringT[i];
        int j = i;
        for (int k = 1; k < ringN - back; k++) {
            int jj = (i - k + ringT.length) % ringT.length;
            j = jj;
            if (tEnd - ringT[jj] >= window) break;
        }
        double dt = tEnd - ringT[j];
        return dt > 0 ? (ringC[i] - ringC[j]) / dt : 0.0;
    }

    /** The speed (over SPEED_WINDOW_SEC) ending at the read nearest time t, NaN when the ring does not reach back that far. */
    private double speedAt(double t) {
        for (int k = 0; k < ringN; k++) {
            int i = (ringHead - k + ringT.length) % ringT.length;
            if (ringT[i] <= t) return k + 2 < ringN ? speedEndingAt(k, SPEED_WINDOW_SEC) : Double.NaN;
        }
        return Double.NaN;
    }

    private static double[] parse(String list) {
        String[] parts = list.split(",");
        List<Double> out = new ArrayList<>();
        for (String p : parts) {
            try {
                out.add(Double.parseDouble(p.trim()));
            } catch (NumberFormatException ignored) {
            }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a.length > 0 ? a : new double[]{1400.0};
    }
}
