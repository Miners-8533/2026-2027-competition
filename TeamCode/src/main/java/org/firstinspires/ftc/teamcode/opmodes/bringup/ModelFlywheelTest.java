package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ElementTracker;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelThread;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MixedSalvo;
import org.firstinspires.ftc.teamcode.subsystems.ModelFlywheelLaw;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * MODEL FLYWHEEL TEST (2026-12-09, user; built, NOT run): pollen-only salvos with the flywheel under different control modes, taken in turn (A B A B) so the battery wearing down favours none:
 * <ul>
 *   <li>SEEDED: the TeleOp's seeded band with its element boost (Flywheel, CONTROL_MODE SEEDED_BAND), in the main loop;</li>
 *   <li>MODEL: {@link ModelFlywheelLaw} in the main loop (Flywheel, CONTROL_MODE MODEL);</li>
 *   <li>THREADn: the same law in its own thread paced at n ms ({@link FlywheelThread}); the main loop then does not touch the flywheel.</li>
 * </ul>
 * A name with NOPULSE (MODEL_NOPULSE, THREAD10_NOPULSE) runs the law with its pulse off (feedforward and PI only). The list is MODES; AUTO_ALTERNATE moves to the next one after every salvo.
 * The element windows are the TeleOp's: an {@link ElementTracker} with four pollen at MixedSalvo's predicted exits (the boost of SEEDED, the pulse's arming of MODEL and THREAD).
 *
 * The arm must rest at the HOLD at INIT (its zero is taken there). Bulk caching is turned OFF on every hub, so the thread's reads are its own commands. Aim at a net: the pollen really fly.
 *
 * ASSESSMENT (specs/support-opmodes.md 3.5, the adoption rule): the modes alternate, the target rotates through TARGETS once every mode has had a turn, every loop is padded to a TeleOp-like
 * LOOP_PAD_MS with real hub reads, and the operator enters how many pollen scored after each salvo. tools/logs/model_fly_compare.py measures every mode the same way, from the encoder counts over one
 * fixed window, and checks the rule.
 *
 * AUTO FIRE (2026-12-09, user: "Auto fire is fine"; AUTO_FIRE, needs CS1 to CS4): Y starts it. The intake runs by itself until the track sensors hold AUTO_FIRE_COUNT pollen, unchanged for
 * TrackLoad.STEADY_SEC (or at least one for AUTO_FIRE_PARTIAL_SEC), then the salvo fires with NO button: the person only feeds pollen. A nectar or an unclear read on the track holds it
 * (push it out with the left trigger). Every SPINUP_EVERY salvos of a mode the wheel is first turned off for SPINUP_OFF_SEC and back on (a SPIN-UP TEST, logged as such), so every mode
 * gets spin-up data. B stops it. KEEP CLEAR OF THE LAUNCHER while it runs.
 *
 * Gamepad 1 (no Start, no Back, no stick buttons):
 *   A  (after a salvo) one more pollen scored         Left bumper  none scored
 *   Y  AUTO FIRE on (with AUTO_FIRE and the track sensors), else one salvo: the intake stops, the wheel must hold within READY_BAND of the target for READY_HOLD_SEC (at most READY_MAX_SEC), then
 *      one salvo sweep from the HOLD; a summary line after it
 *   B  aborts a salvo; else auto fire off; else wheel off / on         X  next mode by hand (between salvos)         Right bumper  AUTO_ALTERNATE on / off
 *   D-pad up / down  the number of pollen loaded, typed (overrides the sensors for the next salvo)         D-pad left / right  target -/+ TARGET_STEP
 *   Right trigger (hold)  intake in with the feed wheel         Left trigger (hold)  out (both override the auto intake)
 *
 * Log (kind bringup, "Model Flywheel Test"): a row every loop (t_rd and ticks of the main loop's own read in the loop modes, the mode, the salvo, the arm's progress, the speed and power, the
 * battery the controller used, and in MODEL the law's own columns), `FT` lines with the thread's samples, `MFT PULSE` per pulse fired, TR lines (every track sensor read) and `TRACK LOAD` lines, an `MFT SALVO` line per salvo (the speed met at the four predicted exits - MEAS_PRE_DEG, the lowest, the spread), an `MFT MODE` line when a mode ends (its main
 * loop time and the thread's stats). The comparison is tools/logs/model_fly_compare.py.
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Model Flywheel Test", group = "Bring-up")
public class ModelFlywheelTest extends LinearOpMode {

    /** The first comparison (2026-12-09, the assessment plan): three modes, about 12 or more four-pollen salvos each. THREAD5, THREAD20 and *_NOPULSE are for a later session. */
    public static String MODES = "SEEDED,THREAD10,MODEL";
    public static boolean AUTO_ALTERNATE = true;
    public static double TARGET = 1400.0, TARGET_STEP = 25.0;
    /** TARGET ROTATION: when the modes have all had a turn, the target moves to the next of TARGETS, so every mode sees every speed the TeleOp uses. */
    public static boolean ROTATE_TARGETS = true;
    public static String TARGETS = "1375,1450,1525,1600";
    /**
     * A TELEOP-LIKE LOOP: every loop is padded to at least LOOP_PAD_MS (the competition TeleOp's loop is 40 to 45 ms; this opmode's own work is about 10 to 15). With PAD_WITH_HUB_READS the padding is
     * spent on real hub reads, the pusher's encoder (the expansion hub, the flywheel's) and the battery (the control hub) in turn, so the thread competes for the hub link as it would in a match;
     * false sleeps. 0: no padding. The same padding applies to every mode.
     */
    public static double LOOP_PAD_MS = 40.0;
    public static boolean PAD_WITH_HUB_READS = true;
    /** SCORE ENTRY: after a salvo, A once per pollen that scored, left bumper = none scored; logged (MFT SCORED) when the next salvo is fired or the mode ends. OFF (2026-12-09, user): this is a
     * characterization, not launching into a hive cell, so nothing is marked. */
    public static boolean SCORE_ENTRY = false;
    /** AUTO_START (2026-12-09, user: "the test can also just start right away"): auto fire is on from Start, no Y needed (B stops it, Y starts it again). */
    public static boolean AUTO_START = true;
    public static double READY_BAND = 0.015, READY_HOLD_SEC = 0.5, READY_MAX_SEC = 6.0;
    /** After a mode change the wheel runs this long under the new mode before a salvo may start. */
    public static double MODE_SETTLE_SEC = 2.0;
    public static double AFTER_SEC = 0.6, JAM_FRACTION = 0.6;
    public static double TELEMETRY_SEC = 0.2;
    /** AUTO FIRE (see the class note): Y starts it; it fires at AUTO_FIRE_COUNT pollen standing, or at least one standing AUTO_FIRE_PARTIAL_SEC (0: never). */
    public static boolean AUTO_FIRE = true;
    public static int AUTO_FIRE_COUNT = 4;
    public static double AUTO_FIRE_PARTIAL_SEC = 8.0;
    /** SPIN-UP TEST: before every SPINUP_EVERY-th salvo of a mode (0: never) the wheel is off for SPINUP_OFF_SEC, then on (MFT WHEEL ON (spin-up test)). */
    public static int SPINUP_EVERY = 3;
    public static double SPINUP_OFF_SEC = 4.0;

    private enum Flow { IDLE, SPIN_OFF, WAIT_READY, SWEEP, AFTER }

    private Flywheel fly;
    private VoltageSensor battery;
    private FlywheelThread thread;
    private String[] modes;
    private int modeIndex = 0;
    private String mode = "SEEDED";
    private boolean wheelOn = true;
    private final ElapsedTime modeClock = new ElapsedTime();
    // per mode: the main loop's time
    private double modeLoopSum = 0, modeLoopMax = 0;
    private int modeLoopN = 0, salvosInMode = 0;
    // the main loop's own speed (loop modes): a short ring of (time, count)
    private final double[] rT = new double[16];
    private final long[] rC = new long[16];
    private int rHead = -1, rN = 0;
    private double loopSpeed = Double.NaN, readT = Double.NaN;
    private long readTicks = 0;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Model Flywheel Test", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (thread != null) thread.stop();
            if (fly != null) fly.stop();
            RunLog.close();
        }
    }

    private void run() {
        for (LynxModule m : hardwareMap.getAll(LynxModule.class)) m.setBulkCachingMode(LynxModule.BulkCachingMode.OFF);
        fly = new Flywheel(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);
        final DcMotorEx padMotor = hardwareMap.get(DcMotorEx.class, "gate");   // the pusher's motor, read (never written) to pad the loop
        pusher.setAutoCorrect(false);
        FlywheelPosition position = FlywheelPosition.tryCreate(hardwareMap);
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);
        ElementTracker tracker = new ElementTracker(fly);
        track = TrackLoad.tryCreate(hardwareMap);
        targets = parseList(TARGETS);
        if (ROTATE_TARGETS && targets.length > 0) TARGET = targets[0];
        modes = MODES.split(",");
        for (int i = 0; i < modes.length; i++) modes[i] = modes[i].trim().toUpperCase(Locale.US);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("MODEL FLYWHEEL TEST. The arm must rest at the HOLD now. Pollen only. Aim at a net.");
            telemetry.addData("Modes (in turn)", MODES + (AUTO_ALTERNATE ? ", the next after every salvo" : ", X changes"));
            telemetry.addData("Law", ModelFlywheelLaw.settings());
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated" : "NOT CALIBRATED");
            telemetry.addData("Auto fire", AUTO_FIRE && track != null ? "" + (AUTO_START ? "ON FROM START" : "ready (Y starts it)") + " (KEEP CLEAR of the launcher)" : AUTO_FIRE ? "NO TRACK SENSORS: Y fires by hand" : "off: Y fires by hand");
            telemetry.update();
        }
        if (isStopRequested()) return;

        RunLog.started();
        // ctl_bat: the battery the controller used (SEEDED and MODEL; the thread's is in its FT samples); law_*: MODEL's own columns (ModelFlywheelLaw.row), empty in the other modes
        RunLog.setSampler("t_rd,ticks,mode,flow,salvo,salvo_deg,armed,speed,target,power,n,ctl_bat,law_speed,law_ff,law_pi,law_drive,law_power,law_armed,law_pulse_v", 1000, () -> String.format(Locale.US, "%s,%d,%s,%s,%d,%s,%d,%.1f,%.0f,%.4f,%d,%s,%s",
                Double.isNaN(readT) ? "" : String.format(Locale.US, "%.4f", readT), readTicks, mode, flowText, salvoNo,
                Double.isNaN(pusher.getSalvoProgressDeg()) ? "" : String.format(Locale.US, "%.1f", pusher.getSalvoProgressDeg()),
                fly.isBoost() ? 1 : 0, speed(), wheelOn ? TARGET : 0.0, thread != null && thread.isRunning() ? thread.getPower() : fly.getLastPower(), loaded,
                isThread() ? "" : mode.startsWith("MODEL") ? String.format(Locale.US, "%.3f", fly.getModel().getBattery()) : Double.isNaN(fly.getBatteryVolts()) ? "" : String.format(Locale.US, "%.3f", fly.getBatteryVolts()),
                !isThread() && mode.startsWith("MODEL") && !Double.isNaN(readT) ? fly.getModel().row(fly.getReadSeconds()) : ",,,,,,"));
        RunLog.setBurst(true);
        RunLog.event("MFT SETUP: modes " + MODES + ", auto alternate " + AUTO_ALTERNATE + ", target " + TARGET + String.format(Locale.US, ", ready within %.1f %% for %.1f s (at most %.1f s), mode settle %.1f s | law: %s | boost windows: pollen margin %.2f, %.0f before to %.0f after each predicted exit (%s)",
                100 * READY_BAND, READY_HOLD_SEC, READY_MAX_SEC, MODE_SETTLE_SEC, ModelFlywheelLaw.settings(), MixedSalvo.BOOST_MARGIN_POLLEN, MixedSalvo.BOOST_PRE_POLLEN_DEG, MixedSalvo.BOOST_POST_POLLEN_DEG, exitsText()));
        RunLog.event(String.format(Locale.US, "MFT AUTO: auto fire %s (at %d pollen standing %.1f s, or one or more standing %.1f s), spin-up test every %d salvos of a mode (wheel off %.1f s)",
                AUTO_FIRE && track != null ? "available (Y starts it)" : AUTO_FIRE ? "NOT available: no track sensors" : "off", AUTO_FIRE_COUNT, TrackLoad.STEADY_SEC, AUTO_FIRE_PARTIAL_SEC, SPINUP_EVERY, SPINUP_OFF_SEC));
        if (track != null) track.logSetup();
        if (position != null && position.isConfigured()) position.set(FlywheelPosition.Element.POLLEN);
        enterMode(0);
        if (AUTO_FIRE && track != null && AUTO_START) {
            autoOn = true;
            RunLog.event("MFT AUTO ON at Start (AUTO_START): the intake runs, the salvo fires by itself");
        }

        ElapsedTime voltClock = new ElapsedTime(), teleClock = new ElapsedTime(), loopClock = new ElapsedTime();
        double before = 0, lowest = 0;
        double[] met = new double[4];
        boolean[] metSet = new boolean[4];

        while (opModeIsActive()) {
            double loopMs = loopClock.milliseconds();
            loopClock.reset();
            modeLoopSum += loopMs;
            modeLoopMax = Math.max(modeLoopMax, loopMs);
            modeLoopN++;

            pusher.update();
            if (track != null) track.update(pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN, flow == Flow.SWEEP);
            if (voltClock.seconds() > 0.25 && battery != null) {
                voltClock.reset();
                try {
                    double v = battery.getVoltage();
                    fly.setBatteryVolts(v);
                    pusher.setBatteryVolts(v);
                } catch (RuntimeException ignored) {
                }
            }

            // ---- buttons ----
            if (gamepad1.bWasPressed()) {
                if (flow != Flow.IDLE) {
                    pusher.stopNow();
                    tracker.abort();
                    RunLog.event("MFT ABORT in " + flow);
                    flow = Flow.IDLE;
                } else if (autoOn) {
                    autoOn = false;
                    RunLog.event("MFT AUTO OFF (B)");
                } else {
                    wheelOn = !wheelOn;
                    RunLog.event("MFT WHEEL " + (wheelOn ? "ON" : "OFF"));
                }
            }
            if (flow == Flow.IDLE && gamepad1.xWasPressed()) enterMode((modeIndex + 1) % modes.length);
            if (gamepad1.rightBumperWasPressed()) {
                AUTO_ALTERNATE = !AUTO_ALTERNATE;
                RunLog.event("MFT AUTO_ALTERNATE " + AUTO_ALTERNATE);
            }
            if (flow == Flow.IDLE && gamepad1.dpadUpWasPressed()) {
                typed = Math.min(4, (typed > 0 ? typed : loaded) + 1);
                loaded = typed;
            }
            if (flow == Flow.IDLE && gamepad1.dpadDownWasPressed()) {
                typed = Math.max(1, (typed > 0 ? typed : loaded) - 1);
                loaded = typed;
            }
            if (flow == Flow.IDLE && gamepad1.dpadRightWasPressed()) TARGET += TARGET_STEP;
            if (flow == Flow.IDLE && gamepad1.dpadLeftWasPressed()) TARGET = Math.max(500, TARGET - TARGET_STEP);
            if (SCORE_ENTRY && scoreFor > 0 && gamepad1.aWasPressed()) {
                scored = Math.min(scoreLoaded, Math.max(0, scored) + 1);
            }
            if (SCORE_ENTRY && scoreFor > 0 && gamepad1.leftBumperWasPressed()) scored = 0;
            boolean autoAvailable = AUTO_FIRE && track != null;
            if (flow == Flow.IDLE && gamepad1.yWasPressed()) {
                if (!wheelOn) {
                    RunLog.event("MFT FIRE refused: the wheel is off (B)");
                } else if (autoAvailable) {
                    autoOn = !autoOn;
                    RunLog.event("MFT AUTO " + (autoOn ? "ON (Y): the intake runs, the salvo fires by itself" : "OFF (Y)"));
                } else {
                    fire("by hand (Y)");
                }
            }
            boolean manualIn = gamepad1.right_trigger > 0.3, manualOut = gamepad1.left_trigger > 0.3;
            boolean autoIn = false;
            if (flow == Flow.IDLE && autoOn && wheelOn && track != null && !manualIn && !manualOut) {
                if (track.anyNectar() || track.letters().indexOf('?') >= 0) {
                    if (!holdWarned) RunLog.event("MFT AUTO HELD: the track reads " + track.letters() + " (slots " + track.slots() + "); pollen only: push it out (left trigger)");
                    holdWarned = true;
                } else {
                    holdWarned = false;
                    autoIn = track.count() < AUTO_FIRE_COUNT;
                    if (track.readyToFire(AUTO_FIRE_COUNT, AUTO_FIRE_PARTIAL_SEC)) fire(String.format(Locale.US, "AUTO (%s standing %.1f s)", track.letters(), track.steadySec()));
                }
            }
            boolean in = flow == Flow.IDLE && (manualIn || autoIn), out = flow == Flow.IDLE && manualOut;
            if (intake != null) {
                intake.setMode(in ? Intake.Mode.IN : out ? Intake.Mode.OUT : Intake.Mode.OFF);
                intake.update();
            }
            if (feedWheel != null) feedWheel.drive(in, out, false, in || out);

            // ---- the flywheel ----
            double target = wheelOn ? TARGET : 0.0;
            if (isThread()) {
                readT = Double.NaN;   // the thread's own samples (FT lines) carry the counts
                thread.setTarget(target);
                thread.setArmed(fly.isBoost(), fly.isBoostNectar());
                thread.drainToLog();
                if (thread.getError() != null) {
                    RunLog.event("MFT THREAD ERROR: " + thread.getError() + "; the wheel is off");
                    wheelOn = false;
                    thread.stop();
                }
            } else {
                fly.setTargetVelocity(target);
                fly.update();
                ownSpeed();
            }
            double v = speed();
            ModelFlywheelLaw law = isThread() ? threadLaw : mode.startsWith("MODEL") ? fly.getModel() : null;
            if (law != null) for (String note : law.drainPulseNotes()) RunLog.event(String.format(Locale.US, "MFT PULSE mode %s salvo #%d %s: %s; arm %s deg into the salvo at logging",
                    mode, salvoNo, flow, note, Double.isNaN(pusher.getSalvoProgressDeg()) ? "-" : String.format(Locale.US, "%.0f", pusher.getSalvoProgressDeg())));

            // ---- the salvo ----
            switch (flow) {
                case SPIN_OFF: {
                    if (flowClock.seconds() >= SPINUP_OFF_SEC) {
                        wheelOn = true;
                        RunLog.event(String.format(Locale.US, "MFT WHEEL ON (spin-up test) at %.0f ticks/s, mode %s, target %.0f", v, mode, TARGET));
                        flow = Flow.WAIT_READY;
                        flowClock.reset();
                        readySince = Double.NaN;
                    }
                    break;
                }
                case WAIT_READY: {
                    boolean inBand = Math.abs(v - TARGET) <= READY_BAND * TARGET && modeClock.seconds() >= MODE_SETTLE_SEC;
                    if (inBand && Double.isNaN(readySince)) readySince = flowClock.seconds();
                    if (!inBand) readySince = Double.NaN;
                    boolean ready = !Double.isNaN(readySince) && flowClock.seconds() - readySince >= READY_HOLD_SEC;
                    if (ready || flowClock.seconds() >= READY_MAX_SEC) {
                        if (!ready) RunLog.event(String.format(Locale.US, "MFT FIRE #%d: not steady in the band after %.1f s (speed %.0f): going anyway", salvoNo, flowClock.seconds(), v));
                        before = v;
                        lowest = v;
                        for (int k = 0; k < 4; k++) metSet[k] = false;
                        tracker.begin(new ArrayList<>(Collections.nCopies(4, FlywheelPosition.Element.POLLEN)));
                        pusher.startSalvo();
                        flow = Flow.SWEEP;
                        double waited = flowClock.seconds();
                        flowClock.reset();
                        pulsesAtStart = pulseCount();
                        RunLog.event(String.format(Locale.US, "MFT SALVO #%d start: mode %s, speed %.1f of %.0f, ready wait %.2f s (since the mode began %.1f s)%s, sensors %s, %s", salvoNo, mode, v, TARGET, waited, modeClock.seconds(),
                                spinupThis ? ", after a spin-up test" : "", track == null ? "none" : track.letters().isEmpty() ? "-" : track.letters(), pusher.getLastCommand()));
                    }
                    break;
                }
                case SWEEP:
                case AFTER: {
                    double deg = pusher.getSalvoProgressDeg();
                    if (flow == Flow.SWEEP && !Double.isNaN(deg)) {
                        tracker.update(deg, TARGET, TARGET, true);
                        List<FlywheelPosition.Element> four = Collections.nCopies(4, FlywheelPosition.Element.POLLEN);
                        for (int k = 0; k < 4; k++) {
                            if (!metSet[k] && deg >= MixedSalvo.predictedExitDeg(four, k) - MixedSalvo.MEAS_PRE_DEG) {
                                metSet[k] = true;
                                met[k] = v;
                            }
                        }
                    }
                    lowest = Math.min(lowest, v);
                    if (v < JAM_FRACTION * TARGET && flowClock.seconds() > 0.05) {
                        pusher.stopNow();
                        tracker.abort();
                        wheelOn = false;
                        RunLog.event(String.format(Locale.US, "MFT JAM #%d: speed %.0f under %.0f %% of the target; the arm stopped, the wheel OFF (B turns it on)", salvoNo, v, 100 * JAM_FRACTION));
                        flow = Flow.IDLE;
                        break;
                    }
                    if (flow == Flow.SWEEP && pusher.getState() != Pusher.State.SALVO && flowClock.seconds() > 0.2) {
                        tracker.abort();
                        flow = Flow.AFTER;
                        flowClock.reset();
                    } else if (flow == Flow.AFTER && flowClock.seconds() >= AFTER_SEC) {
                        StringBuilder b = new StringBuilder();
                        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
                        for (int k = 0; k < 4; k++) {
                            b.append(String.format(Locale.US, " %d: %s", k + 1, metSet[k] ? String.format(Locale.US, "%.0f (%+.1f %%)", met[k], 100 * (met[k] / TARGET - 1)) : "-"));
                            if (metSet[k] && k >= 4 - loaded) {
                                lo = Math.min(lo, met[k]);
                                hi = Math.max(hi, met[k]);
                            }
                        }
                        int pulses = pulseCount() - pulsesAtStart;
                        RunLog.event(String.format(Locale.US, "MFT SALVO #%d done: mode %s, %d pollen, target %.0f, before %.0f (%+.1f %%), lowest %.0f (%+.1f %%), met at the predicted exits - %.0f deg:%s; spread of the loaded ones %.0f ticks/s; pulses %s; %s",
                                salvoNo, mode, loaded, TARGET, before, 100 * (before / TARGET - 1), lowest, 100 * (lowest / TARGET - 1), MixedSalvo.MEAS_PRE_DEG, b, hi >= lo ? hi - lo : 0.0,
                                mode.startsWith("SEEDED") ? "-" : String.valueOf(pulses), pusher.getLastResult()));
                        salvosByMode.put(mode, salvosByMode.getOrDefault(mode, 0) + 1);
                        typed = 0;
                        salvosInMode++;
                        scoreFor = salvoNo;
                        scoreLoaded = loaded;
                        scoreMode = mode;
                        scored = -1;
                        flow = Flow.IDLE;
                        if (AUTO_ALTERNATE) enterMode((modeIndex + 1) % modes.length);
                    }
                    break;
                }
                default:
                    break;
            }
            flowText = flow.name();
            RunLog.tick();
            double workMs = loopClock.milliseconds();
            modeWorkSum += workMs;
            int padReads = 0;
            while (opModeIsActive() && loopClock.milliseconds() < LOOP_PAD_MS) {
                if (PAD_WITH_HUB_READS) {
                    if ((padReads++ & 1) == 0) padMotor.getCurrentPosition();
                    else if (battery != null) battery.getVoltage();
                } else {
                    sleep(1);
                }
                if (isThread()) thread.drainToLog();
            }

            if (teleClock.seconds() >= TELEMETRY_SEC) {
                teleClock.reset();
                telemetry.addData("Mode", mode + (AUTO_ALTERNATE ? "   (next after each salvo)" : "   (X: next)") + "   salvo " + salvoNo + "   " + flow);
                telemetry.addData("Wheel", String.format(Locale.US, "%s: %.0f of %.0f ticks/s, power %.3f", wheelOn ? "ON" : "OFF", v, TARGET, isThread() ? thread.getPower() : fly.getLastPower()));
                if (track != null) telemetry.addData("Track", String.format(Locale.US, "%s (%s), standing %.1f s   auto fire %s", track.letters().isEmpty() ? "empty" : track.letters(), track.slots(), track.steadySec(),
                        autoOn ? "ON (B stops) KEEP CLEAR" : "off (Y starts)"));
                telemetry.addData("Loaded (D-pad up/down types it)", loaded + " pollen" + (typed > 0 ? " TYPED" : "") + (scoreFor > 0 ? String.format(Locale.US, "   | salvo %d scored: %s (A +1, LB none)", scoreFor, scored < 0 ? "not entered" : String.valueOf(scored)) : ""));
                if (isThread()) telemetry.addData("Thread", thread.stats());
                telemetry.addData("Main loop", String.format(Locale.US, "%.1f ms now, mean %.1f in this mode", loopMs, modeLoopSum / Math.max(1, modeLoopN)));
                telemetry.addLine((autoOn ? "B auto off" : "Y " + (AUTO_FIRE && track != null ? "auto fire" : "fire") + " | B wheel / abort") + " | X next mode | RB auto alternate | RT intake, LT out");
                telemetry.update();
            }
        }
        flushScore();
        endMode();
        RunLog.event("MFT END after " + salvoNo + " salvos");
    }

    private int salvoNo = 0, loaded = 4, scored = -1, scoreFor = 0, scoreLoaded = 0, targetIndex = 0, typed = 0, pulsesAtStart = 0;
    private TrackLoad track;
    private boolean autoOn = false, holdWarned = false, spinupThis = false;
    private Flow flow = Flow.IDLE;
    private final ElapsedTime flowClock = new ElapsedTime();
    private double readySince = Double.NaN;
    private ModelFlywheelLaw threadLaw;
    private final java.util.Map<String, Integer> salvosByMode = new java.util.HashMap<>();

    /** Starts a salvo: the count from the sensors unless typed; a spin-up test first when it is due for this mode. */
    private void fire(String how) {
        flushScore();
        if (typed > 0) loaded = typed;
        else if (track != null && track.isValid() && track.count() > 0) loaded = Math.min(4, track.count());
        salvoNo++;
        int done = salvosByMode.getOrDefault(mode, 0);
        spinupThis = SPINUP_EVERY > 0 && done > 0 && done % SPINUP_EVERY == 0;
        flowClock.reset();
        readySince = Double.NaN;
        RunLog.event(String.format(Locale.US, "MFT FIRE #%d asked %s: mode %s, %d pollen loaded (%s; sensors %s), target %.0f%s", salvoNo, how, mode, loaded, typed > 0 ? "TYPED" : "from the sensors",
                track == null ? "none" : track.letters().isEmpty() ? "-" : track.letters(), TARGET, spinupThis ? ", SPIN-UP TEST first" : ""));
        if (spinupThis) {
            wheelOn = false;
            RunLog.event(String.format(Locale.US, "MFT WHEEL OFF (spin-up test) for %.1f s", SPINUP_OFF_SEC));
            flow = Flow.SPIN_OFF;
        } else {
            flow = Flow.WAIT_READY;
        }
    }

    private int pulseCount() {
        if (isThread()) return threadLaw.getPulseCount();
        return mode.startsWith("MODEL") ? fly.getModel().getPulseCount() : 0;
    }
    private String scoreMode = "";
    private double[] targets;
    private double modeWorkSum = 0;
    private String flowText = "IDLE";

    /** Logs the score entered for the last salvo (or that none was), once. */
    private void flushScore() {
        if (!SCORE_ENTRY || scoreFor <= 0) return;
        RunLog.event(String.format(Locale.US, "MFT SCORED #%d: mode %s, %s of %d", scoreFor, scoreMode, scored < 0 ? "not entered" : String.valueOf(scored), scoreLoaded));
        scoreFor = 0;
        scored = -1;
    }

    private static double[] parseList(String list) {
        List<Double> out = new ArrayList<>();
        for (String p : list.split(",")) {
            try {
                out.add(Double.parseDouble(p.trim()));
            } catch (NumberFormatException ignored) {
            }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a;
    }

    private boolean isThread() {
        return thread != null && thread.isRunning();
    }

    private void enterMode(int i) {
        endMode();
        if (ROTATE_TARGETS && targets != null && targets.length > 0 && modes != null && i == 0 && modeLoopN > 0) {
            targetIndex = (targetIndex + 1) % targets.length;
            TARGET = targets[targetIndex];
            RunLog.event(String.format(Locale.US, "MFT TARGET %.0f (every mode has had a turn at the last one)", TARGET));
        }
        modeIndex = i;
        mode = modes[i];
        boolean noPulse = mode.contains("NOPULSE");
        ModelFlywheelLaw.PULSE_ENABLED = !noPulse;
        if (mode.startsWith("THREAD")) {
            double period = 10.0;
            try {
                period = Double.parseDouble(mode.replace("THREAD", "").replace("_NOPULSE", "").trim());
            } catch (NumberFormatException ignored) {
            }
            fly.setControlModeOverride("MODEL");   // the boost windows still go through the Flywheel's setBoost (read by this opmode for the thread)
            threadLaw = new ModelFlywheelLaw();
            thread = new FlywheelThread(fly.getMotor(), battery, threadLaw, period);
            thread.start();
        } else {
            fly.setControlModeOverride(mode.startsWith("MODEL") ? "MODEL" : "SEEDED_BAND");
            fly.getModel().reset();
            fly.resetTrim();
        }
        modeClock.reset();
        modeLoopSum = modeLoopMax = modeWorkSum = 0;
        modeLoopN = 0;
        salvosInMode = 0;
        rN = 0;
        rHead = -1;
        RunLog.event("MFT MODE " + mode + " start" + (noPulse ? " (pulse OFF)" : ""));
    }

    private void endMode() {
        if (modes == null) return;
        String t = thread != null ? " | thread " + thread.stats() : "";
        if (modeLoopN > 0) RunLog.event(String.format(Locale.US, "MFT MODE %s end after %.1f s, %d salvos: main loop mean %.1f ms, worst %.1f ms%s; work before the padding mean %.1f ms (pad to %.0f ms, %s)", mode, modeClock.seconds(), salvosInMode, modeLoopSum / modeLoopN, modeLoopMax, t,
                modeWorkSum / modeLoopN, LOOP_PAD_MS, PAD_WITH_HUB_READS ? "hub reads" : "sleep"));
        if (thread != null) {
            thread.drainToLog();
            thread.stop();
            thread = null;
        }
    }

    /** The main loop's speed from the Flywheel's own read this loop (its count and read time), over at least 0.03 s. */
    private void ownSpeed() {
        double tNano = fly.getReadSeconds();
        readT = RunLog.seconds() - (System.nanoTime() / 1e9 - tNano);
        readTicks = fly.getPositionTicks();
        rHead = (rHead + 1) % rT.length;
        rT[rHead] = tNano;
        rC[rHead] = readTicks;
        rN = Math.min(rN + 1, rT.length);
        if (rN < 2) return;
        int j = (rHead - 1 + rT.length) % rT.length;
        for (int k = 1; k < rN; k++) {
            int jj = (rHead - k + rT.length) % rT.length;
            j = jj;
            if (tNano - rT[jj] >= 0.03) break;
        }
        double dt = tNano - rT[j];
        if (dt > 1e-4) loopSpeed = (rC[rHead] - rC[j]) / dt;
    }

    private double speed() {
        if (isThread()) {
            double s = thread.getSpeed();
            return Double.isNaN(s) ? 0.0 : s;
        }
        return Double.isNaN(loopSpeed) ? fly.getVelocity() : loopSpeed;
    }

    private static String exitsText() {
        List<FlywheelPosition.Element> four = Collections.nCopies(4, FlywheelPosition.Element.POLLEN);
        StringBuilder b = new StringBuilder("four pollen exits");
        for (int k = 0; k < 4; k++) b.append(String.format(Locale.US, " %.0f", MixedSalvo.predictedExitDeg(four, k)));
        return b.toString();
    }
}
