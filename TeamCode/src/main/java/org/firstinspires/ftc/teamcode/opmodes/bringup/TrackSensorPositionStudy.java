package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.subsystems.PusherCheck;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Track Sensor Position Study (2026-12-07, user: "build the bench opmode"): measures WHERE the track sensors CS1 to CS3 are, in arm degrees, and how far the arm's pushing face is ahead of its centre (FACE).
 * The load fit (tools/logs/load_fit.py, specs/load.md section 7.1) needs these to about 3 deg; only CS4's place is known (PusherCheck.ARM_CENTER_DEG 326.7), the logs leave the others 30 to 70 deg of room,
 * and CS1 to CS3 do not see the arm, so a pusher sweep cannot find them.
 *
 * THE METHOD (rebuilt twice on 2026-12-07; the first version pushed the pollen BACKWARD with the arm's back, toward and out of the inlet, and a lone pollen did not stay on the arm; the second put the pollen behind
 * the arm): as in a salvo, the arm goes FORWARD and pushes ONE POLLEN with its LEADING face. The pollen rests under CS1 against the back of the feed ramp, where it comes to rest by itself when it enters (the entrance
 * under CS1 cannot be controlled and the arm cannot slide in under CS1, so this is the one place to start). The arm waits at START_DEG (40, well behind the pollen, so that nothing touches it before the pass: CS1 should read a steady pollen until the arm makes contact), comes around, touches the pollen, pushes it out from under
 * CS1 and along past CS2, CS3 and CS4, and stops at END_DEG, before the pollen reaches the ramp. The robot is TILTED by hand so that the pollen rolls back onto the arm's face and stays on it (the feed wheel and intake
 * stay off). At every stop all four sensors are read and logged. A sensor's ARRIVAL is the arm angle at which it first sees the pollen (the pollen's leading edge reaches it); its DEPARTURE is the angle at which it stops
 * seeing it (the pollen's trailing edge, the arm's face, passes it). The pollen moves with the arm, so each kind of event is as far apart between sensors as the sensors are: CSn = 326.7 + (arrival n - arrival 4). CS1 sees
 * the pollen from the start, so it has no arrival: its place comes from its departure less the window (departure less arrival) that CS2 and CS3 show. CS4's departure is never reached (the pass ends before the pollen
 * leaves the track). The arm's pushing face is FACE deg ahead of its centre: FACE = 326.7 - window - arrival 4 (about: the sensors' own view width is in the window). The sensors' places do not depend on the pusher's
 * zero; FACE does.
 *
 * ELEMENTS (2026-12-07, user: repeat with the red and the blue nectar): ELEMENT picks pollen, red nectar or blue nectar. It sets the colour test for "sees the element" (the pollen's green test, or ElementCounter's
 * red or blue nectar limits on the raw shares), the end angle (END_DEG_NECTAR 255: the nectar is 85 deg long and its centre reaches the ramp sooner) and the window to expect (57.5 or 85.1). The sensors' places should
 * come out the same for each element: that is the cross-check. Everything below says "pollen" and holds for the nectar too.
 *
 * PROCEDURE: track EMPTY, the arm at the HOLD, the robot tilted so that a pollen rolls back toward the arm (the same tilt for the whole pass; write it on the sheet). Press A: the arm goes forward to START_DEG and stops
 * (staged). Drop ONE pollen in at the inlet so that it comes to rest under CS1 against the back of the feed ramp, TAKE YOUR HAND OUT (a hand reads on the color sensors), check the screen says READY (CS1 sees the pollen,
 * nothing else does) and press A again: the pass runs by itself (about 115 s at 2 deg steps) and the arm then backs away to the HOLD, leaving the pollen on the track near CS4 (RETURN_FORWARD true pushes it up the
 * ramp instead; the flywheel is off). Take the pollen out before the next pass. B stops a pass; Y takes the arm to the HOLD. Two or three passes that agree to a few degrees are a measurement; passes that differ
 * mean the pollen did not stay on the arm's face. `python tools/logs/load_fit.py positions <log>` gives the result from the log.
 * The flywheel is never run and the arm never pushes the pollen up the ramp unless RETURN_FORWARD is set. Keep hands out of the track while the arm moves.
 *
 * WHAT THE LOG HOLDS (2026-12-07, user: "add the TR lines and raw columns, make sure the rates are fast enough"): this opmode runs nothing but the arm, the intake and the feed wheel, so the track sensors are read
 * as fast as they go for the whole run (ElementCounter's SWEEP reading, forced on here; the same read order as a salvo, but CS4 takes only every fourth read so that all four sensors are read equally often, about every
 * fourth loop; CS4 also measures its colour every 25 ms). Every read is logged as a TR line (ElementCounter.readLine, as in the match opmodes, with the pusher angle: tools/logs/load_fit.py reads and sweep take them),
 * the sample row at every loop carries each sensor's latest raw values and read count (cs1_alpha ... cs4_reads), and the POSITION STEP lines stay as before (positions). Each pass ends with a POSITION RATE line: how
 * often each sensor was read, per second, during the pass. Built 2026-12-07, NOT run on the robot.
 *
 * GAMEPAD 1:   A  at the HOLD: arm forward to START_DEG (staged); staged: start the pass      B  stop where it is      Y  arm forward to the next HOLD      X  clear a pusher fault
 *              RT (hold)  intake and feed wheel IN      LT (hold)  intake OUT      (both only while no pass is running or staged)
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Track Sensor Position Study", group = "Bring-up")
public class TrackSensorPositionStudy extends LinearOpMode {

    /** One step of the arm, degrees (forward). The arrivals and departures are found to half of this. */
    public static double STEP_DEG = 2.0;
    /** Where the arm waits for the pollen, degrees forward from the HOLD (A takes it there): BEHIND the pollen, which rests under CS1 against the back of the feed ramp (CS1 at 106 by the CAD; the arm's pushing face is about 16 deg ahead of its centre). User, 2026-12-07: first about 90, then 60, then 40 after the first pollen run (2026-12-07 21:25: at 60 the arm was already touching the pollen) so that the arm cannot push the pollen before the pass reaches it (CS1 then sees a steady pollen until contact). */
    public static double START_DEG = 40.0;
    /** Which element the pass uses (2026-12-07, user: repeat with the red and the blue nectar): sets the colour test for "sees the element", the end angle and the window to expect. The sensors' places should come out the same with each. */
    public static Element ELEMENT = Element.POLLEN;
    /** The element's length along the track, degrees (MixedSalvo.W_POLLEN_DEG, W_NECTAR_DEG): the window a sensor should show. */
    public static double W_POLLEN_DEG = 57.5, W_NECTAR_DEG = 85.1;
    /** Where the pass ends for the NECTAR (the pollen uses END_DEG): nectar is longer, its centre reaches the ramp (CAD 329) when the arm is near 270, and CS4's arrival is expected near 225. */
    public static double END_DEG_NECTAR = 255.0;
    /** Where the pass ends, degrees forward from the HOLD. CS4's arrival is expected near 250 (the pollen is 57.5 deg long and the arm's face 16 ahead of its centre); the pollen's centre reaches the ramp (CAD 337) when the arm is near 292, so the pass ends before that. */
    public static double END_DEG = 275.0;
    /** After the pass (and for Y): false backs the arm away to the HOLD it started at, leaving the pollen where it is; true pushes forward to the next HOLD, which sends the pollen up the ramp (the flywheel is off). */
    public static boolean RETURN_FORWARD = false;
    /** A needs CS1 to see the pollen, one or two sensors in all, none of them CS4, and an empty or pollen reading on the others (a hand or a second element refuses the start). False skips the check. */
    public static boolean START_GUARD = true;
    /** Fresh reads of EACH sensor at a stop before it is logged (at the fast reading each sensor is read about every fourth loop, so 5 is a fifth of a second or so). */
    public static int READS_PER_STEP = 5;
    /** Seconds the arm must have been at rest before those reads are counted. */
    public static double SETTLE_SEC = 0.10;
    /** A step's motion: slow and weak, so the pollen is pushed and not knocked away. Arrived = within STEP_TOL_DEG and slower than STEP_DONE_SPEED_DEG_S; the angle logged is the one measured, not the target. */
    public static double STEP_SPEED_DEG_S = 60.0, STEP_ACCEL_DEG_S2 = 400.0, STEP_MAX_POWER = 0.35, STEP_TOL_DEG = 1.5, STEP_DONE_SPEED_DEG_S = 20.0;
    /** A step that has not arrived after this long is ended where it is (the reads are still taken). */
    public static double STEP_TIMEOUT_SEC = 1.5;
    /** The feed wheel turns by itself (as in a match). OFF here: it drives the pollen into the robot and away from the arm. RT still turns it while no pass is running. */
    public static boolean FEED_WHEEL_RUNS = false;
    /** "This sensor sees the pollen", from the raw values so that the slot letters' debounce does not matter: a colour change of at least this, green at least this many times blue, red at most this. */
    public static double POLLEN_MIN_SHIFT = 0.05, POLLEN_GREEN_OVER_BLUE = 1.40, POLLEN_MAX_RED = 0.35;
    public static double TRIGGER_THRESHOLD = 0.3;
    /** The fast reading for the whole run (see the class header). False leaves the counter's usual one sensor per 40 ms (the TR lines and the raw columns are still logged). */
    public static boolean FAST_READING = true;
    /** With the fast reading CS4 takes one of this many reads (4 = all four sensors equally often; ElementCounter.SWEEP_CS4_EVERY is put back at the end). */
    public static int FAST_CS4_EVERY = 4;

    public enum Element { POLLEN, RED_NECTAR, BLUE_NECTAR }

    private static double endDeg() {
        return ELEMENT == Element.POLLEN ? END_DEG : END_DEG_NECTAR;
    }

    private static double expectedWindow() {
        return ELEMENT == Element.POLLEN ? W_POLLEN_DEG : W_NECTAR_DEG;
    }

    private enum Phase { IDLE, STAGING, STAGED, MOVING, READING, RETURNING }

    private static final int N = ElementCounter.N;

    /** One pass: the arm angle of every stop and what each sensor saw there. */
    private static final class Pass {
        final List<Double> angle = new ArrayList<>();
        final List<boolean[]> pollen = new ArrayList<>();
        final List<Boolean> armAtCs4 = new ArrayList<>();
        /** Per sensor: the arm angle where it first sees the pollen (arrive), where it stops seeing it (depart), the place worked out (place). NaN = not found. */
        final double[] arrive = new double[N], depart = new double[N], place = new double[N];
        double armCentre = Double.NaN, armWidth = Double.NaN, window = Double.NaN, face = Double.NaN;
        String result = "";
        final int[] reads0 = new int[N];
        final long t0Ns = System.nanoTime();
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Track Sensor Position Study", hardwareMap);
        boolean sweepReading = ElementCounter.SWEEP_READING, cs4Fast = ElementCounter.CS4_FAST_IN_SWEEP;
        int cs4Every = ElementCounter.SWEEP_CS4_EVERY;
        boolean cs4EveryLoop = ElementCounter.CS4_EVERY_LOOP_IN_SWEEP;
        double sweepPeriod = ElementCounter.SWEEP_READ_PERIOD_MS;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            ElementCounter.SWEEP_READING = sweepReading;   // the statics this opmode changed go back to what they were
            ElementCounter.CS4_FAST_IN_SWEEP = cs4Fast;
            ElementCounter.SWEEP_CS4_EVERY = cs4Every;
            ElementCounter.CS4_EVERY_LOOP_IN_SWEEP = cs4EveryLoop;
            ElementCounter.SWEEP_READ_PERIOD_MS = sweepPeriod;
            RunLog.close();
        }
    }

    private int logPass, logStep;
    private double logArm;
    private String logState = "", logSlots = "", logPhase = "";
    private double logPusherDeg = Double.NaN;
    private ElementCounter logCounter;
    private long trackReadSeq = -1;

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.CONTINUE);
        pusher.setAutoCorrect(false);   // only this opmode's moves turn the arm: the Pusher's own nudge to a HOLD would undo a stop
        ElementCounter counter = ElementCounter.tryCreate(hardwareMap);
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", !pusher.isCalibrated() ? "NOT CALIBRATED: TICKS_PER_REV is not set" : Pusher.isZeroVerified() ? "zero checked in this app session" : "zero ASSUMED: the arm must be at the HOLD now (the sensors' places do not need it, FACE does)");
            telemetry.addData("Track sensors CS1 to CS4", counter != null ? "present" : "NOT all configured: nothing can be measured");
            telemetry.addData("Element (dashboard: ELEMENT)", "%s, pass ends at %.0f deg", ELEMENT, endDeg());
            telemetry.addLine("Track EMPTY, arm at the HOLD, robot tilted so a pollen rolls back toward the arm. After Start: A (arm to the start angle), drop ONE pollen in under CS1, hand out, A again.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        if (counter != null && FAST_READING) {
            ElementCounter.SWEEP_READING = true;
            ElementCounter.CS4_FAST_IN_SWEEP = true;
            ElementCounter.SWEEP_READ_PERIOD_MS = 0.0;   // a read on every loop
            ElementCounter.SWEEP_CS4_EVERY = Math.max(2, FAST_CS4_EVERY);
            ElementCounter.CS4_EVERY_LOOP_IN_SWEEP = false;   // this study's own order (FAST_CS4_EVERY), not the match sweep's CS4 on every loop (2026-12-08); CS4 is still read by its burst (CS4_BURST_READ)
            counter.setSweep(true);
        }
        logCounter = counter;
        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP track sensor position study: element %s, step %.1f deg forward from %.0f deg to %.0f deg, %d reads of each sensor per stop after %.2f s at rest, step speed %.0f deg/s power %.2f, feed wheel %s, CS4 at %.1f (PusherCheck.ARM_CENTER_DEG), TICKS_PER_REV %.1f, zero %s, track sensor reading %s%s | %s",
                ELEMENT, STEP_DEG, START_DEG, endDeg(), READS_PER_STEP, SETTLE_SEC, STEP_SPEED_DEG_S, STEP_MAX_POWER, feedWheel == null ? "not configured" : FEED_WHEEL_RUNS ? "runs as in a match" : "off unless RT is held (and then only between passes)",
                PusherCheck.ARM_CENTER_DEG, Pusher.TICKS_PER_REV, Pusher.isZeroVerified() ? "checked" : "ASSUMED",
                counter == null ? "none" : !FAST_READING ? "usual (one sensor per 40 ms)" : String.format(Locale.US, "FAST (a read every loop, CS4 one of every %d, CS4 colour every 25 ms)", ElementCounter.SWEEP_CS4_EVERY),
                counter != null && FAST_READING && counter.cs4RateProblem() != null ? ", CS4 25 ms rate NOT set: " + counter.cs4RateProblem() : "", ElementCounter.describeBaselines()));
        StringBuilder cols = new StringBuilder("pass,step,arm_deg,phase,pusher_state,slots,pusher_deg");
        for (int i = 1; i <= N; i++) cols.append(String.format(Locale.US, ",cs%d_alpha,cs%d_dist,cs%d_r,cs%d_g,cs%d_b,cs%d_shift,cs%d_reads", i, i, i, i, i, i, i));
        RunLog.setSampler(cols.toString(), 1, this::sampleRow);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        ElapsedTime voltClock = new ElapsedTime(), stepClock = new ElapsedTime(), restClock = new ElapsedTime();
        Phase phase = Phase.IDLE;
        double baseTicks = pusher.getNearestHoldTicks();
        int passNo = 0, step = 0;
        int[] readsAtRest = new int[N];
        boolean restCounted = false;
        Pass pass = null, last = null;
        String note = "";

        while (opModeIsActive()) {
            pusher.update();
            if (battery != null && voltClock.seconds() > 0.5) {
                voltClock.reset();
                try {
                    pusher.setBatteryVolts(battery.getVoltage());
                } catch (RuntimeException ignored) {
                }
            }
            double armDeg = (pusher.getUnwrappedTicks() - baseTicks) * 360.0 / Pusher.TICKS_PER_REV;
            if (counter != null) {
                double a = pusher.getAngleDeg();
                counter.setArmNear(a <= 70.0 || a >= 290.0);   // CS4 may call what it sees the arm only with the arm near it (as in a match)
                if (FAST_READING) counter.setSweep(true);
                counter.update();
                if (counter.readSeq() != trackReadSeq) {   // a line for the read just made, as in the match opmodes
                    trackReadSeq = counter.readSeq();
                    for (String line : counter.readLines(pusher.isCalibrated() ? a : Double.NaN)) RunLog.event(line);
                }
            }
            boolean free = phase == Phase.IDLE;   // the intake and the feed wheel only run between passes: they would move the pollen off the arm's face
            boolean in = free && gamepad1.right_trigger > TRIGGER_THRESHOLD, out = free && gamepad1.left_trigger > TRIGGER_THRESHOLD;
            if (intake != null) {
                intake.setMode(out ? Intake.Mode.OUT : in ? Intake.Mode.IN : Intake.Mode.OFF);
                intake.update();
            }
            if (feedWheel != null) feedWheel.drive(in, out, false, free && (FEED_WHEEL_RUNS || in || out));

            if (gamepad1.xWasPressed()) {
                pusher.clearStall();
                RunLog.event("PUSHER fault cleared (X)");
            }
            if (pusher.isStalled() && phase != Phase.IDLE) {
                note = String.format(Locale.US, "STOPPED: the pusher stalled at %.1f deg (X clears it, Y takes the arm to the HOLD)", armDeg);
                RunLog.event("POSITION PASS " + passNo + " " + note);
                if (pass != null) last = finish(pass, passNo, "the pusher stalled", counter);
                pass = null;
                phase = Phase.IDLE;
            }
            if (gamepad1.bWasPressed() && phase != Phase.IDLE) {
                pusher.cancelMove();
                note = String.format(Locale.US, "stopped by B at %.1f deg (Y takes the arm to the HOLD)", armDeg);
                if (pass != null) last = finish(pass, passNo, "stopped by B", counter);
                pass = null;
                phase = Phase.IDLE;
            }
            if (gamepad1.yWasPressed() && phase == Phase.IDLE && pusher.isCalibrated() && !pusher.isStalled()) {
                RunLog.event(String.format(Locale.US, "TO THE HOLD (Y): the arm goes %s from %.1f deg to a HOLD", RETURN_FORWARD ? "forward" : "back", armDeg));
                pusher.startPositionMove(holdTicks(baseTicks, armDeg));
                phase = Phase.RETURNING;
                note = "";
            }
            if (gamepad1.aWasPressed()) {
                if (phase == Phase.STAGED) {
                    String refusal = counter == null ? "no track sensors" : START_GUARD ? startRefusal(counter) : null;
                    if (refusal != null) note = "A refused: " + refusal;
                    else {
                        passNo++;
                        step = 0;
                        pass = new Pass();
                        for (int i = 0; i < N; i++) pass.reads0[i] = counter.readCount(i);
                        note = "";
                        RunLog.event(String.format(Locale.US, "POSITION PASS %d started: element %s, arm %.1f deg from the HOLD (start angle %.0f), stack %s | %s", passNo, ELEMENT, armDeg, START_DEG, counter.slotsCompact(), counter.rawDetail()));
                        phase = Phase.READING;   // the first stop is the start angle itself
                        restClock.reset();
                        restCounted = false;
                    }
                } else if (phase != Phase.IDLE) note = "A ignored: the arm is moving or a pass is running (B stops it)";
                else if (counter == null || !pusher.isCalibrated()) note = "A ignored: the track sensors or the pusher are not ready";
                else if (pusher.isStalled()) note = "A ignored: the pusher stalled (X clears it)";
                else if (!pusher.isStopped() || Math.abs(pusher.getAnglePastHoldDeg()) > 4.0) note = String.format(Locale.US, "A ignored: the arm is not at rest at a HOLD (%.1f deg past it; Y takes it forward to one)", pusher.getAnglePastHoldDeg());
                else {
                    baseTicks = pusher.getNearestHoldTicks();
                    RunLog.event(String.format(Locale.US, "POSITION STAGE: the arm goes forward from the HOLD to %.0f deg and waits for the pollen", START_DEG));
                    pusher.startPositionMove(baseTicks + START_DEG * Pusher.TICKS_PER_REV / 360.0);
                    phase = Phase.STAGING;
                    note = "";
                }
            }

            if (phase == Phase.STAGING) {
                if (!pusher.isPositionMoveActive()) {
                    phase = Phase.STAGED;
                    note = String.format(Locale.US, "STAGED at %.1f deg: drop ONE pollen in so it rests under CS1 against the back of the feed ramp, hand OUT, then A", armDeg);
                    RunLog.event(String.format(Locale.US, "POSITION STAGED: the arm waits at %.1f deg (%s)", armDeg, pusher.getLastResult()));
                }
            } else if (phase == Phase.MOVING) {
                boolean late = stepClock.seconds() >= STEP_TIMEOUT_SEC;
                if (!pusher.isPositionMoveActive() || late) {
                    if (late && pusher.isPositionMoveActive()) pusher.cancelMove();
                    phase = Phase.READING;
                    restClock.reset();
                    restCounted = false;
                }
            } else if (phase == Phase.READING && pass != null && counter != null) {
                if (!restCounted && restClock.seconds() >= SETTLE_SEC) {
                    for (int i = 0; i < N; i++) readsAtRest[i] = counter.readCount(i);
                    restCounted = true;
                }
                boolean fresh = restCounted;
                for (int i = 0; fresh && i < N; i++) fresh = counter.readCount(i) - readsAtRest[i] >= READS_PER_STEP;
                if (fresh) {
                    boolean[] saw = new boolean[N];
                    for (int i = 0; i < N; i++) saw[i] = seesElement(counter, i);
                    pass.angle.add(armDeg);
                    pass.pollen.add(saw);
                    pass.armAtCs4.add(counter.slot(N - 1) == ElementCounter.Slot.PUSHER_ARM);
                    RunLog.event(String.format(Locale.US, "POSITION STEP pass %d step %d: arm %.1f deg (target %.1f) | pollen seen %s | %s", passNo, step, armDeg, START_DEG + step * STEP_DEG, sawText(saw), counter.rawDetail()));
                    double next = START_DEG + (step + 1) * STEP_DEG;
                    if (next > endDeg() + 1e-6) {
                        last = finish(pass, passNo, "the end angle is reached", counter);
                        pass = null;
                        RunLog.event(String.format(Locale.US, "POSITION PASS %d: the arm goes %s from %.1f deg to the HOLD", passNo, RETURN_FORWARD ? "forward" : "back", armDeg));
                        pusher.startPositionMove(holdTicks(baseTicks, armDeg));
                        phase = Phase.RETURNING;
                    } else {
                        step++;
                        pusher.startPositionMove(baseTicks + next * Pusher.TICKS_PER_REV / 360.0, STEP_SPEED_DEG_S, STEP_ACCEL_DEG_S2, STEP_MAX_POWER, STEP_TOL_DEG, STEP_DONE_SPEED_DEG_S);
                        stepClock.reset();
                        phase = Phase.MOVING;
                    }
                }
            } else if (phase == Phase.RETURNING) {
                if (!pusher.isPositionMoveActive()) {
                    RunLog.event(String.format(Locale.US, "AT THE HOLD: the arm is %.1f deg past the HOLD it started at (%s)", armDeg, pusher.getLastResult()));
                    phase = Phase.IDLE;
                }
            }

            logPass = passNo;
            logStep = step;
            logArm = armDeg;
            logPhase = phase.name();
            logState = String.valueOf(pusher.getState());
            logSlots = counter != null ? counter.slotsCompact() : "";
            logPusherDeg = pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN;
            RunLog.tick();

            telemetry.addData("Element / pass / step", "%s / %d / %d of %d   %s", ELEMENT, passNo, step, (int) Math.floor((endDeg() - START_DEG) / STEP_DEG), phase);
            telemetry.addData("Arm", "%.1f deg from the HOLD   pusher %s", armDeg, pusher.getState());
            if (counter == null) telemetry.addData("Track sensors", "not configured");
            else {
                boolean[] now = new boolean[N];
                for (int i = 0; i < N; i++) now[i] = seesElement(counter, i);
                String refusal = phase == Phase.STAGED && START_GUARD ? startRefusal(counter) : null;
                telemetry.addData("Track sensors", "%s   pollen seen %s%s", counter.stackString(), sawText(now), phase != Phase.STAGED ? "" : refusal == null ? "   READY: hand out, press A" : "   not ready: " + refusal);
            }
            if (!note.isEmpty()) telemetry.addLine(note);
            if (last != null) {
                telemetry.addLine("Last pass: " + last.result);
                for (int i = N - 1; i >= 0; i--) {
                    telemetry.addLine(String.format(Locale.US, "  CS%d  pollen seen from %s to %s   place %s", i + 1, Double.isNaN(last.arrive[i]) ? "the start" : String.format(Locale.US, "%.1f", last.arrive[i]),
                            Double.isNaN(last.depart[i]) ? "the end" : String.format(Locale.US, "%.1f", last.depart[i]), Double.isNaN(last.place[i]) ? "(not found)" : String.format(Locale.US, "%.1f deg", last.place[i])));
                }
            }
            telemetry.addLine("A stage, then start   B stop   Y arm to the HOLD   X clear a fault   RT intake + feed wheel IN   LT intake OUT (between passes)");
            telemetry.update();
        }
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        pusher.stopNow();
    }

    /** One sample row: the loop's state and each track sensor's latest raw values with its read count (so a repeated value can be told from a new read). */
    private String sampleRow() {
        StringBuilder s = new StringBuilder(String.format(Locale.US, "%d,%d,%.1f,%s,%s,%s,%.1f", logPass, logStep, logArm, logPhase, logState, logSlots, logPusherDeg));
        for (int i = 0; i < N; i++) {
            if (logCounter == null) {
                s.append(",,,,,,,");
                continue;
            }
            s.append(String.format(Locale.US, ",%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%d", logCounter.lastAlpha(i), logCounter.lastDistCm(i), logCounter.lastShare(i, 0), logCounter.lastShare(i, 1), logCounter.lastShare(i, 2),
                    logCounter.colorShift(i), logCounter.readCount(i)));
        }
        return s.toString();
    }

    /** True when sensor i's raw values look like the chosen ELEMENT (not the slot letter: that is debounced). The nectar tests are ElementCounter's own limits, applied to the raw shares. */
    private static boolean seesElement(ElementCounter c, int i) {
        double r = c.lastShare(i, 0), g = c.lastShare(i, 1), b = c.lastShare(i, 2);
        if (c.colorShift(i) < POLLEN_MIN_SHIFT) return false;
        switch (ELEMENT) {
            case RED_NECTAR:
                return r >= ElementCounter.RED_NECTAR_MIN_RED && r >= b - 0.01 && g <= ElementCounter.RED_NECTAR_MAX_GREEN && b < ElementCounter.RED_NECTAR_MAX_BLUE;
            case BLUE_NECTAR:
                return b >= ElementCounter.BLUE_NECTAR_MIN_BLUE && b - g >= ElementCounter.BLUE_NECTAR_MIN_BLUE_OVER_GREEN && r <= ElementCounter.BLUE_NECTAR_MAX_RED;
            default:
                return g >= POLLEN_GREEN_OVER_BLUE * b && r <= POLLEN_MAX_RED;
        }
    }

    private static ElementCounter.Slot elementSlot() {
        return ELEMENT == Element.RED_NECTAR ? ElementCounter.Slot.RED_NECTAR : ELEMENT == Element.BLUE_NECTAR ? ElementCounter.Slot.BLUE_NECTAR : ElementCounter.Slot.POLLEN;
    }

    private static String sawText(boolean[] saw) {
        StringBuilder s = new StringBuilder();
        for (boolean b : saw) s.append(b ? 'P' : '.');
        return s.toString();
    }

    /** The unwrapped ticks of the HOLD the arm returns to: the next one forward (RETURN_FORWARD; 4 deg of slack so an arm that sits at a HOLD stays there) or the one behind it. */
    private static double holdTicks(double baseTicks, double armDeg) {
        double turns = RETURN_FORWARD ? Math.ceil((armDeg - 4.0) / 360.0) : Math.floor((armDeg + 4.0) / 360.0);
        return baseTicks + Math.max(0.0, turns) * Pusher.TICKS_PER_REV;
    }

    /** Why A may not start the pass now, or null: one or two sensors see the pollen, CS4 is not one of them, and the others read empty or pollen (a hand reads as something else, or as a second pollen). */
    private static String startRefusal(ElementCounter c) {
        int seen = 0;
        if (!seesElement(c, 0)) return "CS1 does not see the " + ELEMENT + ": it must rest under CS1 against the back of the feed ramp";
        for (int i = 0; i < N; i++) {
            if (seesElement(c, i)) {
                seen++;
                if (i == N - 1) return "CS4 sees the element: it is too far along the track";
            } else if (c.slot(i) != ElementCounter.Slot.EMPTY && c.slot(i) != elementSlot()) {
                return String.format(Locale.US, "CS%d reads %s (a hand or something else in the track?)", i + 1, c.slot(i));
            }
        }
        if (seen == 0) return "no sensor sees the element yet";
        if (seen > 2) return "more than two sensors see the element (a second element, or a hand)";
        return null;
    }

    /** The first and last index of the longest unbroken run of true, or null. */
    private static int[] longestRun(List<Boolean> flags) {
        int[] best = null;
        int from = -1;
        for (int j = 0; j <= flags.size(); j++) {
            boolean on = j < flags.size() && flags.get(j);
            if (on && from < 0) from = j;
            if (!on && from >= 0) {
                if (best == null || j - from > best[1] - best[0] + 1) best = new int[]{from, j - 1};
                from = -1;
            }
        }
        return best;
    }

    /**
     * Works out a pass and logs it. For each sensor, the longest unbroken stretch of stops at which it saw the pollen: its ARRIVAL is halfway between the stop before the stretch and its first stop (NaN: seen from the
     * start), its DEPARTURE halfway between its last stop and the next (NaN: still seen at the end). The arm pushes the pollen, so CSn = CS4 + (arrival n - arrival 4); a sensor with no arrival (CS1, seen from the
     * start) uses its departure less the window (departure less arrival) the other sensors show. FACE (the arm's pushing face ahead of its centre) is CS4's place less the window less arrival 4.
     */
    private static Pass finish(Pass p, int passNo, String why, ElementCounter counter) {
        int stops = p.angle.size();
        StringBuilder detail = new StringBuilder();
        double windowSum = 0.0;
        int windows = 0;
        for (int i = 0; i < N; i++) {
            List<Boolean> flags = new ArrayList<>();
            for (boolean[] saw : p.pollen) flags.add(saw[i]);
            for (int j = 1; j < flags.size() - 1; j++) {   // one stop without the element between two with it is a flicker, not a departure
                if (!flags.get(j) && flags.get(j - 1) && flags.get(j + 1)) flags.set(j, Boolean.TRUE);
            }
            int[] run = longestRun(flags);
            p.arrive[i] = Double.NaN;
            p.depart[i] = Double.NaN;
            p.place[i] = Double.NaN;
            if (run != null && (run[1] - run[0] >= 1 || run[0] == 0)) {   // at least two stops in a row; one is enough when the pollen was there from the start (CS1: the arm touches it almost at once)
                if (run[1] + 1 < stops) p.depart[i] = (p.angle.get(run[1]) + p.angle.get(run[1] + 1)) / 2.0;
                if (run[0] > 0) p.arrive[i] = (p.angle.get(run[0] - 1) + p.angle.get(run[0])) / 2.0;
            }
            if (!Double.isNaN(p.arrive[i]) && !Double.isNaN(p.depart[i])) {
                windowSum += p.depart[i] - p.arrive[i];
                windows++;
            }
            detail.append(String.format(Locale.US, " | CS%d seen from %s to %s, window %s", i + 1, Double.isNaN(p.arrive[i]) ? "the start" : String.format(Locale.US, "%.1f", p.arrive[i]),
                    Double.isNaN(p.depart[i]) ? "the end" : String.format(Locale.US, "%.1f", p.depart[i]),
                    Double.isNaN(p.arrive[i]) || Double.isNaN(p.depart[i]) ? "-" : String.format(Locale.US, "%.1f", p.depart[i] - p.arrive[i])));
        }
        p.window = windows > 0 ? windowSum / windows : Double.NaN;
        int[] arm = longestRun(p.armAtCs4);
        if (arm != null) {
            p.armCentre = (p.angle.get(arm[0]) + p.angle.get(arm[1])) / 2.0;
            p.armWidth = p.angle.get(arm[1]) - p.angle.get(arm[0]);
        }
        String armText = arm == null ? "CS4 did not see the arm (the pass ends before the arm reaches it)" : String.format(Locale.US, "CS4 saw the arm centred at %.1f deg over %.0f deg (expected centre %.1f%s)", p.armCentre, p.armWidth,
                PusherCheck.ARM_CENTER_DEG, arm[1] == stops - 1 ? "; the pass ended while it was still seen" : "");
        double cs4 = PusherCheck.ARM_CENTER_DEG;
        double a4 = p.arrive[N - 1];
        if (Double.isNaN(a4)) {
            p.result = "CS4's arrival was not found (" + why + "): the pollen did not reach CS4, or CS4 never saw it";
        } else {
            p.face = Double.isNaN(p.window) ? Double.NaN : cs4 - p.window - a4;
            p.place[N - 1] = cs4;
            StringBuilder missing = new StringBuilder();
            for (int i = 0; i < N - 1; i++) {
                if (!Double.isNaN(p.arrive[i])) p.place[i] = cs4 + p.arrive[i] - a4;
                else if (!Double.isNaN(p.depart[i]) && !Double.isNaN(p.window)) p.place[i] = cs4 + p.depart[i] - p.window - a4;
                else missing.append(" CS").append(i + 1);
            }
            StringBuilder sb = new StringBuilder(String.format(Locale.US, "FACE %s", Double.isNaN(p.face) ? "not found" : String.format(Locale.US, "%.1f", p.face)));
            for (int i = 0; i < N - 1; i++) {
                sb.append(String.format(Locale.US, ", CS%d %s", i + 1, Double.isNaN(p.place[i]) ? "not found" : String.format(Locale.US, "%.1f%s", p.place[i], Double.isNaN(p.arrive[i]) ? " (from the departure)" : "")));
            }
            p.result = sb.append(String.format(Locale.US, " (CS4 %.1f)", cs4)).append(Double.isNaN(p.window) ? "" : String.format(Locale.US, ", window %.1f", p.window)).append(missing.length() > 0 ? "; missing:" + missing : "").toString();
        }
        RunLog.event(String.format(Locale.US, "POSITION PASS %d ended (%s) after %d stops%s", passNo, why, stops, detail));
        if (counter != null) {
            double sec = Math.max(1e-3, (System.nanoTime() - p.t0Ns) / 1e9);
            StringBuilder rate = new StringBuilder();
            for (int i = 0; i < N; i++) rate.append(String.format(Locale.US, "%sCS%d %.1f/s", i > 0 ? ", " : "", i + 1, (counter.readCount(i) - p.reads0[i]) / sec));
            RunLog.event(String.format(Locale.US, "POSITION RATE pass %d: reads per second over %.0f s: %s%s", passNo, sec, rate, counter.isSweep() ? " (fast reading)" : " (usual reading)"));
        }
        RunLog.event(String.format(Locale.US, "POSITION RESULT pass %d (%s, window expected about %.0f): %s | %s", passNo, ELEMENT, expectedWindow(), p.result, armText));
        return p;
    }
}
