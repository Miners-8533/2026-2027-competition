package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
 * Track Sensor Position Study (2026-12-07, user: "build the bench opmode"): measures WHERE the track sensors CS1 to CS3 are, in arm degrees, and how far the arm's back is behind the arm's centre.
 * The load fit (tools/logs/load_fit.py, specs/load.md section 7.1) needs these to about 3 deg; only CS4's place is known (PusherCheck.ARM_CENTER_DEG 326.7), the logs leave the others 30 to 70 deg of room,
 * and CS1 to CS3 do not see the arm, so a pusher sweep cannot find them.
 *
 * THE METHOD: ONE POLLEN rests against the BACK of the arm (where a single element comes to rest, under CS4). The arm goes BACKWARD from the HOLD in small steps, so its back pushes the pollen back along the
 * track, past CS4, CS3, CS2 and CS1. At every stop all four sensors are read and logged. A sensor stops seeing the pollen when the pollen's front, which is the arm's back, has passed it: that arm angle is the
 * sensor's EDGE. The pollen moves with the arm, so the edges are as far apart as the sensors: CSn = 326.7 + (edge n - edge 4). CS4's own edge gives the GAP (the arm's back behind its centre): 360 + edge 4 - 326.7.
 * The sensors' places do not depend on the pusher's zero; the GAP does (the pass also logs where CS4 saw the arm itself, expected centred at -33.3 deg).
 *
 * PROCEDURE: track EMPTY, the arm at the HOLD (run a pusher check in another opmode first if the zero is only assumed). Put ONE pollen in and hold RT a moment so the intake and the feed wheel take it up to the arm
 * (CS4 must read P). Press A: the pass runs by itself (about 80 s), then the arm goes forward to the HOLD again. The pollen is left near the entrance: hold RT to send it up to the arm for the next pass.
 * Two or three passes that agree to a few degrees are a measurement; passes that differ mean the pollen did not stay on the arm's back. `python tools/logs/load_fit.py positions <log>` gives the result from the log.
 * The flywheel is never run and the arm never comes near it with the pollen. Keep hands out of the track while the arm moves.
 *
 * GAMEPAD 1:   A  start a pass (arm stopped at the HOLD)      B  stop the pass where it is      Y  arm forward to the HOLD      X  clear a pusher fault
 *              RT (hold)  intake and feed wheel IN      LT (hold)  intake OUT
 */
@Config
@TeleOp(name = "Track Sensor Position Study", group = "Bring-up")
public class TrackSensorPositionStudy extends LinearOpMode {

    /** One step of the arm, degrees (backward). The edges are found to half of this. */
    public static double STEP_DEG = 2.0;
    /** Where the pass ends, degrees from the HOLD it started at (negative = backward). At -206 the pollen's back end is about 14 deg short of the entrance (for a GAP of 20); CS1's edge is expected near -198. */
    public static double END_DEG = -206.0;
    /** Fresh reads of EACH sensor at a stop before it is logged (one sensor is read every 40 ms, so 3 is about half a second). */
    public static int READS_PER_STEP = 3;
    /** Seconds the arm must have been at rest before those reads are counted. */
    public static double SETTLE_SEC = 0.10;
    /** A step's motion: slow and weak, so the pollen is pushed and not knocked away. Arrived = within STEP_TOL_DEG and slower than STEP_DONE_SPEED_DEG_S; the angle logged is the one measured, not the target. */
    public static double STEP_SPEED_DEG_S = 60.0, STEP_ACCEL_DEG_S2 = 400.0, STEP_MAX_POWER = 0.35, STEP_TOL_DEG = 1.5, STEP_DONE_SPEED_DEG_S = 20.0;
    /** A step that has not arrived after this long is ended where it is (the reads are still taken). */
    public static double STEP_TIMEOUT_SEC = 1.5;
    /** The feed wheel runs as in a match (it turns whenever the intake is not running out). False keeps it still unless RT is held. */
    public static boolean FEED_WHEEL_RUNS = true;
    /** "This sensor sees the pollen", from the raw values so that the slot letters' debounce does not matter: a colour change of at least this, green at least this many times blue, red at most this. */
    public static double POLLEN_MIN_SHIFT = 0.05, POLLEN_GREEN_OVER_BLUE = 1.40, POLLEN_MAX_RED = 0.35;
    public static double TRIGGER_THRESHOLD = 0.3;

    private enum Phase { IDLE, MOVING, READING, RETURNING }

    private static final int N = ElementCounter.N;

    /** One pass: the arm angle of every stop and what each sensor saw there. */
    private static final class Pass {
        final List<Double> angle = new ArrayList<>();
        final List<boolean[]> pollen = new ArrayList<>();
        final List<Boolean> armAtCs4 = new ArrayList<>();
        final double[] edge = new double[N], seenFrom = new double[N];
        double armCentre = Double.NaN, armWidth = Double.NaN;
        String result = "";
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Track Sensor Position Study", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private int logPass, logStep;
    private double logArm;
    private String logState = "", logSlots = "", logPhase = "";

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.CONTINUE);
        pusher.setAutoCorrect(false);   // only this opmode's moves turn the arm: the Pusher's own nudge to a HOLD would undo a stop
        ElementCounter counter = ElementCounter.tryCreate(hardwareMap);
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", !pusher.isCalibrated() ? "NOT CALIBRATED: TICKS_PER_REV is not set" : Pusher.isZeroVerified() ? "zero checked in this app session" : "zero ASSUMED: the arm must be at the HOLD now (the sensors' places do not need it, the GAP does)");
            telemetry.addData("Track sensors CS1 to CS4", counter != null ? "present" : "NOT all configured: nothing can be measured");
            telemetry.addLine("Track EMPTY, arm at the HOLD. After Start: ONE pollen in, hold RT until CS4 reads P, then A.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP track sensor position study: step %.1f deg backward to %.0f deg, %d reads of each sensor per stop after %.2f s at rest, step speed %.0f deg/s power %.2f, feed wheel %s, CS4 at %.1f (PusherCheck.ARM_CENTER_DEG), TICKS_PER_REV %.1f, zero %s | %s",
                STEP_DEG, END_DEG, READS_PER_STEP, SETTLE_SEC, STEP_SPEED_DEG_S, STEP_MAX_POWER, feedWheel == null ? "not configured" : FEED_WHEEL_RUNS ? "runs as in a match" : "still unless RT is held",
                PusherCheck.ARM_CENTER_DEG, Pusher.TICKS_PER_REV, Pusher.isZeroVerified() ? "checked" : "ASSUMED", ElementCounter.describeBaselines()));
        RunLog.setSampler("pass,step,arm_deg,phase,pusher_state,slots", 1,
                () -> String.format(Locale.US, "%d,%d,%.1f,%s,%s,%s", logPass, logStep, logArm, logPhase, logState, logSlots));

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
                counter.update();
            }
            boolean in = gamepad1.right_trigger > TRIGGER_THRESHOLD, out = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            if (intake != null) {
                intake.setMode(out ? Intake.Mode.OUT : in ? Intake.Mode.IN : Intake.Mode.OFF);
                intake.update();
            }
            if (feedWheel != null) feedWheel.drive(in, out, false, FEED_WHEEL_RUNS || in || out);

            if (gamepad1.xWasPressed()) {
                pusher.clearStall();
                RunLog.event("PUSHER fault cleared (X)");
            }
            if (pusher.isStalled() && phase != Phase.IDLE) {
                note = String.format(Locale.US, "STOPPED: the pusher stalled at %.1f deg (X clears it, Y takes the arm to the HOLD)", armDeg);
                RunLog.event("POSITION PASS " + passNo + " " + note);
                if (pass != null) last = finish(pass, passNo, "the pusher stalled");
                pass = null;
                phase = Phase.IDLE;
            }
            if (gamepad1.bWasPressed() && phase != Phase.IDLE) {
                pusher.cancelMove();
                note = String.format(Locale.US, "stopped by B at %.1f deg (Y takes the arm to the HOLD)", armDeg);
                if (pass != null) last = finish(pass, passNo, "stopped by B");
                pass = null;
                phase = Phase.IDLE;
            }
            if (gamepad1.yWasPressed() && phase == Phase.IDLE && pusher.isCalibrated() && !pusher.isStalled()) {
                RunLog.event(String.format(Locale.US, "TO THE HOLD (Y): the arm goes forward from %.1f deg to the HOLD the pass started at", armDeg));
                pusher.startPositionMove(baseTicks);
                phase = Phase.RETURNING;
                note = "";
            }
            if (gamepad1.aWasPressed()) {
                if (phase != Phase.IDLE) note = "A ignored: a pass is running (B stops it)";
                else if (counter == null || !pusher.isCalibrated()) note = "A ignored: the track sensors or the pusher are not ready";
                else if (!pusher.isStopped() || Math.abs(pusher.getAnglePastHoldDeg()) > 4.0) note = String.format(Locale.US, "A ignored: the arm is not at rest at a HOLD (%.1f deg past it; Y takes it there)", pusher.getAnglePastHoldDeg());
                else {
                    baseTicks = pusher.getNearestHoldTicks();
                    armDeg = (pusher.getUnwrappedTicks() - baseTicks) * 360.0 / Pusher.TICKS_PER_REV;
                    passNo++;
                    step = 0;
                    pass = new Pass();
                    note = "";
                    RunLog.event(String.format(Locale.US, "POSITION PASS %d started: arm %.1f deg from the HOLD, stack %s, CS4 %s the pollen | %s", passNo, armDeg, counter.slotsCompact(),
                            seesPollen(counter, N - 1) ? "sees" : "DOES NOT SEE", counter.rawDetail()));
                    phase = Phase.READING;   // the first stop is the HOLD itself
                    restClock.reset();
                    restCounted = false;
                }
            }

            if (phase == Phase.MOVING) {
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
                    for (int i = 0; i < N; i++) saw[i] = seesPollen(counter, i);
                    pass.angle.add(armDeg);
                    pass.pollen.add(saw);
                    pass.armAtCs4.add(counter.slot(N - 1) == ElementCounter.Slot.PUSHER_ARM);
                    RunLog.event(String.format(Locale.US, "POSITION STEP pass %d step %d: arm %.1f deg (target %.1f) | pollen seen %s | %s", passNo, step, armDeg, -step * STEP_DEG, sawText(saw), counter.rawDetail()));
                    double next = -(step + 1) * STEP_DEG;
                    if (next < END_DEG - 1e-6) {
                        last = finish(pass, passNo, "the end angle is reached");
                        pass = null;
                        RunLog.event(String.format(Locale.US, "POSITION PASS %d: the arm goes forward from %.1f deg to the HOLD", passNo, armDeg));
                        pusher.startPositionMove(baseTicks);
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
                    RunLog.event(String.format(Locale.US, "AT THE HOLD: the arm is %.1f deg from it (%s)", armDeg, pusher.getLastResult()));
                    phase = Phase.IDLE;
                }
            }

            logPass = passNo;
            logStep = step;
            logArm = armDeg;
            logPhase = phase.name();
            logState = String.valueOf(pusher.getState());
            logSlots = counter != null ? counter.slotsCompact() : "";
            RunLog.tick();

            telemetry.addData("Pass / step", "%d / %d of %d   %s", passNo, step, (int) Math.floor(-END_DEG / STEP_DEG), phase);
            telemetry.addData("Arm", "%.1f deg from the HOLD   pusher %s", armDeg, pusher.getState());
            telemetry.addData("Track sensors", counter == null ? "not configured" : "%s   CS4 %s", counter.stackString(), seesPollen(counter, N - 1) ? "SEES THE POLLEN: ready for A" : "does not see a pollen (hold RT to send it up to the arm)");
            if (!note.isEmpty()) telemetry.addLine(note);
            if (last != null) {
                telemetry.addLine("Last pass: " + last.result);
                for (int i = N - 1; i >= 0; i--) {
                    telemetry.addLine(String.format(Locale.US, "  CS%d  pollen seen from %s to its edge at %s", i + 1, Double.isNaN(last.seenFrom[i]) ? "the start" : String.format(Locale.US, "%.1f", last.seenFrom[i]),
                            Double.isNaN(last.edge[i]) ? "(not found)" : String.format(Locale.US, "%.1f deg", last.edge[i])));
                }
            }
            telemetry.addLine("A start a pass   B stop   Y arm to the HOLD   X clear a fault   RT intake + feed wheel IN   LT intake OUT");
            telemetry.update();
        }
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        pusher.stopNow();
    }

    /** True when sensor i's raw values look like a pollen (not the slot letter: that is debounced). */
    private static boolean seesPollen(ElementCounter c, int i) {
        double r = c.lastShare(i, 0), g = c.lastShare(i, 1), b = c.lastShare(i, 2);
        return c.colorShift(i) >= POLLEN_MIN_SHIFT && g >= POLLEN_GREEN_OVER_BLUE * b && r <= POLLEN_MAX_RED;
    }

    private static String sawText(boolean[] saw) {
        StringBuilder s = new StringBuilder();
        for (boolean b : saw) s.append(b ? 'P' : '.');
        return s.toString();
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
     * Works out a pass and logs it. For each sensor, the longest unbroken stretch of stops at which it saw the pollen: its EDGE is halfway between the last stop of the stretch and the next stop (where the
     * arm's back has passed the sensor), and "seen from" is halfway between the stop before the stretch and its first stop (NaN: seen from the start). With all four edges: the GAP and the sensors' places.
     */
    private static Pass finish(Pass p, int passNo, String why) {
        int stops = p.angle.size();
        StringBuilder detail = new StringBuilder();
        boolean all = true;
        for (int i = 0; i < N; i++) {
            List<Boolean> flags = new ArrayList<>();
            for (boolean[] saw : p.pollen) flags.add(saw[i]);
            int[] run = longestRun(flags);
            p.edge[i] = Double.NaN;
            p.seenFrom[i] = Double.NaN;
            if (run != null && run[1] - run[0] >= 1) {   // at least two stops in a row
                if (run[1] + 1 < stops) p.edge[i] = (p.angle.get(run[1]) + p.angle.get(run[1] + 1)) / 2.0;
                if (run[0] > 0) p.seenFrom[i] = (p.angle.get(run[0] - 1) + p.angle.get(run[0])) / 2.0;
            }
            if (Double.isNaN(p.edge[i])) all = false;
            detail.append(String.format(Locale.US, " | CS%d seen from %s, edge %s, width %s", i + 1, Double.isNaN(p.seenFrom[i]) ? "the start" : String.format(Locale.US, "%.1f", p.seenFrom[i]),
                    Double.isNaN(p.edge[i]) ? "NOT FOUND" : String.format(Locale.US, "%.1f", p.edge[i]),
                    Double.isNaN(p.edge[i]) || Double.isNaN(p.seenFrom[i]) ? "-" : String.format(Locale.US, "%.1f", p.seenFrom[i] - p.edge[i])));
        }
        int[] arm = longestRun(p.armAtCs4);
        if (arm != null) {
            p.armCentre = (p.angle.get(arm[0]) + p.angle.get(arm[1])) / 2.0;
            p.armWidth = p.angle.get(arm[0]) - p.angle.get(arm[1]);
        }
        String armText = arm == null ? "CS4 did not see the arm" : String.format(Locale.US, "CS4 saw the arm centred at %.1f deg over %.0f deg (expected centre %.1f%s)", p.armCentre, p.armWidth,
                PusherCheck.ARM_CENTER_DEG - 360.0, arm[1] == stops - 1 ? "; the pass ended while it was still seen" : "");
        double cs4 = PusherCheck.ARM_CENTER_DEG;
        if (all) {
            p.result = String.format(Locale.US, "GAP %.1f, CS1 %.1f, CS2 %.1f, CS3 %.1f (CS4 %.1f)", 360.0 + p.edge[N - 1] - cs4, cs4 + p.edge[0] - p.edge[N - 1], cs4 + p.edge[1] - p.edge[N - 1], cs4 + p.edge[2] - p.edge[N - 1], cs4);
        } else {
            p.result = "not every sensor's edge was found (" + why + ")";
        }
        RunLog.event(String.format(Locale.US, "POSITION PASS %d ended (%s) after %d stops%s", passNo, why, stops, detail));
        RunLog.event(String.format(Locale.US, "POSITION RESULT pass %d: %s | %s", passNo, p.result, armText));
        return p;
    }
}
