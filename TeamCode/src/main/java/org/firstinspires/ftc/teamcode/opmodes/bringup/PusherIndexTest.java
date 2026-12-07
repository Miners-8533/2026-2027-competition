package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pusher Index Test (PROTOTYPE, branch flywheel-servo-prototype, 2026-11-15): turns the pusher a few degrees at a time with the flywheel spinning, to find WHERE EACH ELEMENT LEAVES, how far the pusher must turn
 * per element, and how the flywheel dips and recovers for one element at a time. The existing salvo logs cannot show it (one 400 deg sweep, the flywheel speed reads in 20 ticks/s steps, one element's dip is only
 * 20 to 60 ticks/s over about 60 ms). It is the measurement behind launching ONE element at a time (the user: the pusher can pause, the first element in is the first to launch), so the flywheel servo can take the
 * position of each element's type between them (specs/flywheel.md; MixedSalvo is what came of it).
 *
 * Procedure: load the track with the elements you want (the intake, RT toggles it; take the intake OFF before stepping), spin the flywheel (LB), and with the arm at HOLD (Y goes there and starts a new run) press A to
 * turn it STEP_DEG (15) at a time, or RB for AUTO RUN (a step every AUTO_PAUSE_SEC, only when the flywheel is back in its band, until the arm has turned AUTO_END_DEG). Each step logs the angle turned since the run's
 * start, the flywheel speed before, the lowest speed during the step and for POST_SEC after it (the DIP: an element that left in that step), and the speed after. Press X when you SEE an element leave (or note it
 * from the video): the log gets an EXIT line with the arm's angle. Film the launcher: the step lines (the angle at each pause) then say where the 1st, 2nd, 3rd and 4th element left.
 *
 * ALL ON GAMEPAD 1 (2026-11-15, user):
 *   A  step STEP_DEG      B  step COARSE_DEG      X  an element LEFT (mark)      Y  back to the nearest HOLD ahead and start a NEW RUN      RB  AUTO RUN on / off
 *   D-pad left  flywheel POSITION = POLLEN (the servo fly_pos; POLLEN at Start, the default)      D-pad right  flywheel POSITION = NECTAR      (not while a step is running)
 *   D-pad up / down  STEP_DEG +/- 1      LB  flywheel on / off (a FIXED 400 ticks/s: no adjustment)      RT  intake IN on / off      LT (hold)  intake OUT      Back  clear a pusher fault
 * The flywheel runs at FLYWHEEL_TICKS_PER_SEC = 400 and nothing changes it. The Flywheel's hold power (FEED_FORWARD 0.35) would keep the wheel near 800 and never let it come down to 400 (the CS Pass Study at 500: the
 * wheel only coasts down, so the launch band was never reached), so for this opmode the hold power is set to 90 percent of the power that holds 400 (400 / 2200) and the Flywheel's own value is put back when it ends.
 * The arm moves forward only (the same way as a salvo): never step it past where you want it, and keep your hands out of the launcher.
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Pusher Index Test", group = "Bring-up")
public class PusherIndexTest extends LinearOpMode {

    /** The flywheel speed while stepping, ticks/s: FIXED, no control changes it (user, 2026-11-15). */
    private static final double FLYWHEEL_TICKS_PER_SEC = 400.0;
    /** The hold power is this fraction of the power that holds the fixed speed (as in the CS Pass Study), so the wheel can come down to it. */
    private static final double HOLD_POWER_FRACTION = 0.90;
    public static double STEP_DEG = 15.0;
    public static double COARSE_DEG = 45.0;
    /** The power of a step (the pusher's seek); the salvo's own is 0.30. */
    public static double INDEX_POWER = 0.30;
    /** true: a step is a Pusher position move (PID_*, tuned by the Pusher Auto Tune opmode); false: the old threshold cut at INDEX_POWER (2026-11-15). */
    public static boolean USE_PID = true;
    /** Seconds after a step during which the lowest flywheel speed still counts toward that step (the element drops after the arm stops). */
    public static double POST_SEC = 0.5;
    /** AUTO RUN: seconds between the end of a step and the next one (after the flywheel is back in its band), and the total angle at which it stops. */
    public static double AUTO_PAUSE_SEC = 1.0;
    public static double AUTO_END_DEG = 420.0;
    public static double TRIGGER_THRESHOLD = 0.3;

    private static final class Step {
        int n;
        double fromDeg, toDeg, turned, before, min, after, seconds, commandedDeg, settledDeg, settledTurned;
        boolean done;
    }

    /** An angle difference wrapped to -180 .. 180 (the angle past HOLD jumps from +180 to -180). */
    private static double wrap(double d) {
        while (d > 180.0) d -= 360.0;
        while (d < -180.0) d += 360.0;
        return d;
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Pusher Index Test", hardwareMap);
        origFeedForward = Flywheel.FEED_FORWARD;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            Flywheel.FEED_FORWARD = origFeedForward;   // a static: left changed it would stay changed for the other opmodes until the app restarts
            RunLog.close();
        }
    }

    private double origFeedForward = Flywheel.FEED_FORWARD;
    private double logTurned, logPast, logVel, logTarget;
    private int logStep, logExits;
    private String logState = "", logPosition = "";

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.CONTINUE);
        pusher.setAutoCorrect(false);   // 2026-11-15: the Pusher's own auto-correct drove the arm on to the next HOLD whenever a step left it within 45 deg short of one (the 4th element came out at once); only the steps move the arm
        Flywheel fly = hardwareMap.tryGet(DcMotorEx.class, "fly_motor_enc") != null ? new Flywheel(hardwareMap) : null;
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);   // runs all the time like in a match (2026-12-05, user)
        FlywheelPosition position = FlywheelPosition.tryCreate(hardwareMap);   // the flywheel's pollen / nectar servo (the prototype), null when it is not in the configuration

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated (the saved zero: put the arm at HOLD or run a pusher check first)" : "NOT CALIBRATED: TICKS_PER_REV is not set");
            telemetry.addData("Flywheel", fly != null ? "present" : "not in the configuration (the dips cannot be measured)");
            telemetry.addData("Intake", intake != null ? "present" : "not in the configuration");
            telemetry.addData("Flywheel position servo", position == null ? "not in the configuration (" + FlywheelPosition.SERVO_NAME + ")" : position.isConfigured() ? "present: goes to POLLEN at Start (D-pad left pollen, D-pad right nectar)" : "present but its positions are not set");
            telemetry.addLine("Load the track, then Start. A step, B coarse step, X an element LEFT, Y new run at HOLD, RB auto run, LB flywheel, RT intake. Hands out of the launcher.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        origFeedForward = Flywheel.FEED_FORWARD;
        Flywheel.FEED_FORWARD = Math.max(0.0, Math.min(origFeedForward, HOLD_POWER_FRACTION * FLYWHEEL_TICKS_PER_SEC / Flywheel.OPEN_LOOP_TOP_SPEED));
        RunLog.event(String.format(Locale.US, "FLYWHEEL hold power %.3f (was %.3f) for the fixed %.0f ticks/s", Flywheel.FEED_FORWARD, origFeedForward, FLYWHEEL_TICKS_PER_SEC));
        if (position != null) position.set(FlywheelPosition.Element.POLLEN);   // the default
        RunLog.event(String.format(Locale.US, "SETUP pusher index test: FIXED flywheel speed %.0f, step %.0f deg (coarse %.0f), %s, TICKS_PER_REV %.1f", FLYWHEEL_TICKS_PER_SEC, STEP_DEG, COARSE_DEG, USE_PID ? String.format(Locale.US, "PID position moves (kP %.5f kD %.5f kV %.5f kS %.3f/%.3f, speed %.0f deg/s)", Pusher.PID_KP, Pusher.PID_KD, Pusher.PID_KV, Pusher.PID_KS_FWD, Pusher.PID_KS_REV, Pusher.PID_MAX_SPEED_DEG_S) : String.format(Locale.US, "threshold cut at %.2f power", INDEX_POWER), Pusher.TICKS_PER_REV));
        RunLog.setSampler("step,turned_deg,past_hold_deg,pusher_state,fly_vel,fly_target,exits,fly_pos", 1,
                () -> String.format(Locale.US, "%d,%.1f,%.1f,%s,%.0f,%.0f,%d,%s", logStep, logTurned, logPast, logState, logVel, logTarget, logExits, logPosition));

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        ElapsedTime voltClock = new ElapsedTime();
        boolean spinning = false, intakeOn = false, auto = false, prevTrigger = false;
        double startTicks = pusher.getUnwrappedTicks();
        int stepNo = 0, exits = 0;
        Step open = null;                 // the step whose flywheel dip is still being measured
        ElapsedTime sincePost = new ElapsedTime();
        ElapsedTime sinceStepEnd = new ElapsedTime();
        boolean wasMoving = false;
        List<Step> history = new ArrayList<>();
        final double setpoint = FLYWHEEL_TICKS_PER_SEC;
        RunLog.event(String.format(Locale.US, "RUN 1 starts at %.1f deg past HOLD", pusher.getAnglePastHoldDeg()));
        int run = 1;

        while (opModeIsActive()) {
            pusher.update();
            if (battery != null && voltClock.seconds() > 0.5) {
                voltClock.reset();
                try {
                    pusher.setBatteryVolts(battery.getVoltage());
                } catch (RuntimeException ignored) {
                }
            }
            if (fly != null) fly.update();
            if (intake != null) intake.update();

            if (gamepad1.backWasPressed()) pusher.clearStall();
            if (gamepad1.leftBumperWasPressed()) {
                spinning = !spinning;
                RunLog.event("FLYWHEEL " + (spinning ? "ON" : "off"));
            }
            if (gamepad1.dpadUpWasPressed()) STEP_DEG += 1.0;
            if (gamepad1.dpadDownWasPressed()) STEP_DEG = Math.max(1.0, STEP_DEG - 1.0);
            if (fly != null) fly.setTargetVelocity(spinning ? setpoint : 0.0);
            boolean trigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (trigger && !prevTrigger) intakeOn = !intakeOn;
            prevTrigger = trigger;
            if (intake != null) intake.setMode(gamepad1.left_trigger > TRIGGER_THRESHOLD ? Intake.Mode.OUT : intakeOn ? Intake.Mode.IN : Intake.Mode.OFF);
            if (feedWheel != null) feedWheel.drive(intake != null && intake.getMode() == Intake.Mode.IN, intake != null && intake.getMode() == Intake.Mode.OUT, false, true);

            boolean moving = pusher.getState() == Pusher.State.SEEK;
            double vel = fly != null ? fly.getVelocity() : 0.0;
            double turned = (pusher.getUnwrappedTicks() - startTicks) * 360.0 / Pusher.TICKS_PER_REV;

            // the open step: track the lowest speed during the step and POST_SEC after it
            if (open != null) {
                open.min = Math.min(open.min, vel);
                if (!open.done && wasMoving && !moving) {
                    open.done = true;
                    open.toDeg = pusher.getAnglePastHoldDeg();
                    open.turned = turned;
                    open.seconds = sincePost.seconds();
                    sincePost.reset();
                    sinceStepEnd.reset();
                } else if (open.done && sincePost.seconds() >= POST_SEC) {
                    open.after = vel;
                    // where the arm really came to rest (2026-11-15): the power is cut STOP_EARLY_DEG short and the arm coasts on, so the angle at the end of the move is not where it stays
                    open.settledDeg = pusher.getAnglePastHoldDeg();
                    open.settledTurned = turned;
                    RunLog.event(String.format(Locale.US, "STEP %d: commanded %.1f deg, from %.1f; power cut at %.1f; SETTLED at %.1f deg past HOLD (%.1f deg turned since the run's start) = moved %.1f deg, %+.1f from the target (coast %+.1f after the cut) in %.2f s | flywheel before %.0f, lowest %.0f (DIP %.0f), after %.0f, setpoint %.0f | exits marked %d | flywheel position %s",
                            open.n, open.commandedDeg, open.fromDeg, open.toDeg, open.settledDeg, open.settledTurned, wrap(open.settledDeg - open.fromDeg), wrap(open.settledDeg - open.fromDeg) - open.commandedDeg, wrap(open.settledDeg - open.toDeg), open.seconds, open.before, open.min, open.before - open.min, open.after, setpoint, exits, logPosition.isEmpty() ? "-" : logPosition));
                    if (USE_PID) RunLog.event("  pusher: " + pusher.getLastResult());
                    history.add(open);
                    if (history.size() > 14) history.remove(0);
                    open = null;
                }
            }
            wasMoving = moving;

            boolean ready = !moving && open == null && pusher.isStopped() && (fly == null || !spinning || fly.isInLaunchBand());
            double step = 0.0;
            if (gamepad1.aWasPressed()) step = STEP_DEG;
            if (gamepad1.bWasPressed()) step = COARSE_DEG;
            boolean toPollen = gamepad1.dpadLeftWasPressed(), toNectar = gamepad1.dpadRightWasPressed();
            if ((toPollen || toNectar) && position != null) {
                if (moving || open != null) RunLog.event("FLYWHEEL POSITION change ignored: a step is running or being measured");
                else position.set(toNectar ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);
            }
            if (gamepad1.rightBumperWasPressed()) {
                auto = !auto;
                RunLog.event("AUTO RUN " + (auto ? "ON" : "off"));
            }
            if (auto && ready && sinceStepEnd.seconds() >= AUTO_PAUSE_SEC) {
                if (turned >= AUTO_END_DEG) {
                    auto = false;
                    RunLog.event(String.format(Locale.US, "AUTO RUN done: the arm has turned %.0f deg", turned));
                } else {
                    step = STEP_DEG;
                }
            }
            if (step > 0.0) {
                if (!pusher.isStopped() || open != null) {
                    RunLog.event("STEP ignored: the previous step is still running or being measured");
                } else if (!pusher.isCalibrated()) {
                    RunLog.event("STEP ignored: the pusher is not calibrated");
                } else {
                    Step s = new Step();
                    s.n = ++stepNo;
                    s.fromDeg = pusher.getAnglePastHoldDeg();
                    s.commandedDeg = step;
                    s.before = fly != null ? fly.getFilteredVelocity() : 0.0;
                    s.min = vel;
                    double stepTarget = pusher.getUnwrappedTicks() + step * Pusher.TICKS_PER_REV / 360.0;
                    if (USE_PID) pusher.startPositionMove(stepTarget); else pusher.startSeek(stepTarget, INDEX_POWER);
                    sincePost.reset();
                    open = s;
                    logStep = s.n;
                }
            }
            if (gamepad1.xWasPressed()) {
                exits++;
                RunLog.event(String.format(Locale.US, "EXIT %d: an element LEFT with the arm at %.1f deg past HOLD (%.1f deg turned since the run's start, step %d, %s)", exits, pusher.getAnglePastHoldDeg(), turned, stepNo,
                        moving ? "during a step" : "at rest"));
            }
            if (gamepad1.yWasPressed()) {
                auto = false;
                pusher.hold();
                startTicks = pusher.getUnwrappedTicks();
                stepNo = 0;
                exits = 0;
                history.clear();
                open = null;
                run++;
                RunLog.event(String.format(Locale.US, "RUN %d: back to the nearest HOLD ahead (%.1f deg past HOLD now); the step and exit counts start again", run, pusher.getAnglePastHoldDeg()));
            }

            logTurned = turned;
            logPast = pusher.getAnglePastHoldDeg();
            logVel = vel;
            logTarget = spinning ? setpoint : 0.0;
            logExits = exits;
            logState = String.valueOf(pusher.getState());
            logPosition = position == null || position.target() == null ? "" : position.target().name();
            RunLog.tick();

            telemetry.addData("Run / step / exits", "%d / %d / %d", run, stepNo, exits);
            telemetry.addData("Pusher", "%s, %.1f deg past HOLD, %.1f deg turned since the run's start   %s", pusher.getState(), pusher.getAnglePastHoldDeg(), turned,
                    ready ? "READY for a step" : moving ? "STEPPING" : open != null ? "measuring the dip" : "waiting for the flywheel");
            telemetry.addData("Flywheel", fly == null ? "-" : "%s  %.0f of %.0f ticks/s (fixed)   %s", spinning ? "ON" : "off", vel, setpoint, fly.isInLaunchBand() ? "in the band" : "NOT in the band");
            telemetry.addData("Intake", intake == null ? "-" : intakeOn ? "IN (turn it OFF before stepping)" : "off");
            telemetry.addData("Flywheel position (D-pad left pollen, D-pad right nectar)", position == null ? "no servo in the configuration" : position.target() == null ? "not commanded" : position.target() + (position.isSettled() ? " (settled)" : " (moving)"));
            telemetry.addData("Step", "%.0f deg (coarse %.0f)   auto run %s (a step every %.1f s up to %.0f deg)", STEP_DEG, COARSE_DEG, auto ? "ON" : "off", AUTO_PAUSE_SEC, AUTO_END_DEG);
            for (Step h : history) {
                telemetry.addLine(String.format(Locale.US, "step %2d: %6.1f to %6.1f (turned %6.1f, cut at %6.1f)  flywheel %4.0f -> low %4.0f  DIP %3.0f  -> %4.0f", h.n, h.fromDeg, h.settledDeg, h.settledTurned, h.toDeg, h.before, h.min, h.before - h.min, h.after));
            }
            telemetry.addLine("A step, B coarse, X element LEFT, Y new run at HOLD, RB auto run, LB flywheel (400), D-pad left pollen, D-pad right nectar, D-pad up/down step size, RT intake, LT outtake, Back clear fault");
            telemetry.update();
        }
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        if (fly != null) {
            fly.setTargetVelocity(0.0);
            fly.update();
        }
        pusher.cancelMove();
    }
}
