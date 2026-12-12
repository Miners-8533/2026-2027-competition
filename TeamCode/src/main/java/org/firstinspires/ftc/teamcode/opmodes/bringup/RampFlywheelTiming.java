package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * RAMP AND FLYWHEEL TIMING (2026-12-07, the user): moves the ramp between STOWED and DEPLOYED and the flywheel between its POLLEN and NECTAR positions, so the movements can be filmed and timed frame by frame.
 * The video gives how long each move really takes, from the first frame of motion to the last; that replaces the timers the code assumes (Ramp.TRAVEL_SEC 0.8 s for both directions, no servo feedback;
 * FlywheelPosition.TRAVEL_TO_NECTAR_SEC 0.25 s and TRAVEL_TO_POLLEN_SEC 0.10 s, the user's own estimate of 2026-11-15). It uses the robot's own Ramp and FlywheelPosition classes, so the positions and the
 * direction are exactly the ones in use, and nothing else moves (no drive, no flywheel motor, no pusher, no intake).
 *
 * Gamepad 1 (no Start button, no stick buttons):
 *   A  ramp DEPLOY            B  ramp STOW            X  flywheel POLLEN            Y  flywheel NECTAR
 *   Left bumper   move what is selected ONCE to the other position (the ramp, the flywheel, or both at the same instant)
 *   Right bumper  start / stop the AUTOMATIC CYCLE: the selected mechanism moves to the other position every CYCLE_SEC
 *   D-pad up / down  choose what the left bumper and the cycle move: RAMP, FLYWHEEL, or BOTH
 *
 * Nothing moves at Start. The ramp is commanded STOWED when the opmode is built (as every test opmode does: the robot starts stowed); the flywheel servo is not commanded until the first X, Y or bumper, so
 * press X once and wait before the first filmed move: a first command from an unknown position is not a clean timing (the code itself waits for the longer time then).
 *
 * To time it from the video: film the ramp or the flywheel servo's wheel from the side, with something that shows the end positions. The AUTOMATIC CYCLE gives a regular series of moves (one every CYCLE_SEC,
 * each direction in turn), so the first frame of motion after a command and the last frame of motion can be read for many moves and averaged. For the delay between the command and the first motion, the
 * run's log has the time of every command (`TIMING CMD ... at t s`, seconds since the opmode started, with how long the servo call itself took); the video's own clock needs one shared moment, for
 * example the press of the button in view. The screen shows the last command and the seconds since it.
 *
 * The log (kind BRINGUP, "Ramp and Flywheel Timing") has one `TIMING CMD` line per command, and the flywheel's own `FLYWHEEL POSITION ->` line. Dashboard values: CYCLE_SEC, and the ramp and flywheel
 * positions in the Ramp (profile) and FlywheelPosition classes are the saved ones, unchanged here.
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Ramp and Flywheel Timing", group = "Bring-up")
public class RampFlywheelTiming extends LinearOpMode {

    /** Seconds between moves in the automatic cycle (each move goes to the other position). Longer than the slowest move, so each one finishes before the next starts. */
    public static double CYCLE_SEC = 3.0;

    private enum What { RAMP, FLYWHEEL, BOTH }

    private Ramp ramp;
    private FlywheelPosition flywheel;
    private int commandCount = 0;
    private String lastCommand = "none yet";
    private final ElapsedTime sinceLastCommand = new ElapsedTime();

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Ramp and Flywheel Timing", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ramp = new Ramp(hardwareMap);   // commands STOWED now: the robot starts stowed
        flywheel = FlywheelPosition.tryCreate(hardwareMap);   // commands nothing
        What what = What.BOTH;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpadUpWasPressed()) what = next(what, 1);
            if (gamepad1.dpadDownWasPressed()) what = next(what, -1);
            telemetry.addData("Ramp", ramp.isConfigured() ? "configured, commanded STOWED" : "NOT CONFIGURED (the positions are not measured): it will not move");
            telemetry.addData("Flywheel position servo", flywheel == null ? "NOT IN THE CONFIGURATION (" + FlywheelPosition.SERVO_NAME + "): it will not move"
                    : flywheel.isConfigured() ? "found, not commanded yet (press X at Start to set a known start)" : "NOT CONFIGURED (the positions are not measured)");
            telemetry.addData("Moves with the left bumper and the cycle (D-pad up / down)", what);
            telemetry.addLine("Nothing moves at Start. A deploy, B stow, X pollen, Y nectar, LB move once, RB cycle on / off.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP ramp and flywheel timing: ramp %s (TRAVEL_SEC %.2f), flywheel servo %s (to nectar %.2f s, to pollen %.2f s), CYCLE_SEC %.2f",
                ramp.isConfigured() ? "configured" : "NOT CONFIGURED", Ramp.TRAVEL_SEC, flywheel == null ? "ABSENT" : FlywheelPosition.SERVO_NAME,
                FlywheelPosition.TRAVEL_TO_NECTAR_SEC, FlywheelPosition.TRAVEL_TO_POLLEN_SEC, CYCLE_SEC));
        boolean cycling = false;
        ElapsedTime cycleTimer = new ElapsedTime();

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) what = next(what, 1);
            if (gamepad1.dpadDownWasPressed()) what = next(what, -1);

            if (gamepad1.aWasPressed()) deploy(true);
            if (gamepad1.bWasPressed()) deploy(false);
            if (gamepad1.xWasPressed()) flywheelTo(FlywheelPosition.Element.POLLEN);
            if (gamepad1.yWasPressed()) flywheelTo(FlywheelPosition.Element.NECTAR);

            boolean moveNow = gamepad1.leftBumperWasPressed();
            if (gamepad1.rightBumperWasPressed()) {
                cycling = !cycling;
                cycleTimer.reset();
                RunLog.event("TIMING CYCLE " + (cycling ? "ON" : "OFF") + " moving " + what + ", every " + CYCLE_SEC + " s");
            }
            if (cycling && cycleTimer.seconds() >= CYCLE_SEC) {
                moveNow = true;
                cycleTimer.reset();
            }
            if (moveNow) {
                // both commands in the same loop pass, ramp first: the two servo calls are about a millisecond apart
                if (what != What.FLYWHEEL) {
                    deploy(!ramp.isDeployedTarget());
                }
                if (what != What.RAMP) {
                    flywheelTo(flywheel != null && flywheel.target() == FlywheelPosition.Element.NECTAR ? FlywheelPosition.Element.POLLEN : FlywheelPosition.Element.NECTAR);
                }
            }

            telemetry.addData("Last command", lastCommand + "   (#" + commandCount + ", " + String.format(Locale.US, "%.2f", sinceLastCommand.seconds()) + " s ago)");
            telemetry.addData("Ramp", !ramp.isConfigured() ? "NOT CONFIGURED" : (ramp.isDeployedTarget() ? "DEPLOYED" : "STOWED") + (ramp.isSettled() ? " (the code counts it settled)" : " (moving by the code's timer)")
                    + String.format(Locale.US, "; assumed travel %.2f s", Ramp.TRAVEL_SEC));
            telemetry.addData("Flywheel position", flywheel == null ? "ABSENT" : flywheel.target() == null ? "not commanded yet (press X)"
                    : flywheel.target() + (flywheel.isSettled() ? " (the code counts it settled)" : " (moving by the code's timer)")
                    + String.format(Locale.US, "; assumed travel to nectar %.2f s, to pollen %.2f s", FlywheelPosition.TRAVEL_TO_NECTAR_SEC, FlywheelPosition.TRAVEL_TO_POLLEN_SEC));
            telemetry.addData("Left bumper and the cycle move (D-pad up / down)", what);
            telemetry.addData("Cycle (right bumper)", cycling ? String.format(Locale.US, "ON, next move in %.1f s", Math.max(0.0, CYCLE_SEC - cycleTimer.seconds())) : "off");
            telemetry.addLine("A deploy, B stow, X pollen, Y nectar, LB move once, RB cycle, D-pad up / down what moves");
            telemetry.update();
        }
        RunLog.event("TIMING END after " + commandCount + " commands");
    }

    private void deploy(boolean deploy) {
        if (!ramp.isConfigured()) {
            RunLog.event("TIMING CMD ignored: the ramp is not configured");
            return;
        }
        if (ramp.isPositionKnown() && ramp.isDeployedTarget() == deploy) {
            RunLog.event("TIMING no move: the ramp is already " + (deploy ? "DEPLOYED" : "STOWED"));
            return;
        }
        double at = RunLog.seconds();
        long t0 = System.nanoTime();
        if (deploy) ramp.deploy();
        else ramp.stow();
        double ms = (System.nanoTime() - t0) / 1e6;
        recorded("ramp " + (deploy ? "DEPLOY" : "STOW"), at, ms);
    }

    private void flywheelTo(FlywheelPosition.Element element) {
        if (flywheel == null || !flywheel.isConfigured()) {
            RunLog.event("TIMING CMD ignored: the flywheel position servo is absent or not configured");
            return;
        }
        if (flywheel.target() == element) {
            RunLog.event("TIMING no move: the flywheel is already at " + element);
            return;
        }
        double at = RunLog.seconds();
        long t0 = System.nanoTime();
        flywheel.set(element);
        double ms = (System.nanoTime() - t0) / 1e6;
        recorded("flywheel " + element, at, ms);
    }

    private void recorded(String text, double at, double callMs) {
        commandCount++;
        lastCommand = text;
        sinceLastCommand.reset();
        RunLog.event(String.format(Locale.US, "TIMING CMD #%d %s at %.3f s into the run (the servo call took %.2f ms)", commandCount, text, at, callMs));
    }

    private static What next(What w, int dir) {
        What[] all = What.values();
        return all[(w.ordinal() + dir + all.length) % all.length];
    }
}
