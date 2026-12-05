package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MixedSalvo;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mixed Salvo Test (written 2026-12-05; builds, NOT run on the robot): fires the production mixed salvo ({@link MixedSalvo}) on a load typed in by hand. It is the same class the TeleOp will use, so what is tested here is what ships.
 * The load order is typed (the counter's order is not trusted for nectar yet): X pollen, B nectar, first in = first out. RB fires the whole salvo: the arm goes forward in one move per run of one type, stops only where the type changes, the servo and the
 * flywheel speed follow the type (the nectar speed is the pollen speed + NECTAR +), and the last move goes to FINISH. Afterwards D-pad left = every element scored, D-pad right = one missed (once per missed element).
 *
 *   X pollen, B nectar onto the load     Y clear the load (Back + Y: the arm to the nearest HOLD, forward or back)     RB fire the salvo     LB flywheel on / off     the load cannot change while a salvo runs
 *   RT intake toggle, LT (hold) outtake  D-pad left  every element scored     D-pad right  one missed     A cancels a running salvo
 *   BACK + D-pad up / down  choose a number     BACK + D-pad left / right  change it: FLYWHEEL (pollen speed), NECTAR + (added at the nectar position), MARGIN, OFFSET, FINISH
 * Procedure: the arm at HOLD (or within a few degrees: the load's HOLD is the nearest one) and the track empty, load by hand, Start, type the load, LB, then RB. Hands out of the launcher: the elements really fly.
 * The numbers start slow (750, +0) so the elements are not yeeted; the real ones are 1410 and +100 at the near-cell spots 4 to 6.
 */
@Config
@TeleOp(name = "Mixed Salvo Test", group = "Bring-up")
public class MixedSalvoTest extends LinearOpMode {

    public static double TRIGGER_THRESHOLD = 0.3;
    public static int MAX_ELEMENTS = 4;
    /** The flywheel and pusher currents are read this often (ms) so the log shows an element leaving. */
    public static double SIGNAL_REFRESH_MS = 40.0;

    private static final int P_SPEED = 0, P_NECTAR = 1, P_MARGIN = 2, P_OFFSET = 3, P_FINISH = 4;
    private static final String[] PARAM_NAME = {"FLYWHEEL (pollen) ticks/s", "NECTAR + ticks/s", "MARGIN deg", "OFFSET deg", "FINISH deg"};
    private static final double[] PARAM_STEP = {10.0, 10.0, 1.0, 1.0, 5.0};
    private static final double[] PARAM_MIN = {0.0, 0.0, 0.0, -60.0, 300.0};
    private static final double[] PARAM_MAX = {2200.0, 400.0, 60.0, 60.0, 720.0};
    /** Static: they survive a Stop and Start of the opmode, not a restart of the robot app. MARGIN and OFFSET are copied into {@link MixedSalvo} at the start and on each change. */
    private static final double[] PARAM = {750.0, 0.0, MixedSalvo.MARGIN_DEG, MixedSalvo.OFFSET_DEG, MixedSalvo.FINISH_DEG};
    private static int selected = P_SPEED;

    private final List<FlywheelPosition.Element> order = new ArrayList<>();
    private boolean spinning = false;
    private int missed = 0, loadNo = 0;
    private boolean fired = false, verdictGiven = false;
    private String lastResult = "-";
    private double logTurned, logVel, logTarget;
    private String logState = "", logPosition = "";

    private static double p(int i) {
        return PARAM[i];
    }

    private static String paramText(int i) {
        return String.format(Locale.US, "%s %.0f", PARAM_NAME[i], PARAM[i]);
    }

    private static String allParams() {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < PARAM.length; i++) s.append(i > 0 ? ", " : "").append(paramText(i));
        return s.toString();
    }

    private static void applyParams() {
        MixedSalvo.MARGIN_DEG = PARAM[P_MARGIN];
        MixedSalvo.OFFSET_DEG = PARAM[P_OFFSET];
        MixedSalvo.FINISH_DEG = PARAM[P_FINISH];
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Mixed Salvo Test", hardwareMap);
        double flyRefresh = Flywheel.CURRENT_REFRESH_MS, pusherRefresh = Pusher.CURRENT_DISPLAY_REFRESH_MS;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            Flywheel.CURRENT_REFRESH_MS = flyRefresh;
            Pusher.CURRENT_DISPLAY_REFRESH_MS = pusherRefresh;
            RunLog.close();
        }
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.CONTINUE);
        pusher.setAutoCorrect(false);   // only this opmode moves the arm
        Flywheel fly = hardwareMap.tryGet(DcMotorEx.class, "fly_motor_enc") != null ? new Flywheel(hardwareMap) : null;
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);   // runs all the time like in a match
        FlywheelPosition position = FlywheelPosition.tryCreate(hardwareMap);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        ElapsedTime voltClock = new ElapsedTime();
        boolean servoOk = position != null && position.isConfigured();
        applyParams();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated (the arm at HOLD, the track empty)" : "NOT CALIBRATED: TICKS_PER_REV is not set");
            telemetry.addData("Flywheel", fly != null ? "present" : "NOT in the configuration");
            telemetry.addData("Flywheel position servo", servoOk ? "present" : "MISSING or its positions are not set (" + FlywheelPosition.SERVO_NAME + ")");
            telemetry.addLine("Load by hand, Start, type the load (X pollen, B nectar), LB flywheel, then RB. Hands out of the launcher.");
            telemetry.update();
        }
        if (isStopRequested() || fly == null || !servoOk || !pusher.isCalibrated()) return;
        MixedSalvo salvo = new MixedSalvo(pusher, fly, position);
        Flywheel.CURRENT_REFRESH_MS = SIGNAL_REFRESH_MS;
        Pusher.CURRENT_DISPLAY_REFRESH_MS = SIGNAL_REFRESH_MS;
        RunLog.started();
        RunLog.setSampler("state,group,turned_deg,fly_vel,fly_target,fly_pos", 1,
                () -> String.format(Locale.US, "%s,%d,%.1f,%.0f,%.0f,%s", logState, salvo.getGroup(), logTurned, logVel, logTarget, logPosition));
        RunLog.event(String.format(Locale.US, "SETUP mixed salvo test: model C pollen %.1f, C nectar %.1f, w pollen %.1f, w nectar %.1f, on the arm %.1f shorter | %s | arm %.1f deg past HOLD",
                MixedSalvo.C_POLLEN_DEG, MixedSalvo.C_NECTAR_DEG, MixedSalvo.W_POLLEN_DEG, MixedSalvo.W_NECTAR_DEG, MixedSalvo.ON_ARM_SHORTER_DEG, allParams(), pusher.getAnglePastHoldDeg()));
        position.set(FlywheelPosition.Element.NECTAR);   // the servo has no signal between opmodes; nothing jams at the nectar position
        boolean intakeOn = false, prevTrigger = false, goingHold = false;

        while (opModeIsActive()) {
            pusher.update();
            if (battery != null && voltClock.seconds() > 0.5) {
                voltClock.reset();
                try {
                    pusher.setBatteryVolts(battery.getVoltage());
                } catch (RuntimeException ignored) {
                }
            }
            fly.update();
            if (intake != null) intake.update();

            boolean back = gamepad1.back;
            boolean aEdge = gamepad1.aWasPressed(), xEdge = gamepad1.xWasPressed(), bEdge = gamepad1.bWasPressed(), yEdge = gamepad1.yWasPressed();
            boolean lbEdge = gamepad1.leftBumperWasPressed(), rbEdge = gamepad1.rightBumperWasPressed();
            boolean upEdge = gamepad1.dpadUpWasPressed(), downEdge = gamepad1.dpadDownWasPressed(), leftEdge = gamepad1.dpadLeftWasPressed(), rightEdge = gamepad1.dpadRightWasPressed();
            if (gamepad1.backWasPressed()) pusher.clearStall();
            boolean running = salvo.isActive();
            double pollenSpeed = p(P_SPEED), nectarSpeed = p(P_SPEED) + p(P_NECTAR);

            // the numbers (Back + D-pad), only between salvos
            if (back) {
                if (upEdge) selected = (selected + PARAM.length - 1) % PARAM.length;
                if (downEdge) selected = (selected + 1) % PARAM.length;
                if (leftEdge || rightEdge) {
                    if (running) {
                        RunLog.event("NUMBER change ignored: a salvo is running");
                    } else {
                        double v = PARAM[selected] + (rightEdge ? 1.0 : -1.0) * PARAM_STEP[selected];
                        PARAM[selected] = Math.max(PARAM_MIN[selected], Math.min(PARAM_MAX[selected], Math.round(v * 100.0) / 100.0));
                        applyParams();
                        RunLog.event("NUMBER " + paramText(selected) + " | " + allParams());
                    }
                }
            }

            // the flywheel and the intake
            if (lbEdge) {
                spinning = !spinning;
                RunLog.event("FLYWHEEL " + (spinning ? "ON" : "off") + String.format(Locale.US, " (pollen %.0f, nectar %.0f ticks/s)", pollenSpeed, nectarSpeed));
            }
            if (!running) {
                // between salvos the servo and the speed follow the front element of the typed load (pollen when none): nothing waits for them at the start
                FlywheelPosition.Element first = order.isEmpty() ? FlywheelPosition.Element.NECTAR : order.get(0);
                if (!goingHold) position.set(first);
                fly.setTargetVelocity(spinning ? (first == FlywheelPosition.Element.NECTAR ? nectarSpeed : pollenSpeed) : 0.0);
            } else if (!spinning) {
                salvo.cancel("the flywheel was turned off");
                fly.setTargetVelocity(0.0);
            }
            boolean trigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (trigger && !prevTrigger) intakeOn = !intakeOn;
            prevTrigger = trigger;
            if (intake != null) intake.setMode(gamepad1.left_trigger > TRIGGER_THRESHOLD ? Intake.Mode.OUT : intakeOn ? Intake.Mode.IN : Intake.Mode.OFF);
            if (feedWheel != null) feedWheel.drive(intake != null && intake.getMode() == Intake.Mode.IN, intake != null && intake.getMode() == Intake.Mode.OUT, false, true);

            // the load
            if (xEdge || bEdge) {
                if (running) {
                    RunLog.event("LOAD not changed: a salvo is running");
                } else if (fired && !verdictGiven) {
                    RunLog.event("LOAD not changed: give the verdict for the last salvo first (D-pad left = every element scored, right = one missed), or Y clears it");
                } else if (order.size() >= MAX_ELEMENTS) {
                    RunLog.event("LOAD is full (" + MAX_ELEMENTS + "): Y clears it");
                } else {
                    if (fired) {
                        order.clear();
                        fired = false;
                    }
                    order.add(xEdge ? FlywheelPosition.Element.POLLEN : FlywheelPosition.Element.NECTAR);
                }
            }
            if (yEdge) {
                if (running) {
                    RunLog.event("Y ignored: a salvo is running (A cancels it)");
                } else if (back) {
                    pusher.startPositionMove(pusher.getNearestHoldTicks());
                    goingHold = true;
                    RunLog.event(String.format(Locale.US, "GO TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD", pusher.getAnglePastHoldDeg()));
                } else {
                    RunLog.event("LOAD cleared (" + (order.isEmpty() ? "empty" : MixedSalvo.letters(order)) + ")");
                    order.clear();
                    fired = false;
                    verdictGiven = false;
                }
            }
            if (goingHold && !pusher.isPositionMoveActive()) {
                goingHold = false;
                RunLog.event(String.format(Locale.US, "GO TO HOLD done: the arm is %.1f deg past a HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
            }
            if (aEdge && running) salvo.cancel("A pressed");

            // the salvo
            if (rbEdge) {
                if (running || goingHold) {
                    RunLog.event("RB ignored: the arm is busy");
                } else if (!spinning) {
                    RunLog.event("RB refused: the flywheel is off (LB)");
                } else if (order.isEmpty()) {
                    RunLog.event("RB refused: type the load first (X pollen, B nectar)");
                } else if (fired) {
                    RunLog.event("RB refused: this load was fired; Y for a new one");
                } else if (!fly.isInLaunchBand()) {
                    RunLog.event(String.format(Locale.US, "RB refused: the flywheel is not in its band yet (%.0f ticks/s, %s)", fly.getVelocity(), fly.launchBandState()));
                } else {
                    String why = salvo.start(order, pollenSpeed, nectarSpeed);
                    if (why != null) {
                        RunLog.event("RB refused: " + why);
                    } else {
                        loadNo++;
                        fired = true;
                        verdictGiven = false;
                        missed = 0;
                    }
                }
            }
            boolean wasRunning = running;
            salvo.update(pollenSpeed, nectarSpeed);
            if (wasRunning && !salvo.isActive()) {
                lastResult = String.format(Locale.US, "load %d %s: %s", loadNo, MixedSalvo.letters(order), salvo.getResult());
                RunLog.event("VERDICT: D-pad left = every element scored, D-pad right = one missed (once per missed element)");
            }

            // the verdict
            if ((leftEdge || rightEdge) && !back) {
                if (fired && !salvo.isActive()) {
                    if (rightEdge) missed++;
                    verdictGiven = true;
                    RunLog.event(String.format(Locale.US, "VERDICT load %d %s: %s", loadNo, MixedSalvo.letters(order), leftEdge ? "EVERY element scored" : missed + " element(s) MISSED so far"));
                    lastResult += leftEdge ? " | ALL SCORED" : " | missed " + missed;
                } else {
                    RunLog.event("D-pad ignored: no finished salvo to give a verdict on");
                }
            }
            if (downEdge && !back) RunLog.event(String.format(Locale.US, "NOTE (D-pad down): arm %.1f deg past a HOLD, state %s", pusher.getAnglePastHoldDeg(), salvo.getState()));
            if (upEdge && !back) RunLog.event("NOTE (D-pad up): nothing to toggle here, the servo follows the load");

            logTurned = pusher.getAnglePastHoldDeg();
            logState = salvo.getState() + "/" + pusher.getState();
            logVel = fly.getVelocity();
            logTarget = fly.getTargetVelocity();
            logPosition = position.target() == null ? "" : position.target().name();
            RunLog.tick();

            telemetry.addData("LOAD (first out first)", order.isEmpty() ? "(empty: X pollen, B nectar)" : MixedSalvo.letters(order) + (fired ? "   FIRED" : ""));
            telemetry.addData("Salvo", salvo.isActive() ? String.format(Locale.US, "RUNNING group %d of %d (%s)", salvo.getGroup() + 1, salvo.getGroupCount(), salvo.currentType()) : salvo.getState().toString());
            telemetry.addData("Servo", "%s%s", position.target(), position.isSettled() ? "" : " (moving)");
            telemetry.addData("Arm", "%.1f deg past the nearest HOLD   %s", pusher.getAnglePastHoldDeg(), pusher.getState());
            telemetry.addData("Flywheel", "%s %.0f of %.0f ticks/s   %s", spinning ? "ON" : "off", fly.getVelocity(), fly.getTargetVelocity(), fly.isInLaunchBand() ? "in the band" : "NOT in the band");
            telemetry.addData("Last salvo", lastResult);
            telemetry.addData("Number (Back + D-pad)", "> %s", paramText(selected));
            telemetry.addData("All numbers", allParams());
            telemetry.addLine("X pollen, B nectar, Y clear (Back + Y arm to HOLD) | RB fire, A cancel | LB flywheel | D-pad left = all scored, right = one missed | RT intake, LT out");
            telemetry.update();
        }
        salvo.cancel("the opmode stopped");
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        fly.setTargetVelocity(0.0);
        fly.update();
        pusher.cancelMove();
    }
}
