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
 * Mixed Salvo Test (written 2026-12-05; builds, NOT run on the robot): fires the production mixed salvo ({@link MixedSalvo}) on a load labelled by hand. It is the same class the TeleOp will use, so what is tested here is what ships.
 *
 * ONE LOOP (2026-12-05, user: "too much granularity on the controls: it should intake at start, then after I label, a single button to launch them all and back to hold, then intake back on"):
 *   INTAKE   the intake runs from Start. Label each element as it goes in: X pollen, B nectar (first in = first out). Y clears the labels.
 *   RB       the one button: the intake stops, the flywheel spins up for the first element's type, and when it is in its band the salvo runs: the arm goes forward in one move per run of one type, stops only where the type changes,
 *            the servo and the flywheel speed follow the type (the nectar speed is the pollen speed + NECTAR +), and the last move goes to FINISH. Then the arm goes back to the nearest HOLD, the flywheel stops,
 *            the labels clear and the intake runs again.
 * Other buttons (all optional): A cancels a running salvo (the arm stays where it is and the test waits for BACK + Y); BACK + Y sends the arm to the nearest HOLD and starts the intake again; LB pre-spins the flywheel (saves the spin-up wait);
 * RT turns the intake off / on, LT (hold) outtake; D-pad left = the last salvo scored every element, D-pad right = one missed (once per missed element), only for the log; BACK + D-pad up / down choose a number, BACK + D-pad left / right change it
 * (FLYWHEEL pollen speed, NECTAR +, MARGIN, OFFSET, FINISH), between salvos.
 * Procedure: the arm at HOLD (or within a few degrees: the load's HOLD is the nearest one) and the track empty, Start, feed the elements in with the intake and label each. Hands out of the launcher: the elements really fly.
 * The numbers start slow (750, +0) so the elements are not yeeted; the real ones are 1410 and +100 at the near-cell spots 4 to 6.
 */
@Config
@TeleOp(name = "Mixed Salvo Test", group = "Bring-up")
public class MixedSalvoTest extends LinearOpMode {

    public static double TRIGGER_THRESHOLD = 0.3;
    public static int MAX_ELEMENTS = 4;
    /** The flywheel and pusher currents are read this often (ms) so the log shows an element leaving. */
    public static double SIGNAL_REFRESH_MS = 40.0;
    /** RB waits this long for the flywheel's band (and the servo) before it gives up and goes back to the intake. */
    public static double SPINUP_TIMEOUT_SEC = 6.0;

    private static final int P_SPEED = 0, P_NECTAR = 1, P_MARGIN = 2, P_OFFSET = 3, P_FINISH = 4;
    private static final String[] PARAM_NAME = {"FLYWHEEL (pollen) ticks/s", "NECTAR + ticks/s", "MARGIN deg", "OFFSET deg", "FINISH deg"};
    private static final double[] PARAM_STEP = {10.0, 10.0, 1.0, 1.0, 5.0};
    private static final double[] PARAM_MIN = {0.0, 0.0, 0.0, -60.0, 300.0};
    private static final double[] PARAM_MAX = {2200.0, 400.0, 60.0, 60.0, 720.0};
    /** Static: they survive a Stop and Start of the opmode, not a restart of the robot app. MARGIN, OFFSET and FINISH are copied into {@link MixedSalvo} at the start and on each change. */
    private static final double[] PARAM = {750.0, 0.0, MixedSalvo.MARGIN_DEG, MixedSalvo.OFFSET_DEG, MixedSalvo.FINISH_DEG};
    private static int selected = P_SPEED;

    private enum Flow { INTAKE, SPINUP, SALVO, RETURN, HALTED }

    private final List<FlywheelPosition.Element> order = new ArrayList<>();
    private Flow flow = Flow.INTAKE;
    private boolean spinning = false;
    private int missed = 0, loadNo = 0;
    private boolean fired = false, verdictGiven = false;
    private String lastResult = "-", lastLoad = "";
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
        ElapsedTime voltClock = new ElapsedTime(), spinClock = new ElapsedTime();
        boolean servoOk = position != null && position.isConfigured();
        applyParams();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated (the arm at HOLD, the track empty)" : "NOT CALIBRATED: TICKS_PER_REV is not set");
            telemetry.addData("Flywheel", fly != null ? "present" : "NOT in the configuration");
            telemetry.addData("Flywheel position servo", servoOk ? "present" : "MISSING or its positions are not set (" + FlywheelPosition.SERVO_NAME + ")");
            telemetry.addLine("Start: the intake runs. Label each element (X pollen, B nectar), then RB launches them all. Hands out of the launcher.");
            telemetry.update();
        }
        if (isStopRequested() || fly == null || !servoOk || !pusher.isCalibrated()) return;
        MixedSalvo salvo = new MixedSalvo(pusher, fly, position);
        Flywheel.CURRENT_REFRESH_MS = SIGNAL_REFRESH_MS;
        Pusher.CURRENT_DISPLAY_REFRESH_MS = SIGNAL_REFRESH_MS;
        RunLog.started();
        RunLog.setSampler("flow,state,group,turned_deg,fly_vel,fly_target,fly_pos", 1,
                () -> String.format(Locale.US, "%s,%s,%d,%.1f,%.0f,%.0f,%s", flow, logState, salvo.getGroup(), logTurned, logVel, logTarget, logPosition));
        RunLog.event(String.format(Locale.US, "SETUP mixed salvo test: model C pollen %.1f, C nectar %.1f, w pollen %.1f, w nectar %.1f, on the arm %.1f shorter | %s | arm %.1f deg past HOLD",
                MixedSalvo.C_POLLEN_DEG, MixedSalvo.C_NECTAR_DEG, MixedSalvo.W_POLLEN_DEG, MixedSalvo.W_NECTAR_DEG, MixedSalvo.ON_ARM_SHORTER_DEG, allParams(), pusher.getAnglePastHoldDeg()));
        position.set(FlywheelPosition.Element.NECTAR);   // the servo has no signal between opmodes; nothing jams at the nectar position
        boolean intakeOn = true, prevTrigger = false;
        RunLog.event("INTAKE on from the start: label each element (X pollen, B nectar), then RB launches them all");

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
            double pollenSpeed = p(P_SPEED), nectarSpeed = p(P_SPEED) + p(P_NECTAR);
            FlywheelPosition.Element first = order.isEmpty() ? FlywheelPosition.Element.NECTAR : order.get(0);
            double firstSpeed = first == FlywheelPosition.Element.NECTAR ? nectarSpeed : pollenSpeed;

            // the numbers (Back + D-pad), only while the intake runs (between salvos)
            if (back && (upEdge || downEdge || leftEdge || rightEdge)) {
                if (upEdge) selected = (selected + PARAM.length - 1) % PARAM.length;
                if (downEdge) selected = (selected + 1) % PARAM.length;
                if (leftEdge || rightEdge) {
                    if (flow != Flow.INTAKE) {
                        RunLog.event("NUMBER change ignored: a salvo is running (" + flow + ")");
                    } else {
                        double v = PARAM[selected] + (rightEdge ? 1.0 : -1.0) * PARAM_STEP[selected];
                        PARAM[selected] = Math.max(PARAM_MIN[selected], Math.min(PARAM_MAX[selected], Math.round(v * 100.0) / 100.0));
                        applyParams();
                        RunLog.event("NUMBER " + paramText(selected) + " | " + allParams());
                    }
                }
            }

            // the labels (INTAKE only)
            if (xEdge || bEdge) {
                if (flow != Flow.INTAKE) {
                    RunLog.event("LABEL ignored: a salvo is running (" + flow + ")");
                } else if (order.size() >= MAX_ELEMENTS) {
                    RunLog.event("LABELS are full (" + MAX_ELEMENTS + "): Y clears them");
                } else {
                    order.add(xEdge ? FlywheelPosition.Element.POLLEN : FlywheelPosition.Element.NECTAR);
                    RunLog.event("LABEL " + MixedSalvo.letters(order));
                }
            }
            if (yEdge) {
                if (back) {
                    if (flow == Flow.INTAKE || flow == Flow.HALTED) {
                        order.clear();
                        spinning = false;
                        RunLog.event(String.format(Locale.US, "GO TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD, labels cleared", pusher.getAnglePastHoldDeg()));
                        pusher.startPositionMove(pusher.getNearestHoldTicks());
                        flow = Flow.RETURN;
                    } else {
                        RunLog.event("BACK + Y ignored: a salvo is running (" + flow + ")");
                    }
                } else if (flow == Flow.INTAKE) {
                    RunLog.event("LABELS cleared (" + (order.isEmpty() ? "empty" : MixedSalvo.letters(order)) + ")");
                    order.clear();
                } else {
                    RunLog.event("Y ignored: a salvo is running (" + flow + ")");
                }
            }

            // the pre-spin and the intake switches
            if (lbEdge && flow == Flow.INTAKE) {
                spinning = !spinning;
                RunLog.event("FLYWHEEL pre-spin " + (spinning ? "ON" : "off") + String.format(Locale.US, " (pollen %.0f, nectar %.0f ticks/s)", pollenSpeed, nectarSpeed));
            }
            boolean trigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (trigger && !prevTrigger) intakeOn = !intakeOn;
            prevTrigger = trigger;

            // the one button
            if (rbEdge) {
                if (flow != Flow.INTAKE) {
                    RunLog.event("RB ignored: a salvo is running (" + flow + ")");
                } else if (order.isEmpty()) {
                    RunLog.event("RB refused: label the elements first (X pollen, B nectar)");
                } else {
                    RunLog.event(String.format(Locale.US, "LAUNCH ALL: load %s, the intake stops, the flywheel spins up for %s (%.0f ticks/s), arm %.1f deg past the nearest HOLD", MixedSalvo.letters(order), first, firstSpeed, pusher.getAnglePastHoldDeg()));
                    spinning = true;
                    spinClock.reset();
                    flow = Flow.SPINUP;
                }
            }

            // the flow
            switch (flow) {
                case INTAKE:
                    position.set(spinning && !order.isEmpty() ? first : FlywheelPosition.Element.NECTAR);
                    fly.setTargetVelocity(spinning ? firstSpeed : 0.0);
                    break;
                case SPINUP:
                    position.set(first);
                    fly.setTargetVelocity(firstSpeed);
                    if (position.isSettled() && fly.isInLaunchBand()) {
                        String why = salvo.start(order, pollenSpeed, nectarSpeed);
                        if (why != null) {
                            RunLog.event("LAUNCH ALL refused: " + why + "; back to the intake");
                            spinning = false;
                            flow = Flow.INTAKE;
                        } else {
                            loadNo++;
                            fired = true;
                            verdictGiven = false;
                            missed = 0;
                            lastLoad = MixedSalvo.letters(order);
                            flow = Flow.SALVO;
                        }
                    } else if (spinClock.seconds() > SPINUP_TIMEOUT_SEC) {
                        RunLog.event(String.format(Locale.US, "LAUNCH ALL stopped: the flywheel did not reach its band in %.0f s (%.0f of %.0f ticks/s, %s); back to the intake, the labels are kept", SPINUP_TIMEOUT_SEC, fly.getVelocity(), firstSpeed, fly.launchBandState()));
                        spinning = false;
                        flow = Flow.INTAKE;
                    }
                    break;
                case SALVO:
                    if (aEdge) salvo.cancel("A pressed");
                    salvo.update(pollenSpeed, nectarSpeed);
                    if (!salvo.isActive()) {
                        lastResult = String.format(Locale.US, "load %d %s: %s", loadNo, lastLoad, salvo.getResult());
                        spinning = false;
                        fly.setTargetVelocity(0.0);
                        if (salvo.getState() == MixedSalvo.State.DONE) {
                            RunLog.event(String.format(Locale.US, "BACK TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD, the flywheel stops", pusher.getAnglePastHoldDeg()));
                            pusher.startPositionMove(pusher.getNearestHoldTicks());
                            flow = Flow.RETURN;
                        } else {
                            RunLog.event("HALTED: the salvo did not finish; the arm stays where it is. BACK + Y takes it to the nearest HOLD and starts the intake again");
                            flow = Flow.HALTED;
                        }
                    }
                    break;
                case RETURN:
                    fly.setTargetVelocity(0.0);
                    if (!pusher.isPositionMoveActive()) {
                        RunLog.event(String.format(Locale.US, "AT HOLD: the arm is %.1f deg past a HOLD (%s); the labels are cleared and the intake runs again", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                        order.clear();
                        spinning = false;
                        intakeOn = true;
                        flow = Flow.INTAKE;
                    }
                    break;
                case HALTED:
                    fly.setTargetVelocity(0.0);
                    break;
            }

            // the intake: on only while labelling, never during a salvo
            if (intake != null) intake.setMode(gamepad1.left_trigger > TRIGGER_THRESHOLD ? Intake.Mode.OUT : (flow == Flow.INTAKE && intakeOn) ? Intake.Mode.IN : Intake.Mode.OFF);
            if (feedWheel != null) feedWheel.drive(intake != null && intake.getMode() == Intake.Mode.IN, intake != null && intake.getMode() == Intake.Mode.OUT, false, true);

            // the verdict on the last salvo (only for the log)
            if ((leftEdge || rightEdge) && !back) {
                if (fired && flow != Flow.SPINUP && flow != Flow.SALVO) {
                    if (rightEdge) missed++;
                    verdictGiven = true;
                    RunLog.event(String.format(Locale.US, "VERDICT load %d %s: %s", loadNo, lastLoad, leftEdge ? "EVERY element scored" : missed + " element(s) MISSED so far"));
                    lastResult += leftEdge ? " | ALL SCORED" : " | missed " + missed;
                } else {
                    RunLog.event("D-pad ignored: no finished salvo to give a verdict on");
                }
            }
            if ((upEdge || downEdge) && !back) RunLog.event("NOTE (D-pad up/down): nothing to do here, the servo follows the load");

            logTurned = pusher.getAnglePastHoldDeg();
            logState = salvo.getState() + "/" + pusher.getState();
            logVel = fly.getVelocity();
            logTarget = fly.getTargetVelocity();
            logPosition = position.target() == null ? "" : position.target().name();
            RunLog.tick();

            telemetry.addData("Step", flow == Flow.INTAKE ? "INTAKE: label each element, RB launches them all" : flow == Flow.SPINUP ? "SPINNING UP for the first element" : flow == Flow.SALVO
                    ? String.format(Locale.US, "LAUNCHING group %d of %d (%s)", salvo.getGroup() + 1, salvo.getGroupCount(), salvo.currentType()) : flow == Flow.RETURN ? "BACK TO HOLD" : "HALTED: BACK + Y to go to HOLD");
            telemetry.addData("Labels (first out first)", order.isEmpty() ? "(none: X pollen, B nectar)" : MixedSalvo.letters(order));
            telemetry.addData("Servo", "%s%s", position.target(), position.isSettled() ? "" : " (moving)");
            telemetry.addData("Arm", "%.1f deg past the nearest HOLD   %s", pusher.getAnglePastHoldDeg(), pusher.getState());
            telemetry.addData("Flywheel", "%.0f of %.0f ticks/s   %s", fly.getVelocity(), fly.getTargetVelocity(), fly.getTargetVelocity() <= 0.0 ? "off" : fly.isInLaunchBand() ? "in the band" : "NOT in the band");
            telemetry.addData("Last salvo", lastResult);
            telemetry.addData("Number (Back + D-pad)", "> %s", paramText(selected));
            telemetry.addLine("X pollen, B nectar, Y clear labels | RB launch all and back to HOLD | A cancel | Back + Y arm to HOLD | D-pad left = all scored, right = one missed");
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
