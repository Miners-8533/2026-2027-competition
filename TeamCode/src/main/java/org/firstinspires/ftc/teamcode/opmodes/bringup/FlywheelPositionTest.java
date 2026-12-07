package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * FLYWHEEL POSITION TEST (restored 2026-12-04 from the flywheel-servo-prototype branch, where it was written 2026-11-15; the user asked for a way to check and adjust the flywheel's pollen and nectar positions).
 * It moves the servo that moves the FLYWHEEL (FlywheelPosition.SERVO_NAME, "fly_pos") between its two positions and lets you change either one by hand, so you can see where each element launches best.
 *
 * Unlike the first version it STARTS FROM THE SAVED VALUES: POLLEN and NECTAR begin at FlywheelPosition.POLLEN_POSITION / NECTAR_POSITION (0.45 and 0.30 since 2026-11-15) and the direction at
 * FlywheelPosition.REVERSED, so the positions mean what they mean on the robot. The screen shows each position against its saved value, and the line to paste into FlywheelPosition when you have changed one.
 * Nothing is commanded at Start: the servo is unpowered until the first button press (A, B or Y), which moves it to that position.
 *
 * INIT (gamepad 1):  D-pad left / right  pick the servo (the one named FlywheelPosition.SERVO_NAME is picked first when it exists)
 * Gamepad 1:  A  go to the POLLEN position and adjust that one      B  go to the NECTAR position and adjust that one      Y  switch between them
 *             D-pad up / down  +/- FINE_STEP (0.01) on the position being adjusted (LB held: COARSE_STEP 0.05; RB held: TINY_STEP 0.002); the servo follows at once
 *             D-pad left  put the position being adjusted back to its saved value
 *             X  reverse the servo's direction (the servo moves to the mirror position; a reversed servo needs REVERSED changed in FlywheelPosition too)
 *             Right trigger (hold)  swing between the two positions about every SWING_SEC to time the travel and watch the wheel (FlywheelPosition.TRAVEL_TO_NECTAR_SEC and TRAVEL_TO_POLLEN_SEC)
 * Screen and log: each position, its saved value and the difference, and the values to paste into FlywheelPosition (POLLEN_POSITION, NECTAR_POSITION, REVERSED). A changed value only lasts until the
 * app restarts: copy it into the code (or set it in the Dashboard under FlywheelPosition for a live try in another opmode). Nothing here fires an element; to judge a position by launching, set it
 * here, then launch from the Intake Count Study or the TeleOp.
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Flywheel Position Test", group = "Bring-up")
public class FlywheelPositionTest extends LinearOpMode {

    /** The position the first command goes to for a position that is not set (NaN) in FlywheelPosition. */
    public static double START_POSITION = 0.50;
    public static double FINE_STEP = 0.01;
    public static double COARSE_STEP = 0.05;
    public static double TINY_STEP = 0.002;
    /** Seconds each end is held while the right trigger swings the wheel between the two positions. */
    public static double SWING_SEC = 1.0;
    public static double TRIGGER_THRESHOLD = 0.3;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Flywheel Position Test", hardwareMap);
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

        List<String> names = new ArrayList<>();
        for (Map.Entry<String, Servo> e : hardwareMap.servo.entrySet()) names.add(e.getKey());
        int pick = names.indexOf(FlywheelPosition.SERVO_NAME);
        if (pick < 0) {
            for (int i = 0; i < names.size(); i++) {
                if (!names.get(i).startsWith("depol")) {
                    pick = i;
                    break;   // not the ramp's servos
                }
            }
        }
        if (pick < 0) pick = 0;

        while (!isStarted() && !isStopRequested()) {
            if (!names.isEmpty()) {
                if (gamepad1.dpadRightWasPressed()) pick = (pick + 1) % names.size();
                if (gamepad1.dpadLeftWasPressed()) pick = (pick + names.size() - 1) % names.size();
            }
            telemetry.addData("Servos in the Robot Configuration", names.isEmpty() ? "NONE: add the flywheel's servo in the configuration, then restart" : names.toString());
            telemetry.addData("Servo to test (D-pad left / right)", names.isEmpty() ? "-" : names.get(pick));
            telemetry.addData("Saved in FlywheelPosition", String.format(Locale.US, "POLLEN %s, NECTAR %s, REVERSED %s", fmt(FlywheelPosition.POLLEN_POSITION), fmt(FlywheelPosition.NECTAR_POSITION), FlywheelPosition.REVERSED));
            telemetry.addLine("The ramp's servos are depolLeft and depolRight: do not pick those. Nothing moves until you press A, B or Y after Start; keep the flywheel and anything near it clear.");
            telemetry.update();
        }
        if (isStopRequested() || names.isEmpty()) return;

        String name = names.get(pick);
        Servo servo = hardwareMap.get(Servo.class, name);
        boolean reversed = FlywheelPosition.REVERSED;
        servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        final double savedPollen = FlywheelPosition.POLLEN_POSITION, savedNectar = FlywheelPosition.NECTAR_POSITION;
        double pollen = savedPollen, nectar = savedNectar;
        boolean adjustingPollen = true, commanded = false;
        ElapsedTime swingTimer = new ElapsedTime();
        boolean swingToNectar = false;
        RunLog.started();
        RunLog.event(String.format(Locale.US, "SETUP flywheel position test: servo %s of %s; saved POLLEN %s, NECTAR %s, REVERSED %s", name, names, fmt(savedPollen), fmt(savedNectar), reversed));

        while (opModeIsActive()) {
            boolean moved = false;
            if (gamepad1.aWasPressed()) {
                adjustingPollen = true;
                if (Double.isNaN(pollen)) pollen = START_POSITION;
                moved = true;
            }
            if (gamepad1.bWasPressed()) {
                adjustingPollen = false;
                if (Double.isNaN(nectar)) nectar = START_POSITION;
                moved = true;
            }
            if (gamepad1.yWasPressed()) {
                adjustingPollen = !adjustingPollen;
                if (adjustingPollen && Double.isNaN(pollen)) pollen = START_POSITION;
                if (!adjustingPollen && Double.isNaN(nectar)) nectar = START_POSITION;
                moved = true;
            }
            double step = gamepad1.left_bumper ? COARSE_STEP : gamepad1.right_bumper ? TINY_STEP : FINE_STEP;
            double delta = 0.0;
            if (gamepad1.dpadUpWasPressed()) delta += step;
            if (gamepad1.dpadDownWasPressed()) delta -= step;
            if (delta != 0.0 && commanded) {
                if (adjustingPollen) pollen = clamp(pollen + delta);
                else nectar = clamp(nectar + delta);
                moved = true;
            }
            if (gamepad1.dpadLeftWasPressed() && commanded) {
                if (adjustingPollen) pollen = savedPollen;
                else nectar = savedNectar;
                RunLog.event("BACK TO THE SAVED VALUE for " + (adjustingPollen ? "POLLEN" : "NECTAR"));
                moved = true;
            }
            if (gamepad1.xWasPressed()) {
                reversed = !reversed;
                servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
                RunLog.event("REVERSED -> " + reversed);
                moved = commanded;
            }
            boolean swinging = gamepad1.right_trigger > TRIGGER_THRESHOLD && commanded && !Double.isNaN(pollen) && !Double.isNaN(nectar);
            if (swinging) {
                if (swingTimer.seconds() >= SWING_SEC) {
                    swingTimer.reset();
                    swingToNectar = !swingToNectar;
                    adjustingPollen = !swingToNectar;
                    moved = true;
                }
            } else {
                swingTimer.reset();
            }
            if (moved) {
                double pos = adjustingPollen ? pollen : nectar;
                servo.setPosition(pos);
                commanded = true;
                RunLog.event(String.format(Locale.US, "SERVO %s -> %s at %.3f (reversed %s) | POLLEN %s, NECTAR %s", name, adjustingPollen ? "POLLEN" : "NECTAR", pos, reversed, fmt(pollen), fmt(nectar)));
            }
            telemetry.addData("Servo", name + (commanded ? "" : "   (not commanded yet: press A, B or Y)"));
            telemetry.addData("Adjusting", adjustingPollen ? "POLLEN" : "NECTAR");
            telemetry.addData("POLLEN position", String.format(Locale.US, "%s   (saved %s, %s)", fmt(pollen), fmt(savedPollen), diff(pollen, savedPollen)));
            telemetry.addData("NECTAR position", String.format(Locale.US, "%s   (saved %s, %s)", fmt(nectar), fmt(savedNectar), diff(nectar, savedNectar)));
            telemetry.addData("Direction", reversed ? "REVERSED" : "forward");
            telemetry.addLine("--- paste into FlywheelPosition (Dashboard or the source) ---");
            telemetry.addLine(String.format(Locale.US, "SERVO_NAME = \"%s\";  REVERSED = %s;  POLLEN_POSITION = %s;  NECTAR_POSITION = %s;", name, reversed, fmt(pollen), fmt(nectar)));
            telemetry.addLine("A pollen, B nectar, Y switch, D-pad up/down +/- 0.01 (LB 0.05, RB 0.002), D-pad left saved value, X reverse, RT swing");
            telemetry.update();
        }
        RunLog.event(String.format(Locale.US, "FLYWHEEL POSITIONS at the end: SERVO_NAME \"%s\", REVERSED %s, POLLEN_POSITION %s (saved %s), NECTAR_POSITION %s (saved %s)", name, reversed, fmt(pollen), fmt(savedPollen), fmt(nectar), fmt(savedNectar)));
    }

    private static double clamp(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "not set" : String.format(Locale.US, "%.3f", v);
    }

    private static String diff(double now, double saved) {
        if (Double.isNaN(now) || Double.isNaN(saved)) return "no saved value";
        double d = now - saved;
        return Math.abs(d) < 0.0005 ? "same as saved" : String.format(Locale.US, "%+.3f from saved", d);
    }
}
