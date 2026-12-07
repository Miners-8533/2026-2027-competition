package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.opmodes.AutonSolo;
import org.firstinspires.ftc.teamcode.opmodes.DuoAutos;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpCompetition;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchMap;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

/**
 * LAUNCH TRIM (2026-12-05, the user: "check our launch angle: an opMode that can trim our speed, I can set nectar vs pollen; I want to manually aim and drive; field-oriented, starting in our auto start pose").
 * You drive and aim BY HAND (no target lock), FIELD-oriented as in the TeleOp, from the start pose of an auto (picked in INIT). The flywheel runs the whole time at the TeleOp's speed for where the robot
 * stands (the 2-D launch grid where it has data, else the 1-D launch map, else 1350 ticks/s) PLUS A SPEED TRIM THAT IS KEPT SEPARATELY FOR POLLEN AND FOR NECTAR. The element type also picks the flywheel
 * position servo (the LAUNCH ANGLE): each type has its own position, which you can also trim, live, and read off at the end to paste into FlywheelPosition. Nothing is assumed about the load: the intake
 * is always IN (right trigger runs it OUT); load what you want and fire.
 *
 * INIT (gamepad 1):  D-pad left / right  pick the start pose: REAR wall (the Solo and Daryl start, x = -(71 - the chassis's back), y 16, facing the field) or AUDIENCE wall (the Blaser's Gambit start, y 7.5, facing 180).
 *                    Blue is assumed (the red side is the mirror image: not built). Put the robot there, keep still while the Pinpoint calibrates, then Start.
 *
 * Gamepad 1:
 *   Left stick / right stick X   drive / turn, FIELD-oriented, by hand            Left trigger (hold)  precision (30 %)       Right bumper (hold)  FINE AIM: the turn is cut to AIM_FINE_SCALE
 *   X   POLLEN      B   NECTAR     picks the element type: its speed trim, its flywheel position (the servo moves; a launch waits for it to settle)
 *   D-pad up / down     speed trim +/- SPEED_STEP (20) ticks/s for the type picked      D-pad right / left   launch angle: that type's flywheel position +/- POSITION_STEP (0.01)
 *   Left bumper (hold)  makes both steps COARSE (x5)           Y  fire a salvo           A  RECORD this point (type, speed, position, pose, distance, battery) as a LAUNCH POINT line
 *   Right trigger (hold)  intake OUT        Back  clear a pusher fault; HOLD it 1 s to reseed the pose to the start pose (square the robot on the wall first)
 *
 * Log: TRIM lines when a trim or a position changes, a LAUNCH requested and a TRIM SALVO line per salvo (the speed it started at, the lowest, the dip, the battery, the pose, the type, both trims and the
 * position), LAUNCH POINT lines for A, and at the end LAUNCH TRIM AT THE END with the two speed trims and the two positions (POLLEN_POSITION, NECTAR_POSITION) to paste. A changed position only lasts until
 * the app restarts: copy it into FlywheelPosition.
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Launch Trim", group = "Bring-up")
public class LaunchTrim extends LinearOpMode {

    public static double SPEED_STEP = 20.0;
    public static double POSITION_STEP = 0.01;
    public static double COARSE_FACTOR = 5.0;
    public static double AIM_FINE_SCALE = 0.35;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double RESEED_HOLD_SEC = 1.0;
    /** The speed when neither the grid nor the launch map has an answer. */
    public static double FALLBACK_SPEED = 1350.0;
    private static final double TURN_SCALE = 0.5;
    private static final double PRECISION_SCALE = 0.30;

    private static final String[] START_NAMES = {"REAR wall (Solo, Daryl)", "AUDIENCE wall (Blaser's Gambit)"};

    private static Pose2d startPose(int which, ChassisProfile profile) {
        double wall = FieldGeometry.HALF_IN - profile.originFromBackIn;
        if (which == 0) return new Pose2d(-wall, AutonSolo.START_Y_IN, 0.0);
        return new Pose2d(wall, DuoAutos.B_START_Y_IN, Math.PI);
    }

    private static double battery(VoltageSensor sensor) {
        return sensor == null ? Double.NaN : sensor.getVoltage();
    }

    // what the sample rows show
    private double logX, logY, logHeadingDeg, logDistance, logBase, logSetpoint, logPos;
    private String logCell = "", logType = "";
    private double logTrimPollen, logTrimNectar;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Launch Trim", hardwareMap);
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
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        int startPick = 0;
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose(startPick, profile));
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE);
        mechanisms.setUseLaunchMap(false);          // the speed is worked out here: the TeleOp's speed for the pose + the type's trim
        mechanisms.setSpeedSetByOpMode(true);
        mechanisms.setAutoStopAfterSalvo(false);    // the flywheel runs the whole time
        mechanisms.setBlueAlliance(true);
        mechanisms.setAutoTarget(true);             // the cell follows the pose (the closer of blue's two), for the distance and the speed
        mechanisms.setIntakeAlwaysOn(true);
        mechanisms.setOpenCell(HiveTarget.BLUE_REAR);
        mechanisms.setSpinRequested(true);

        VoltageSensor batterySensor = null;
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) batterySensor = sensors.next();

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpadRightWasPressed() || gamepad1.dpadLeftWasPressed()) {
                startPick = (startPick + 1) % START_NAMES.length;
                drive.setPose(startPose(startPick, profile));
            }
            drive.updatePoseEstimate();
            if (mechanisms.counter != null) mechanisms.counter.update();
            Pose2d p = drive.getPose();
            Pose2d want = startPose(startPick, profile);
            boolean poseOk = Math.hypot(p.position.x - want.position.x, p.position.y - want.position.y) < 1.5;
            telemetry.addData("Chassis profile", profile.label());
            telemetry.addData("Start pose (D-pad left / right)", "%s: X %.1f, Y %.2f in, heading %.0f deg   (BLUE assumed)", START_NAMES[startPick], want.position.x, want.position.y, Math.toDegrees(want.heading.toDouble()));
            telemetry.addData("Pinpoint pose", "%.1f, %.1f, %.0f deg   %s", p.position.x, p.position.y, p.heading.toDegrees(), poseOk ? "OK" : "WARNING: not at the start pose");
            telemetry.addData("Saved flywheel positions", "POLLEN %.3f, NECTAR %.3f, REVERSED %s", FlywheelPosition.POLLEN_POSITION, FlywheelPosition.NECTAR_POSITION, FlywheelPosition.REVERSED);
            telemetry.addData("Mechanisms present", mechanisms.describe());
            telemetry.addLine("Put the robot at the start pose and keep still while the Pinpoint calibrates. Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        Pose2d start = startPose(startPick, profile);
        RunLog.event(String.format(Locale.US, "SETUP launch trim, BLUE assumed, start pose %s (%.1f, %.2f, %.0f deg), saved positions POLLEN %.3f NECTAR %.3f, %s", START_NAMES[startPick], start.position.x,
                start.position.y, Math.toDegrees(start.heading.toDouble()), FlywheelPosition.POLLEN_POSITION, FlywheelPosition.NECTAR_POSITION, mechanisms.describe()));
        RunLog.setSampler("x,y,hdg_deg,cell,distance,type,base_speed,trim_pollen,trim_nectar,setpoint,position," + Mechanisms.SAMPLE_COLUMNS, 200,
                () -> String.format(Locale.US, "%.1f,%.1f,%.1f,%s,%.1f,%s,%.0f,%.0f,%.0f,%.0f,%.3f,%s", logX, logY, logHeadingDeg, logCell, logDistance, logType, logBase, logTrimPollen, logTrimNectar,
                        logSetpoint, logPos, mechanisms.sampleRow()));

        final double savedPollenPos = FlywheelPosition.POLLEN_POSITION, savedNectarPos = FlywheelPosition.NECTAR_POSITION;
        FlywheelPosition.Element type = FlywheelPosition.Element.POLLEN;
        double trimPollen = 0.0, trimNectar = 0.0;
        if (mechanisms.flywheelPosition != null) mechanisms.flywheelPosition.set(type);
        double driverForwardRad = Math.toRadians(TeleOpCompetition.BLUE_DRIVER_FORWARD_DEG);
        boolean backDown = false, reseeded = false;
        ElapsedTime backHold = new ElapsedTime();
        boolean salvoWas = false;
        int salvoNo = 0, recorded = 0;
        double sStartSpeed = Double.NaN, sVolts = Double.NaN, sAmps = Double.NaN, sDist = Double.NaN, sSetpoint = Double.NaN, sX = 0, sY = 0, sHdg = 0, sTrimP = 0, sTrimN = 0, sPos = Double.NaN;
        String sCell = "", sType = "";
        String lastSalvo = "none yet";
        List<String> points = new ArrayList<>();

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPose();
            double heading = pose.heading.toDouble();

            // ---- field-oriented drive, aimed by hand ----
            double scale = gamepad1.left_trigger > TRIGGER_THRESHOLD ? PRECISION_SCALE : 1.0;
            double up = -gamepad1.left_stick_y * scale;
            double right = gamepad1.left_stick_x * scale;
            double fieldX = up * Math.cos(driverForwardRad) + right * Math.cos(driverForwardRad - Math.PI / 2.0);
            double fieldY = up * Math.sin(driverForwardRad) + right * Math.sin(driverForwardRad - Math.PI / 2.0);
            double robotForward = fieldX * Math.cos(heading) + fieldY * Math.sin(heading);
            double robotLeft = -fieldX * Math.sin(heading) + fieldY * Math.cos(heading);
            double turn = -gamepad1.right_stick_x * TURN_SCALE * scale * (gamepad1.right_bumper ? AIM_FINE_SCALE : 1.0);
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(robotForward, robotLeft), turn));

            if (gamepad1.backWasPressed()) mechanisms.clearPusherStall();
            if (gamepad1.back) {
                if (!backDown) {
                    backDown = true;
                    reseeded = false;
                    backHold.reset();
                }
                if (!reseeded && backHold.seconds() >= RESEED_HOLD_SEC) {
                    drive.setPose(startPose(startPick, profile));
                    reseeded = true;
                    RunLog.event("POSE reseeded to the start pose");
                }
            } else {
                backDown = false;
            }

            // ---- the element type, its speed trim, its position ----
            FlywheelPosition.Element wasType = type;
            if (gamepad1.xWasPressed()) type = FlywheelPosition.Element.POLLEN;
            if (gamepad1.bWasPressed()) type = FlywheelPosition.Element.NECTAR;
            boolean changed = type != wasType;
            double k = gamepad1.left_bumper ? COARSE_FACTOR : 1.0;
            double dSpeed = 0.0, dPos = 0.0;
            if (gamepad1.dpadUpWasPressed()) dSpeed += SPEED_STEP * k;
            if (gamepad1.dpadDownWasPressed()) dSpeed -= SPEED_STEP * k;
            if (gamepad1.dpadRightWasPressed()) dPos += POSITION_STEP * k;
            if (gamepad1.dpadLeftWasPressed()) dPos -= POSITION_STEP * k;
            if (dSpeed != 0.0) {
                if (type == FlywheelPosition.Element.POLLEN) trimPollen += dSpeed;
                else trimNectar += dSpeed;
                changed = true;
            }
            if (dPos != 0.0) {
                if (type == FlywheelPosition.Element.POLLEN) FlywheelPosition.POLLEN_POSITION = clamp01(FlywheelPosition.POLLEN_POSITION + dPos);
                else FlywheelPosition.NECTAR_POSITION = clamp01(FlywheelPosition.NECTAR_POSITION + dPos);
                changed = true;
            }
            if (mechanisms.flywheelPosition != null) mechanisms.flywheelPosition.set(type);   // moves when the type or its position changed

            // ---- the speed: the TeleOp's for this pose + the type's trim ----
            HiveTarget cell = mechanisms.getOpenCell();
            double distance = cell.distanceFrom(pose);
            double base = Double.NaN;
            String baseFrom = "";
            LaunchGridMap.Result gr = LaunchGridMap.lookup(cell, pose.position.x, pose.position.y);
            if (gr != null && gr.hasValues() && !Double.isNaN(gr.speed)) {
                base = gr.speed;
                baseFrom = "2-D grid";
            } else {
                base = LaunchMap.velocityFor(distance);
                baseFrom = "1-D map";
                if (Double.isNaN(base)) {
                    base = FALLBACK_SPEED;
                    baseFrom = "fallback";
                }
            }
            double trim = type == FlywheelPosition.Element.POLLEN ? trimPollen : trimNectar;
            double setpoint = Math.max(0.0, base + trim);
            mechanisms.setManualSetpoint(setpoint);
            double pos = type == FlywheelPosition.Element.POLLEN ? FlywheelPosition.POLLEN_POSITION : FlywheelPosition.NECTAR_POSITION;
            if (changed) {
                RunLog.event(String.format(Locale.US, "TRIM: %s | speed trim POLLEN %+.0f, NECTAR %+.0f | positions POLLEN %.3f (saved %.3f), NECTAR %.3f (saved %.3f) | setpoint %.0f = %s %.0f %+.0f | %s at %.1f in, pose (%.1f, %.1f, %.0f deg)",
                        type, trimPollen, trimNectar, FlywheelPosition.POLLEN_POSITION, savedPollenPos, FlywheelPosition.NECTAR_POSITION, savedNectarPos, setpoint, baseFrom, base, trim, cell, distance,
                        pose.position.x, pose.position.y, pose.heading.toDegrees()));
            }

            mechanisms.setManualOuttake(gamepad1.right_trigger > TRIGGER_THRESHOLD);
            if (gamepad1.yWasPressed()) {
                RunLog.event(String.format(Locale.US, "LAUNCH requested: %s, %s at %.1f in, pose (%.1f, %.1f, %.0f deg), setpoint %.0f = %s %.0f %+.0f trim, position %.3f", type, cell, distance, pose.position.x,
                        pose.position.y, pose.heading.toDegrees(), setpoint, baseFrom, base, trim, pos));
                mechanisms.requestLaunch();
            }
            if (gamepad1.aWasPressed()) {
                recorded++;
                double volts = battery(batterySensor);
                String line = String.format(Locale.US, "LAUNCH POINT %d: %s | %s at %.1f in | setpoint %.0f (%s %.0f, trim %+.0f) | position %.3f | pose (%.1f, %.1f, %.0f deg) | battery %.2f V", recorded, type, cell, distance,
                        setpoint, baseFrom, base, trim, pos, pose.position.x, pose.position.y, pose.heading.toDegrees(), volts);
                points.add(line);
                RunLog.event(line);
            }

            // ---- per-salvo log ----
            boolean salvoNow = mechanisms.isSalvoActive();
            if (salvoNow && !salvoWas) {
                sStartSpeed = mechanisms.flywheel == null ? Double.NaN : mechanisms.flywheel.getVelocity();
                sAmps = mechanisms.flywheel == null ? Double.NaN : mechanisms.flywheel.getCurrentAmps();
                sVolts = battery(batterySensor);
                sDist = distance;
                sSetpoint = setpoint;
                sX = pose.position.x;
                sY = pose.position.y;
                sHdg = pose.heading.toDegrees();
                sTrimP = trimPollen;
                sTrimN = trimNectar;
                sPos = pos;
                sCell = cell.name();
                sType = type.name();
            }
            if (!salvoNow && salvoWas) {
                salvoNo++;
                double low = mechanisms.getSalvoMinSpeed();
                lastSalvo = String.format(Locale.US, "#%d %s: %.0f at the start (set %.0f), lowest %.0f (dip %.0f)", salvoNo, sType, sStartSpeed, sSetpoint, low, sStartSpeed - low);
                RunLog.event(String.format(Locale.US, "TRIM SALVO %d: %s, %s at %.1f in, pose (%.1f, %.1f, %.0f deg) | flywheel at the start %.0f of %.0f ticks/s, lowest %.0f, dip %.0f | battery %.2f V, flywheel %.1f A | speed trims POLLEN %+.0f, NECTAR %+.0f | position %.3f",
                        salvoNo, sType, sCell, sDist, sX, sY, sHdg, sStartSpeed, sSetpoint, low, sStartSpeed - low, sVolts, sAmps, sTrimP, sTrimN, sPos));
            }
            salvoWas = salvoNow;

            logX = pose.position.x;
            logY = pose.position.y;
            logHeadingDeg = pose.heading.toDegrees();
            logDistance = distance;
            logBase = base;
            logSetpoint = setpoint;
            logPos = pos;
            logCell = cell.name();
            logType = type.name();
            logTrimPollen = trimPollen;
            logTrimNectar = trimNectar;

            mechanisms.update(pose);
            RunLog.tick();

            telemetry.addData("TYPE (X pollen, B nectar)", "%s", type);
            telemetry.addData("SPEED", "%.0f ticks/s = %s %.0f  %+.0f trim   (trims: POLLEN %+.0f, NECTAR %+.0f)", setpoint, baseFrom, base, trim, trimPollen, trimNectar);
            telemetry.addData("POSITION (launch angle)", "%s %.3f (saved %.3f)   POLLEN %.3f (saved %.3f), NECTAR %.3f (saved %.3f)", type, pos, type == FlywheelPosition.Element.POLLEN ? savedPollenPos : savedNectarPos,
                    FlywheelPosition.POLLEN_POSITION, savedPollenPos, FlywheelPosition.NECTAR_POSITION, savedNectarPos);
            telemetry.addData("Cell (from the pose)", "%s, %.1f in", cell, distance);
            telemetry.addData("Pose x / y (in), heading (deg)", "%.1f / %.1f / %.1f", pose.position.x, pose.position.y, pose.heading.toDegrees());
            telemetry.addData("Flywheel now", "%.0f ticks/s   last salvo %s", mechanisms.flywheel == null ? 0.0 : mechanisms.flywheel.getVelocity(), lastSalvo);
            if (mechanisms.flywheelPosition != null) mechanisms.flywheelPosition.log(telemetry);
            mechanisms.log(telemetry);
            if (!points.isEmpty()) {
                telemetry.addLine("--- recorded points ---");
                for (String p : points) telemetry.addLine(p);
            }
            telemetry.addLine("GP1: sticks drive (field) / turn, LT precision, RB fine aim, X pollen, B nectar, D-pad up/down speed trim, right/left position (angle), LB coarse x5, Y fire, A record, RT outtake, Back fault (hold = reseed)");
            telemetry.update();
        }
        RunLog.event(String.format(Locale.US, "LAUNCH TRIM AT THE END: speed trim POLLEN %+.0f, NECTAR %+.0f ticks/s | paste into FlywheelPosition: POLLEN_POSITION = %.3f (saved %.3f); NECTAR_POSITION = %.3f (saved %.3f); REVERSED = %s",
                trimPollen, trimNectar, FlywheelPosition.POLLEN_POSITION, savedPollenPos, FlywheelPosition.NECTAR_POSITION, savedNectarPos, FlywheelPosition.REVERSED));
        for (String p : points) RunLog.event(p);
        drive.stop();
        mechanisms.setIntakeRequested(false);
        mechanisms.setManualOuttake(false);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
