package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.drive.HubImu;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointInitWatch;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.drive.PoseStorage;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.Actions;
import org.firstinspires.ftc.teamcode.subsystems.FloorMapper;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The shared skeleton of the duo autos (written for the Flower Side and the Garden Side, and now used by the Daryl and Blaser's Gambit; those two, the Primary and the Cybugs were deleted 2026-12-07, tag autos-before-delete-2026-12-07): the INIT loop (alliance with the D-pad, the pose check), the log set-up, the run and the hand-over of the final pose. The subclasses give the
 * start pose and the action sequence ({@link AutonDuoDaryl}, {@link AutonBlasersGambit}). See {@link DuoAutos} for the values and specs/autos.md for the plan.
 */
abstract class AutonDuoBase extends LinearOpMode {

    /** What a subclass needs to build its sequence. */
    static final class Context {
        MecanumDrive drive;
        Mechanisms mechanisms;
        DuoKit kit;
        ChassisProfile profile;
        boolean blue;
    }

    /** The name written in the log and the INIT text. */
    protected abstract String autoName();

    /** True: this auto takes its launch data from the two 1-D maps; false: the 2-D grid. DuoAutos.LAUNCH_MAPS_1D unless the auto has its own switch (Daryl, 2026-12-09 late). */
    protected boolean launchMaps1D() {
        return DuoAutos.LAUNCH_MAPS_1D;
    }

    /** The aim options for this auto's aim steps (DuoKit.aimAlignedDeg / aimAcceptOnArrival): none by default (Daryl overrides, 2026-12-10). */
    protected double aimAlignedDeg() {
        return Double.NaN;
    }

    protected boolean aimAcceptOnArrival() {
        return false;
    }

    /** NaN: each launch step waits for the whole salvo; a number: it ends once the last element is out, this many degrees past its predicted exit (DuoKit.releaseMarginDeg; Daryl, 2026-12-10). */
    protected double releaseMarginDeg() {
        return Double.NaN;
    }

    /** True: one Mechanisms update (the flywheel spinning up) before the CONFIG lines, which take 0.13 to 0.21 s (Daryl, time review 2026-12-10). */
    protected boolean spinBeforeConfigDump() {
        return false;
    }

    /** The name of the switch launchMaps1D() reads, for the log. */
    protected String launchMapsSwitch() {
        return "DuoAutos.LAUNCH_MAPS_1D";
    }

    /** The blue-frame start pose for this chassis. */
    protected abstract Pose2d blueStart(ChassisProfile profile);

    /** One line of INIT text: where to put the robot. */
    protected abstract String placementText(boolean blue);

    /** INIT settings of the auto's own (2026-12-11, Flower Side's preload wait): called every INIT loop with gamepad 1; returns the telemetry lines to show, or null. Default: none. */
    protected String initSettings(com.qualcomm.robotcore.hardware.Gamepad g) {
        return null;
    }

    /** The whole sequence for this alliance, ending with the park. */
    protected abstract Action buildAuto(Context c);

    /** The floor map of this run (2026-12-06, log only: nothing it finds changes the auto), or null without the camera. */
    private FloorMapper floorMapper;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.AUTO, autoName(), hardwareMap);
        try {
            runAuto();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (floorMapper != null) floorMapper.finish();   // the final floor map into the log, and the camera stopped, on every way out
            RunLog.close();
        }
    }

    private void runAuto() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        boolean blue = true, seededBlue = true;
        Pose2d start = DuoKit.forAlliance(blueStart(profile), blue);
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        PinpointLocalizer loc = (PinpointLocalizer) drive.localizer;
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);
        DuoKit.maps1D = launchMaps1D();
        DuoKit.aimAlignedDeg = aimAlignedDeg();
        DuoKit.aimAcceptOnArrival = aimAcceptOnArrival();
        DuoKit.releaseMarginDeg = releaseMarginDeg();
        RunLog.event("AUTO launch steps end " + (Double.isNaN(DuoKit.releaseMarginDeg) ? "when the whole salvo has finished" : String.format(java.util.Locale.US, "once the last element is out (%.0f deg past its predicted exit)", DuoKit.releaseMarginDeg)));
        RunLog.event(String.format(java.util.Locale.US, "AUTO aim options: aligned window %s, accept on arrival %s", Double.isNaN(DuoKit.aimAlignedDeg) ? "AimAtCell.ALIGNED_DEG" : String.format(java.util.Locale.US, "%.1f deg", DuoKit.aimAlignedDeg),
                DuoKit.aimAcceptOnArrival ? "ON" : "off"));   // the launch data of this auto (DuoKit's lookups and aim steps read it)
        mechanisms.setLaunchMaps1D(DuoKit.maps1D, getClass().getSimpleName() + ", " + launchMapsSwitch());   // the grid's answers (switched on at Start) come from the 1-D maps
        floorMapper = FloorMapper.tryCreate(hardwareMap, profile);   // starts the camera on its own thread; null without one

        PinpointInitWatch initWatch = new PinpointInitWatch(loc, autoName());   // 2026-12-10: a move or a gyro creep in INIT recalibrates the Pinpoint (not run)
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_right) blue = true;
            if (gamepad1.dpad_left) blue = false;
            if (blue != seededBlue) {
                seededBlue = blue;
                start = DuoKit.forAlliance(blueStart(profile), blue);
                drive.setPose(start);
                initWatch.reference();
            }
            drive.updatePoseEstimate();
            final Pose2d seedAfter = start;
            initWatch.update(() -> seedAfter);
            if (mechanisms.counter != null) mechanisms.counter.update();   // reads only; nothing moves in INIT
            Pose2d p = drive.getPose();
            boolean poseOk = loc.seedConfirmed
                    && Math.hypot(p.position.x - start.position.x, p.position.y - start.position.y) < 1.5
                    && Math.abs(Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - start.heading.toDouble()))) < 3.0;
            telemetry.addLine(autoName() + ". " + placementText(blue) + " Keep still.");
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Chassis profile", profile.label());
            telemetry.addData("Pinpoint status", loc.getDeviceStatus());
            telemetry.addData("Pinpoint INIT watch", initWatch.text());
            telemetry.addData("Pinpoint pose (in, in, deg)", "%.2f, %.2f, %.1f", p.position.x, p.position.y, p.heading.toDegrees());
            telemetry.addData("Expected start pose", "%.2f, %.2f, %.1f", start.position.x, start.position.y, start.heading.toDegrees());
            telemetry.addData("Mechanisms present", mechanisms.describe());
            telemetry.addData("Floor map (log only)", floorMapper == null ? "off (no camera, or switched off)" : floorMapper.initText());
            telemetry.addData("Preload", mechanisms.counter == null ? "no element counter"
                    : mechanisms.counter.isValid() ? mechanisms.counter.count() + " elements seen (expect 4)   " + mechanisms.counter.stackString()
                    : "counter NOT READING");
            String own = initSettings(gamepad1);
            if (own != null) telemetry.addLine(own);
            telemetry.addLine(poseOk ? "Pose OK." : "WARNING: Pinpoint pose does not match the start pose. Do NOT start; restart the opmode.");
            telemetry.addLine("Gamepad 1: D-pad right = BLUE, D-pad left = RED, then press Start on the Driver Station.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        boolean early = spinBeforeConfigDump();
        RunLog.started(!early);
        RunLog.event(String.format(Locale.US, "PINPOINT START mode %s, seedConfirmed %s, bring-up %.0f ms: %s", loc.startMode, loc.seedConfirmed, loc.bringUpMs, loc.startNote));   // 2026-12-10: as Solo logs it
        RunLog.event(initWatch.startLine());
        if (floorMapper != null) floorMapper.begin();

        final boolean isBlue = blue;
        Context c = new Context();
        c.drive = drive;
        c.mechanisms = mechanisms;
        c.kit = new DuoKit(telemetry);
        c.profile = profile;
        c.blue = isBlue;
        c.kit.autoClock.reset();

        RunLog.event(String.format(Locale.US, "SETUP %s, profile %s, alliance %s, start pose (%.1f, %.1f, %.1f deg), %s", autoName(), profile.name, isBlue ? "BLUE" : "RED",
                drive.getPose().position.x, drive.getPose().position.y, drive.getPose().heading.toDegrees(), mechanisms.describe()));
        drive.startPoseHealthLog(hardwareMap);   // 2026-12-10: the hub IMU beside the Pinpoint and the PINPOINT HEALTH lines, logging only
        RunLog.setSampler("x,y,hdg_deg,cmd_fwd,cmd_left,cmd_turn," + Mechanisms.SAMPLE_COLUMNS + ",a_lf,a_lb,a_rb,a_rf," + PinpointLocalizer.SAMPLE_COLUMNS + "," + HubImu.SAMPLE_COLUMNS, 100, () -> {
            Pose2d p = drive.getPose();
            PoseVelocity2d dc = drive.getLastCommand();   // the drive command in the sample rows (from 2026-11-07), as in the TeleOp: what the legs and the jostle sent
            return String.format(Locale.US, "%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%s", p.position.x, p.position.y, p.heading.toDegrees(), dc.linearVel.x, dc.linearVel.y, dc.angVel, mechanisms.sampleRow() + "," + drive.wheelAmpsRow() + "," + drive.pinpointRow() + "," + drive.poseHealthRow());
        });

        mechanisms.setBlueAlliance(isBlue);
        mechanisms.setIntakeAlwaysOn(true);   // the intake runs IN for the whole auto (user, 2026-11-07), whatever the count says; only a reject or an outtake runs it OUT
        mechanisms.setJamRetries(Pusher.JAM_RETRIES_AUTO);   // one jam back-off per pusher move: the autos are tight on time
        PoseStorage.saveNectarCheck("", "no alliance check yet in this auto");   // a new auto: an earlier auto's alliance check is not this match's
        PoseStorage.saveAims(null);   // this auto reset and seeded the Pinpoint: the remembered aims an earlier TeleOp saved corrected the old pose's drift
        mechanisms.setHeldByEntries(Mechanisms.AUTO_PRELOAD_HELD, "the auto's preload");   // CS5 never saw the preload come in: the CS5 count starts at 4, not 0 (2026-11-17); does nothing while CS5 is switched off (EntryCounter.CS5_PRESENT false since 2026-12-06: no entry counter)
        mechanisms.setAutoStopAfterSalvo(false);   // the flywheel stays up between launches ...
        mechanisms.setSpinRequested(true);         // ... and spins from Start, so it is at speed on arrival at each launch spot

        Action auto = buildAuto(c);
        if (early) {
            mechanisms.update(drive.getPose());   // the first loop now: the flywheel spins up while the CONFIG lines are written
            RunLog.dumpConfig();
            RunLog.event("AUTO the flywheel was started before the CONFIG lines (spinBeforeConfigDump)");
        }

        Actions.runBlocking(this, auto, () -> {
            mechanisms.update(drive.getPose());
            if (floorMapper != null) floorMapper.update(drive.getPose());   // the camera's newest picture into the floor map and the log; it waits for nothing
            PoseStorage.saveHeld(mechanisms.getHeldForHandOver(), mechanisms.getLoadOrder());   // every loop, so a stopped or crashed auto still hands its CS5 count to the TeleOp (no count to hand over, -1, while CS5 is switched off since 2026-12-06)
        });
        RunLog.event(isStopRequested() ? "AUTO stopped before it finished" : "AUTO actions finished");
        if (floorMapper != null) floorMapper.report("actions finished");
        RunLog.event(String.format(Locale.US, "AUTO TIMING total %.2f s into the auto; steps (s): %s", c.kit.autoClock.seconds(), String.join("; ", c.kit.timings)));
        drive.logPoseHealthEnd();

        // hand the final pose (and the alliance) to the TeleOp, whether the auto finished or was stopped
        drive.updatePoseEstimate();
        PoseStorage.save(drive.getPose(), isBlue);

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d p = drive.getPose();
            PoseStorage.save(p, isBlue);
            mechanisms.update(p);
            if (floorMapper != null) floorMapper.update(p);
            PoseStorage.saveHeld(mechanisms.getHeldForHandOver(), mechanisms.getLoadOrder());
            RunLog.tick();
            telemetry.addLine("Auto complete.");
            telemetry.addData("Final Pinpoint pose (in, in, deg)", "%.2f, %.2f, %.1f", p.position.x, p.position.y, p.heading.toDegrees());
            telemetry.update();
        }
        // the one way out, as in the TeleOp (2026-11-17): the drive, then every mechanism off at once, with no update() after it
        drive.stop();
        mechanisms.stopAll();
    }

    /** The wall-flush start x for this chassis, back against the audience (+1) or rear (-1) wall in the blue frame. */
    protected static double wallStartX(ChassisProfile profile, double sign) {
        return sign * (FieldGeometry.HALF_IN - profile.originFromBackIn);
    }
}
