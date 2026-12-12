package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.subsystems.PollenCamera;
import org.firstinspires.ftc.teamcode.util.RunLog;
import org.firstinspires.ftc.teamcode.vision.PollenCalibrationPlan;
import org.firstinspires.ftc.teamcode.vision.PollenCameraFit;
import org.firstinspires.ftc.teamcode.vision.PollenCameraModel;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * POLLEN CAMERA CALIBRATION (2026-12-03, a PROTOTYPE; specs/vision.md and specs/support-opmodes.md): the robot drives BY ITSELF around ONE pollen whose field position is known and records, at every stop,
 * where the pollen really is from the robot (from the Pinpoint pose) beside what the Limelight reports. That log is what the camera's mount is fitted from (its three angles), and what shows how a pollen on
 * the tiles appears in the picture. At the end the fit is run on the robot and shown; tools/vision does the same from the log on a PC.
 *
 * SETUP, as for an auto. The robot at the standard rear-wall start (the Solo auto's: back against the rear wall, y +16 for blue; the audience wall, y -16, for red). ONE pollen on the tile seam crossing in
 * the middle of our half, field (0, +48) for blue ((0, -48) for red). Nothing else yellow on that half. The garden beside the start must be empty. Keep the robot still from INIT to Start.
 *
 * WHAT IT DOES. A first look from a little ahead of the start (64 in from the pollen), then it goes to the seam the pollen is on and stops along it from 54 in down to 18 in. At each stop it turns in place
 * so the pollen appears at five places across the picture, waits until it is still (the camera has a rolling shutter), and averages FRAMES camera frames. Then the TURNING TEST: at 36 in it swings left and
 * right at two speeds while the camera watches, which gives the camera's delay. Last it drives home and backs gently onto the wall: how far the pose is then off the start is the drift in the run.
 *
 * WITHOUT THE CAMERA (PollenCamera.LIMELIGHT_PRESENT false, as it was until 2026-12-06, when the camera was switched on) the whole run is driven and logged just the same, with where the pollen SHOULD appear for the assumed mount
 * in place of what the camera saw. That proves the driving, the timing and the plan before the camera arrives.
 *
 * Gamepad 1:
 *   INIT                D-pad right = BLUE, D-pad left = RED
 *   hold RIGHT BUMPER   the deadman: the robot drives only while it is held. Letting go stops it at once; the step in progress is done again when the bumper is held again
 *   X                   skip the current step
 * Nothing else is used (no Start, no Back, no sticks). No mechanism moves: the intake, the flywheel and the pusher are never built, so the robot cannot swallow the pollen.
 *
 * Safety: the plan is checked before Start (no viewpoint nearer the pollen than the robot's turning circle plus a margin, every viewpoint in our half and clear of the wall); while driving, a pose outside
 * the allowed rectangle or too near the pollen stops the run.
 *
 * The log is runlogs/bringup.log: a CALSETUP and a CALMOUNT line, one CAL SAMPLE and one CALDATA line per look, CAL TURN lines, CAL DRIFT, CAL FIT, and a row on every loop with the pose, the speeds, where
 * the pollen should be in the picture and what the camera reported (ll_new 1 = a picture read for the first time; with several blobs, the one nearest to where the pollen should be in that picture).
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Pollen Camera Calibration", group = "Bring-up")
public class PollenCameraCalibration extends LinearOpMode {

    // ---- the layout, blue frame (red is turned 180 deg about the field center) ----
    /** The start is the Solo auto's: back on the rear wall at this y, heading 0. */
    public static double START_Y_IN = 16.0;
    /** The pollen: the tile seam crossing in the middle of our half (the user, 2026-12-03). */
    public static double POLLEN_X_IN = 0.0, POLLEN_Y_IN = 48.0;
    /** The first look is taken this far ahead of the start: the robot cannot turn with its back on the wall. */
    public static double FIRST_LOOK_FWD_IN = 8.0;
    /** The stops on the pollen's seam: from FAR_IN to NEAR_IN from the pollen, SEAM_STOPS of them. */
    public static double FAR_IN = 54.0, NEAR_IN = 18.0;
    public static int SEAM_STOPS = 5;
    /** At every stop the pollen is put this far to either side of the picture's center, in SWEEP_STEPS looks. */
    public static double SWEEP_HALF_DEG = 20.0;
    public static int SWEEP_STEPS = 5;

    // ---- a look ----
    /** The robot must have been still this long before frames count, and "still" is below these speeds. */
    public static double SETTLE_SEC = 0.4, STILL_IN_PER_S = 0.5, STILL_DEG_PER_S = 2.0;
    /** Camera frames averaged per look, and how long a look may take. */
    public static int FRAMES = 10;
    public static double LOOK_TIMEOUT_SEC = 2.0;
    /**
     * NECTAR SCAN (2026-12-06; ran in the 01:57 and 01:59 runs, hub clock): after the pollen look at every stop the camera is switched to the red nectar pipeline (PollenCamera.PIPELINE_RED_NECTAR) and then the blue one, the robot
     * still, and NECTAR_FRAMES frames of each are read (at most NECTAR_STAGE_TIMEOUT_SEC each, the switch included); the pollen pipeline is selected again for the next look. The calibration fit
     * only uses the pollen. CALNECTAR lines (a pipeline, a look, a blob group) and CALSCAN lines (how long the switch took) go to the log; the PC tool lists where the nectar are.
     */
    public static boolean NECTAR_SCAN = true;
    public static int NECTAR_FRAMES = 6;
    public static double NECTAR_STAGE_TIMEOUT_SEC = 1.2;
    /** A look counts for the fit only when the blob is at least this far inside the picture: a ball cut by the picture's edge has its center in the wrong place. */
    public static double EDGE_MARGIN_DEG = 4.0;
    /** With several yellow blobs: false = the camera's own first (its sort mode, by default the largest), true = the one nearest to where the pollen should be for the assumed mount. */
    public static boolean PICK_NEAREST_TO_PREDICTED = false;
    /** Save a picture on the camera at the center look of every stop (named cal_stop1 ...), for tuning the pipeline in the web interface. */
    public static boolean SNAPSHOTS = false;

    // ---- the turning test ----
    public static boolean TURNING_TEST = true;
    public static double SPIN_RANGE_IN = 36.0, SPIN_HALF_DEG = 18.0, SPIN_POWER_SLOW = 0.22, SPIN_POWER_FAST = 0.4;
    /** Swings (one way across) at each of the two powers. */
    public static int SPIN_SWINGS = 4;

    // ---- driving ----
    public static double MAX_POWER = 0.5, LEG_TIMEOUT_SEC = 6.0, POS_TOL_IN = 1.5, HEADING_TOL_DEG = 1.5;
    /** The robot's origin never comes nearer the pollen than its turning circle plus the pollen plus this. */
    public static double KEEP_OUT_MARGIN_IN = 3.0;
    /** The rectangle the robot's origin may be in (blue frame), and how far outside it the run is stopped. */
    public static double MIN_X_IN = -64.0, MAX_X_IN = 0.0, MIN_Y_IN = 8.0, MAX_Y_IN = 62.0, FENCE_SLACK_IN = 3.0;
    /** The last step backs onto the wall at this power until the robot has stopped, at most this long. */
    public static double BACK_IN_POWER = 0.2, BACK_IN_MAX_SEC = 1.5;
    /** How firmly the fit holds the pollen at where it was placed (PollenCameraFit: 0.25 is about 2 in). */
    public static double PRIOR_DEG_PER_IN = 0.25;

    private enum Kind { LOOK, TURN, HOME }

    private enum Phase { PAUSED, DRIVE, SETTLE, LOOK, SCAN_RED, SCAN_BLUE, TURN, BACK_IN, DONE, STOPPED }

    private static final class Step {
        final Kind kind;
        final PollenCalibrationPlan.Viewpoint view;   // blue frame; null for HOME
        final String label;

        Step(Kind kind, PollenCalibrationPlan.Viewpoint view, String label) {
            this.kind = kind;
            this.view = view;
            this.label = label;
        }
    }

    private String row = "";

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Pollen Camera Calibration", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private static Pose2d forAlliance(double x, double y, double headingRad, boolean blue) {
        return blue ? new Pose2d(x, y, headingRad) : new Pose2d(-x, -y, headingRad + Math.PI);
    }

    private static double degDiff(double aRad, double bRad) {
        return Math.toDegrees(Rotation2d.normalize(aRad - bRad));
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        FtcDashboard dashboard = FtcDashboard.getInstance();
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        final double startX = -(FieldGeometry.HALF_IN - profile.originFromBackIn);   // back against the rear wall (blue frame)
        final double cornerRadius = Math.max(Math.hypot(profile.robotDepthIn - profile.originFromBackIn, profile.robotWidthIn / 2.0), Math.hypot(profile.originFromBackIn, profile.robotWidthIn / 2.0));
        final double pollenRadius = PollenCamera.POLLEN_DIAMETER_IN / 2.0;
        final double keepOut = cornerRadius + pollenRadius + KEEP_OUT_MARGIN_IN;

        boolean blue = true, seededBlue = true;
        Pose2d start = forAlliance(startX, START_Y_IN, 0.0, blue);
        final MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        PinpointLocalizer loc = (PinpointLocalizer) drive.localizer;
        final PollenCamera camera = PollenCamera.tryCreate(hardwareMap);   // null while the switch is off, or without the device
        if (camera != null) camera.start();

        PollenCalibrationPlan plan = null;
        String planProblem = "";
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_right) blue = true;
            if (gamepad1.dpad_left) blue = false;
            if (blue != seededBlue) {
                seededBlue = blue;
                start = forAlliance(startX, START_Y_IN, 0.0, blue);
                drive.setPose(start);
            }
            drive.updatePoseEstimate();
            Pose2d p = drive.getPose();
            boolean poseOk = loc.seedConfirmed && Math.hypot(p.position.x - start.position.x, p.position.y - start.position.y) < 1.5 && Math.abs(degDiff(p.heading.toDouble(), start.heading.toDouble())) < 3.0;
            plan = new PollenCalibrationPlan(startX, START_Y_IN, POLLEN_X_IN, POLLEN_Y_IN, FIRST_LOOK_FWD_IN, FAR_IN, NEAR_IN, SEAM_STOPS, SWEEP_HALF_DEG, SWEEP_STEPS, SPIN_RANGE_IN);
            planProblem = plan.problem(keepOut, MIN_X_IN, MAX_X_IN, MIN_Y_IN, MAX_Y_IN, cornerRadius, -FieldGeometry.HALF_IN);
            PollenCameraModel model = PollenCamera.model();
            int usable = 0;
            for (PollenCalibrationPlan.Viewpoint v : plan.viewpoints) {
                double[] rel = PollenCameraModel.fieldToRobot(v.x, v.y, v.headingRad, POLLEN_X_IN, POLLEN_Y_IN);
                if (PollenCameraModel.inView(model.project(rel[0], rel[1]), PollenCamera.HFOV_DEG, PollenCamera.VFOV_DEG, EDGE_MARGIN_DEG)) usable++;
            }
            Pose2d pollen = forAlliance(POLLEN_X_IN, POLLEN_Y_IN, 0.0, blue);
            telemetry.addLine("POLLEN CAMERA CALIBRATION. Back against the " + (blue ? "REAR" : "AUDIENCE") + " wall at y " + (blue ? "+" : "-") + START_Y_IN + " (the Solo auto start). Keep still.");
            telemetry.addLine(String.format(Locale.US, "ONE pollen on the seam crossing at field (%.0f, %.0f). The garden beside the robot empty. Nothing else yellow on this half.", pollen.position.x, pollen.position.y));
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Pinpoint", "%s   pose %.2f, %.2f, %.1f deg   %s", loc.getDeviceStatus(), p.position.x, p.position.y, p.heading.toDegrees(),
                    poseOk ? "OK" : "WARNING: not at the start pose. Do NOT start; restart the opmode");
            telemetry.addData("Camera", camera == null ? (PollenCamera.LIMELIGHT_PRESENT ? "NOT CONFIGURED ('" + PollenCamera.DEVICE_NAME + "'): a run without the camera"
                    : "switched OFF (PollenCamera.LIMELIGHT_PRESENT): a run without the camera, the driving and the predicted picture only") : camera.statusText());
            if (camera != null) {
                PollenCamera.Frame f = camera.latest();
                telemetry.addData("Camera sees", f.valid ? String.format(Locale.US, "%d blob(s); the first at tx %+.1f, ty %+.1f deg, size %.2f", f.blobs.length, f.blobs[0].txDeg, f.blobs[0].tyDeg, f.blobs[0].area)
                        : "nothing (pipeline " + f.pipelineIndex + " " + f.pipelineType + ")");
            }
            telemetry.addData("Assumed mount", PollenCamera.mount().toString());
            telemetry.addData("Plan", "%d looks at %d stops, nearest %.0f in from the pollen; with the assumed mount the pollen is well inside the picture in %d of them%s", plan.viewpoints.size(),
                    SEAM_STOPS + 1, plan.nearestRangeIn(), usable, TURNING_TEST ? "; then the turning test" : "");
            telemetry.addLine(planProblem.isEmpty() ? "Plan OK." : "PLAN REFUSED: " + planProblem + ". Change the Dashboard values; the robot will not drive.");
            telemetry.addData("Gamepad 1", gamepad1.getGamepadId() != Gamepad.ID_UNASSOCIATED ? "assigned (" + gamepad1.type() + ")" : "NOT ASSIGNED");
            telemetry.addLine("D-pad right = BLUE, left = RED. After Start, HOLD THE RIGHT BUMPER to drive; let go to stop. X skips a step.");
            telemetry.update();
            sleep(40);
        }
        if (isStopRequested()) {
            if (camera != null) camera.stop();
            return;
        }
        RunLog.started();
        final boolean isBlue = blue;
        final PollenCalibrationPlan thePlan = plan;
        final Pose2d pollenField = forAlliance(POLLEN_X_IN, POLLEN_Y_IN, 0.0, isBlue);
        final PollenCameraModel model = PollenCamera.model();
        final PollenCameraModel.Mount mount = PollenCamera.mount();
        RunLog.event(String.format(Locale.US, "PINPOINT START mode %s, seedConfirmed %s, bring-up %.0f ms: %s", loc.startMode, loc.seedConfirmed, loc.bringUpMs, loc.startNote));
        RunLog.event(String.format(Locale.US, "CALSETUP alliance %s, start (%.2f, %.2f, %.1f deg), pollen at field (%.2f, %.2f), %d looks at %d stops (first look %.0f in ahead of the start, seam %.0f to %.0f in, "
                        + "sweep +-%.0f deg in %d), turning test %s at %.0f in; camera %s; keep-out %.1f in, turning circle %.1f in%s",
                isBlue ? "BLUE" : "RED", start.position.x, start.position.y, start.heading.toDegrees(), pollenField.position.x, pollenField.position.y, thePlan.viewpoints.size(), SEAM_STOPS + 1,
                FIRST_LOOK_FWD_IN, FAR_IN, NEAR_IN, SWEEP_HALF_DEG, SWEEP_STEPS, TURNING_TEST ? "ON" : "off", SPIN_RANGE_IN,
                camera == null ? "NONE (predicted picture only)" : camera.statusText(), keepOut, cornerRadius, planProblem.isEmpty() ? "" : " | PLAN REFUSED: " + planProblem));
        RunLog.event(String.format(Locale.US, "CALMOUNT,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%s", mount.fwdIn, mount.leftIn, mount.heightIn, mount.pitchDownDeg, mount.yawDeg, mount.rollDeg,
                PollenCamera.HFOV_DEG, PollenCamera.VFOV_DEG, PollenCamera.POLLEN_DIAMETER_IN, pollenField.position.x, pollenField.position.y, PollenCamera.TY_UP_POSITIVE ? "ty_up" : "ty_down"));
        RunLog.setSampler("x,y,hdg_deg,vx,vy,w_dps,cmd_fwd,cmd_left,cmd_turn,phase,step,pred_tx,pred_ty,ll_new,ll_valid,ll_n,ll_tx,ll_ty,ll_ta,ll_cap_ms,ll_tgt_ms,ll_parse_ms,ll_stale_ms", 0, () -> row);

        List<Step> steps = new ArrayList<>();
        if (planProblem.isEmpty()) {
            for (PollenCalibrationPlan.Viewpoint v : thePlan.viewpoints) steps.add(new Step(Kind.LOOK, v, v.label));
            if (TURNING_TEST) steps.add(new Step(Kind.TURN, thePlan.spinPoint, thePlan.spinPoint.label));
            steps.add(new Step(Kind.HOME, null, "home"));
        }

        int si = 0, usedForFit = 0, looksWithCamera = 0;
        Phase phase = planProblem.isEmpty() ? Phase.PAUSED : Phase.STOPPED;
        String stopped = planProblem.isEmpty() ? "" : "the plan was refused: " + planProblem;
        DriveToPose leg = null;
        ElapsedTime still = new ElapsedTime(), look = new ElapsedTime(), phaseClock = new ElapsedTime();
        // the look in progress
        int frames = 0, misses = 0, maxBlobs = 0;
        final List<double[]> scanBlobs = new ArrayList<>();   // the nectar scan in progress: every blob of every frame of the pipeline asked for
        ElapsedTime scanClock = new ElapsedTime();
        int scanFrames = 0, scanWithBlob = 0, scanMax = 0, scanLook = 0;
        double scanFirstSec = Double.NaN;
        final List<double[]> lookBlobs = new ArrayList<>();   // every blob of every frame of the look: tx, ty, area, width px, height px (2026-12-06: the other pollen in view are located too)
        double sTx = 0, sTy = 0, sTx2 = 0, sTy2 = 0, sTa = 0, sW = 0, sH = 0, sCap = 0, sTgt = 0, sParse = 0, sStale = 0, sTxC = 0, sTyC = 0;
        int nSize = 0;
        // the poses of the last loops: the row of a loop names the blob nearest to where the pollen should be for the pose the robot had when the picture was TAKEN
        final PoseHistory history = new PoseHistory(64);
        final double[] poseThen = new double[6];
        // the turning test in progress
        int swing = 0;
        double swingSign = 1.0;
        List<PollenCameraFit.Sample> fitSamples = new ArrayList<>();
        String last = "", fitLine = "", driftLine = "";
        boolean resultLogged = false;

        while (opModeIsActive()) {
            TelemetryPacket packet = new TelemetryPacket();
            boolean deadman = gamepad1.right_bumper;
            boolean skip = gamepad1.xWasPressed();
            Step step = si < steps.size() ? steps.get(si) : null;
            boolean poseRead = false;
            PoseVelocity2d vel = null;
            if (phase != Phase.DRIVE) {   // a running leg reads the pose itself: once per loop either way
                vel = drive.updatePoseEstimate();
                poseRead = true;
            }

            // ---- the camera, every loop ----
            // A new frame is a new PICTURE (PollenCamera.isNew). Until 2026-12-06 it was a new time of arrival at the hub, which every poll has: 35 to 47 % of the "new" frames were the last picture
            // again, so a look of FRAMES frames held about half as many pictures and the turning test's rows had every other picture twice, the second time older than it reported.
            long frameNs = System.nanoTime();
            PollenCamera.Frame frame = camera == null ? null : camera.latest();
            boolean newFrame = camera != null && camera.isNew(frame);

            if (phase == Phase.DONE || phase == Phase.STOPPED) {
                drive.stop();
            } else if (step == null) {
                phase = Phase.DONE;
            } else if (skip) {
                drive.stop();
                leg = null;
                RunLog.event("CAL step skipped: " + (si + 1) + " " + step.label);
                last = "skipped: " + step.label;
                si++;
                phase = Phase.PAUSED;
            } else if (!deadman) {
                if (phase != Phase.PAUSED) {
                    drive.stop();
                    leg = null;
                    RunLog.event("CAL paused in step " + (si + 1) + " " + step.label + " (" + phase + "): the deadman was released; the step is done again");
                }
                phase = Phase.PAUSED;
            } else {
                if (phase == Phase.PAUSED) {
                    phase = Phase.DRIVE;
                    leg = null;
                }
                Pose2d target = step.kind == Kind.HOME ? forAlliance(startX + 2.0, START_Y_IN, 0.0, isBlue) : forAlliance(step.view.x, step.view.y, step.view.headingRad, isBlue);
                if (phase == Phase.DRIVE) {
                    if (leg == null) leg = new DriveToPose(drive, target).withMaxOutput(MAX_POWER).withTolerance(POS_TOL_IN, HEADING_TOL_DEG).withStiction(true).withTimeout(LEG_TIMEOUT_SEC);
                    poseRead = true;   // the leg reads the pose itself
                    if (!leg.run(packet)) {
                        leg = null;
                        still.reset();
                        phaseClock.reset();
                        if (camera != null && NECTAR_SCAN) camera.setPipeline(PollenCamera.PIPELINE_INDEX);   // the pollen again (the scan left the blue nectar on)
                        if (step.kind == Kind.HOME) {
                            phase = Phase.BACK_IN;
                        } else if (step.kind == Kind.TURN) {
                            phase = Phase.TURN;
                            swing = 0;
                            swingSign = 1.0;
                            RunLog.event(String.format(Locale.US, "CAL TURN start: %d swings of +-%.0f deg at power %.2f, then at %.2f, %.0f in from the pollen", SPIN_SWINGS, SPIN_HALF_DEG, SPIN_POWER_SLOW,
                                    SPIN_POWER_FAST, step.view.rangeIn));
                        } else {
                            phase = Phase.SETTLE;
                        }
                    }
                } else if (phase == Phase.SETTLE) {
                    boolean moving = vel == null || Math.hypot(vel.linearVel.x, vel.linearVel.y) > STILL_IN_PER_S || Math.abs(Math.toDegrees(vel.angVel)) > STILL_DEG_PER_S;
                    if (moving) still.reset();
                    if (still.seconds() >= SETTLE_SEC || phaseClock.seconds() > SETTLE_SEC + 2.0) {
                        phase = Phase.LOOK;
                        look.reset();
                        frames = misses = maxBlobs = nSize = 0;
                        lookBlobs.clear();
                        sTx = sTy = sTx2 = sTy2 = sTa = sW = sH = sCap = sTgt = sParse = sStale = sTxC = sTyC = 0;
                        if (camera != null && SNAPSHOTS && Math.abs(step.view.offsetDeg) < 1e-6) camera.snapshot("cal_stop" + step.view.stop);
                    }
                } else if (phase == Phase.LOOK) {
                    Pose2d pose = drive.getPose();
                    double[] rel = PollenCameraModel.fieldToRobot(pose.position.x, pose.position.y, pose.heading.toDouble(), pollenField.position.x, pollenField.position.y);
                    PollenCameraModel.Picture pred = model.project(rel[0], rel[1]);
                    if (newFrame && (frame.pipelineIndex < 0 || frame.pipelineIndex == PollenCamera.PIPELINE_INDEX)) {   // not the frames of a pipeline that has not switched away yet
                        if (frame.valid && frame.blobs.length > 0) {
                            PollenCamera.Blob b = frame.blobs[0];
                            if (PICK_NEAREST_TO_PREDICTED && pred.inFront) {
                                for (PollenCamera.Blob c : frame.blobs) {
                                    if (Math.hypot(c.txDeg - pred.txDeg, c.tyDeg - pred.tyDeg) < Math.hypot(b.txDeg - pred.txDeg, b.tyDeg - pred.tyDeg)) b = c;
                                }
                            }
                            frames++;
                            maxBlobs = Math.max(maxBlobs, frame.blobs.length);
                            for (PollenCamera.Blob c : frame.blobs) lookBlobs.add(new double[]{c.txDeg, c.tyDeg, c.area, c.widthPx, c.heightPx});
                            sTx += b.txDeg;
                            sTy += b.tyDeg;
                            sTx2 += b.txDeg * b.txDeg;
                            sTy2 += b.tyDeg * b.tyDeg;
                            sTxC += b.txCrossDeg;
                            sTyC += b.tyCrossDeg;
                            sTa += b.area;
                            if (!Double.isNaN(b.widthPx)) {
                                sW += b.widthPx;
                                sH += b.heightPx;
                                nSize++;
                            }
                            sCap += frame.captureMs;
                            sTgt += frame.targetingMs;
                            sParse += frame.parseMs;
                            sStale += frame.stalenessMs;
                        } else {
                            misses++;
                        }
                    }
                    boolean enough = camera == null || frames + misses >= FRAMES;
                    if (enough || look.seconds() > LOOK_TIMEOUT_SEC) {
                        int n = Math.max(1, frames);
                        double tx = sTx / n, ty = sTy / n, txSd = Math.sqrt(Math.max(0.0, sTx2 / n - tx * tx)), tySd = Math.sqrt(Math.max(0.0, sTy2 / n - ty * ty));
                        double range = Math.hypot(rel[0], rel[1]), bearingDeg = Math.toDegrees(Math.atan2(rel[1], rel[0]));
                        boolean predUsable = PollenCameraModel.inView(pred, PollenCamera.HFOV_DEG, PollenCamera.VFOV_DEG, EDGE_MARGIN_DEG);
                        boolean seen = frames >= 3;
                        boolean inside = seen && Math.abs(tx) <= PollenCamera.HFOV_DEG / 2.0 - EDGE_MARGIN_DEG && Math.abs(ty) <= PollenCamera.VFOV_DEG / 2.0 - EDGE_MARGIN_DEG;
                        String cam;
                        if (camera == null) {
                            cam = "no camera";
                        } else if (!seen) {
                            cam = String.format(Locale.US, "camera did NOT see it (%d of %d frames with a blob in %.1f s)", frames, frames + misses, look.seconds());
                        } else {
                            PollenCameraModel.Floor est = model.floor(tx, ty);
                            cam = String.format(Locale.US, "camera %d of %d frames: tx %+.2f (sd %.2f), ty %+.2f (sd %.2f) deg, size %.3f%s, up to %d blob(s), picture age %.0f ms (capture %.0f + targeting %.0f + parse %.0f "
                                            + "+ stale %.0f) | off the prediction by tx %+.2f, ty %+.2f deg | with the assumed mount that is %s%s",
                                    frames, frames + misses, tx, txSd, ty, tySd, sTa / n, nSize > 0 ? String.format(Locale.US, ", %.0f x %.0f px", sW / nSize, sH / nSize) : "", maxBlobs,
                                    (sCap + sTgt + sParse + sStale) / n, sCap / n, sTgt / n, sParse / n, sStale / n, tx - pred.txDeg, ty - pred.tyDeg,
                                    est.valid ? String.format(Locale.US, "%.1f in ahead, %.1f in left: %.1f in from the truth", est.fwdIn, est.leftIn, Math.hypot(est.fwdIn - rel[0], est.leftIn - rel[1]))
                                            : "above the horizon (no floor point)", inside ? "" : " | at the picture's EDGE: not used for the fit");
                        }
                        RunLog.event(String.format(Locale.US, "CAL SAMPLE %d %s | pose (%.2f, %.2f, %.2f deg) | pollen %.2f in ahead, %.2f in left (%.2f in, bearing %+.2f deg) | predicted tx %+.2f, ty %+.2f deg%s | %s",
                                si + 1, step.label, pose.position.x, pose.position.y, pose.heading.toDegrees(), rel[0], rel[1], range, bearingDeg, pred.txDeg, pred.tyDeg,
                                predUsable ? "" : " (not well inside the picture)", cam));
                        RunLog.event(String.format(Locale.US, "CALDATA,%d,%s,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%d",
                                si + 1, step.label.replace(',', ' '), pose.position.x, pose.position.y, pose.heading.toDegrees(), rel[0], rel[1], pred.txDeg, pred.tyDeg, frames, frames + misses,
                                seen ? tx : Double.NaN, seen ? ty : Double.NaN, txSd, tySd, sTa / n, nSize > 0 ? sW / nSize : Double.NaN, nSize > 0 ? sH / nSize : Double.NaN, maxBlobs,
                                sCap / n, sTgt / n, sParse / n, sStale / n, sTxC / n, sTyC / n, inside ? 1 : 0));
                        if (camera != null) logLookBlobs("CALBLOB", si + 1, pose, model, pollenField, lookBlobs, frames + misses);
                        if (seen) looksWithCamera++;
                        if (inside) {
                            fitSamples.add(new PollenCameraFit.Sample(pose.position.x, pose.position.y, pose.heading.toDouble(), tx, ty));
                            usedForFit++;
                        }
                        last = String.format(Locale.US, "%s: %.1f in, %s", step.label, range, camera == null ? String.format(Locale.US, "predicted tx %+.1f ty %+.1f", pred.txDeg, pred.tyDeg)
                                : seen ? String.format(Locale.US, "tx %+.1f ty %+.1f (predicted %+.1f %+.1f)", tx, ty, pred.txDeg, pred.tyDeg) : "NOT SEEN");
                        si++;
                        if (camera != null && NECTAR_SCAN) {
                            scanLook = si;
                            phase = Phase.SCAN_RED;
                            camera.setPipeline(PollenCamera.PIPELINE_RED_NECTAR);
                            scanClock.reset();
                            scanBlobs.clear();
                            scanFrames = scanWithBlob = scanMax = 0;
                            scanFirstSec = Double.NaN;
                        } else {
                            phase = Phase.DRIVE;
                            leg = null;
                        }
                    }
                } else if (phase == Phase.SCAN_RED || phase == Phase.SCAN_BLUE) {
                    int want = phase == Phase.SCAN_RED ? PollenCamera.PIPELINE_RED_NECTAR : PollenCamera.PIPELINE_BLUE_NECTAR;
                    if (newFrame && frame.pipelineIndex == want) {
                        if (Double.isNaN(scanFirstSec)) scanFirstSec = scanClock.seconds();
                        scanFrames++;
                        if (frame.valid && frame.blobs.length > 0) {
                            scanWithBlob++;
                            scanMax = Math.max(scanMax, frame.blobs.length);
                            for (PollenCamera.Blob c : frame.blobs) scanBlobs.add(new double[]{c.txDeg, c.tyDeg, c.area, c.widthPx, c.heightPx});
                        }
                    }
                    if (scanFrames >= NECTAR_FRAMES || scanClock.seconds() > NECTAR_STAGE_TIMEOUT_SEC) {
                        Pose2d pose = drive.getPose();
                        RunLog.event(String.format(Locale.US, "CALSCAN,%d,%d,%.2f,%d,%d,%d,%.2f", scanLook, want, scanFirstSec, scanFrames, scanWithBlob, scanMax, scanClock.seconds()));
                        logLookBlobs("CALNECTAR," + want, scanLook, pose, new PollenCameraModel(PollenCamera.mount(), PollenCamera.NECTAR_DIAMETER_IN / 2.0), pollenField, scanBlobs, scanFrames);
                        scanClock.reset();
                        scanBlobs.clear();
                        scanFrames = scanWithBlob = scanMax = 0;
                        scanFirstSec = Double.NaN;
                        if (phase == Phase.SCAN_RED) {
                            phase = Phase.SCAN_BLUE;
                            camera.setPipeline(PollenCamera.PIPELINE_BLUE_NECTAR);
                        } else {
                            phase = Phase.DRIVE;
                            leg = null;
                        }
                    }
                } else if (phase == Phase.TURN) {
                    Pose2d pose = drive.getPose();
                    double bearing = Math.atan2(pollenField.position.y - pose.position.y, pollenField.position.x - pose.position.x);
                    double off = degDiff(pose.heading.toDouble(), bearing);
                    if (off * swingSign >= SPIN_HALF_DEG) {
                        swing++;
                        swingSign = -swingSign;
                    }
                    if (swing >= 2 * SPIN_SWINGS || phaseClock.seconds() > 40.0) {
                        drive.stop();
                        RunLog.event(String.format(Locale.US, "CAL TURN done: %d swings in %.1f s", swing, phaseClock.seconds()));
                        last = "turning test done";
                        si++;
                        phase = Phase.DRIVE;
                        leg = null;
                    } else {
                        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), swingSign * (swing < SPIN_SWINGS ? SPIN_POWER_SLOW : SPIN_POWER_FAST)));
                    }
                } else if (phase == Phase.BACK_IN) {
                    boolean moving = vel == null || Math.hypot(vel.linearVel.x, vel.linearVel.y) > STILL_IN_PER_S;
                    if (moving || phaseClock.seconds() < 0.3) still.reset();
                    if (still.seconds() >= 0.2 || phaseClock.seconds() > BACK_IN_MAX_SEC) {
                        drive.stop();
                        Pose2d pose = drive.getPose();
                        // into the start pose's own frame: forward is away from the wall, left is along it
                        double[] d = PollenCameraModel.fieldToRobot(start.position.x, start.position.y, start.heading.toDouble(), pose.position.x, pose.position.y);
                        driftLine = String.format(Locale.US, "back on the wall after %.1f s: the pose reads %+.2f in from the wall line and %+.2f deg from square (the drift of the run; the wall fixes both), "
                                + "and %+.2f in along the wall (the wall does not fix that: look where the robot stands)", phaseClock.seconds(), d[0], degDiff(pose.heading.toDouble(), start.heading.toDouble()), d[1]);
                        RunLog.event("CAL DRIFT " + driftLine);
                        si++;
                        phase = Phase.DONE;
                    } else {
                        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-BACK_IN_POWER, 0.0), 0.0));
                    }
                }

                // the fence and the keep-out, while the robot is under its own power
                Pose2d pose = drive.getPose();
                double bx = isBlue ? pose.position.x : -pose.position.x, by = isBlue ? pose.position.y : -pose.position.y;
                double toPollen = Math.hypot(pollenField.position.x - pose.position.x, pollenField.position.y - pose.position.y);
                if (bx < MIN_X_IN - FENCE_SLACK_IN || bx > MAX_X_IN + FENCE_SLACK_IN || by < MIN_Y_IN - FENCE_SLACK_IN || by > MAX_Y_IN + FENCE_SLACK_IN) {
                    stopped = String.format(Locale.US, "FENCE: the robot left its rectangle at (%.1f, %.1f) in step %d", pose.position.x, pose.position.y, si + 1);
                } else if (toPollen < keepOut - 2.0 && phase != Phase.DONE) {
                    stopped = String.format(Locale.US, "TOO NEAR THE POLLEN: %.1f in at (%.1f, %.1f) in step %d", toPollen, pose.position.x, pose.position.y, si + 1);
                }
                if (!stopped.isEmpty() && phase != Phase.STOPPED) {
                    drive.stop();
                    leg = null;
                    phase = Phase.STOPPED;
                    RunLog.event("CAL STOPPED: " + stopped);
                }
            }
            if (!poseRead) drive.updatePoseEstimate();

            if ((phase == Phase.DONE || phase == Phase.STOPPED) && !resultLogged) {
                resultLogged = true;
                drive.stop();
                fitLine = fitAndLog(fitSamples, mount, pollenField, pollenRadius, looksWithCamera, camera != null, stopped);
            }

            // ---- the row of this loop ----
            Pose2d pose = drive.getPose();
            PoseVelocity2d cmd = drive.getLastCommand();
            double[] rel = PollenCameraModel.fieldToRobot(pose.position.x, pose.position.y, pose.heading.toDouble(), pollenField.position.x, pollenField.position.y);
            PollenCameraModel.Picture pred = model.project(rel[0], rel[1]);
            boolean hasBlob = frame != null && frame.valid && frame.blobs.length > 0;
            // The blob of the row: the one nearest to where the pollen should be in THAT picture, which was taken about 57 ms ago (the pose history gives the pose then). Until 2026-12-06 it was the
            // camera's first blob, which changes from one pollen to another when several are in view (the turning tests of the three-pollen runs could not be used for the camera's delay).
            history.add(frameNs, pose.position.x, pose.position.y, pose.heading.toDouble());
            PollenCamera.Blob rowBlob = hasBlob ? frame.blobs[0] : null;
            if (hasBlob && frame.blobs.length > 1 && history.at(frameNs - (long) (frame.ageMs() * 1e6), poseThen)) {
                double[] relThen = PollenCameraModel.fieldToRobot(poseThen[0], poseThen[1], poseThen[2], pollenField.position.x, pollenField.position.y);
                PollenCameraModel.Picture predThen = model.project(relThen[0], relThen[1]);
                if (predThen.inFront) {
                    for (PollenCamera.Blob c : frame.blobs) {
                        if (Math.hypot(c.txDeg - predThen.txDeg, c.tyDeg - predThen.tyDeg) < Math.hypot(rowBlob.txDeg - predThen.txDeg, rowBlob.tyDeg - predThen.tyDeg)) rowBlob = c;
                    }
                }
            }
            row = String.format(Locale.US, "%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.3f,%.3f,%.3f,%s,%d,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.4f,%.1f,%.1f,%.1f,%.1f", pose.position.x, pose.position.y, pose.heading.toDegrees(),
                    vel == null ? Double.NaN : vel.linearVel.x, vel == null ? Double.NaN : vel.linearVel.y, vel == null ? Double.NaN : Math.toDegrees(vel.angVel), cmd.linearVel.x, cmd.linearVel.y, cmd.angVel,
                    phase, Math.min(si + 1, Math.max(1, steps.size())), pred.txDeg, pred.tyDeg, newFrame ? 1 : 0, hasBlob ? 1 : 0, frame == null ? 0 : frame.blobs.length,
                    hasBlob ? rowBlob.txDeg : Double.NaN, hasBlob ? rowBlob.tyDeg : Double.NaN, hasBlob ? rowBlob.area : Double.NaN,
                    frame == null ? Double.NaN : frame.captureMs, frame == null ? Double.NaN : frame.targetingMs, frame == null ? Double.NaN : frame.parseMs, frame == null ? Double.NaN : frame.stalenessMs);
            dashboard.sendTelemetryPacket(packet);
            RunLog.tick();

            telemetry.addLine(phase == Phase.DONE ? "*** DONE: stop the opmode ***" : phase == Phase.STOPPED ? "*** STOPPED: " + stopped + " ***"
                    : phase == Phase.PAUSED ? "*** HOLD THE RIGHT BUMPER TO DRIVE ***" : "DRIVING by itself: let go of the right bumper to stop");
            if (step != null && phase != Phase.DONE && phase != Phase.STOPPED) telemetry.addData("Step", "%d of %d: %s (%s)", si + 1, steps.size(), step.label, phase);
            if (!last.isEmpty()) telemetry.addData("Last", last);
            telemetry.addData("Looks", "%d with the camera, %d good for the fit", looksWithCamera, usedForFit);
            telemetry.addData("Now", "pollen %.1f in ahead, %.1f in left; should be at tx %+.1f, ty %+.1f%s", rel[0], rel[1], pred.txDeg, pred.tyDeg,
                    hasBlob ? String.format(Locale.US, "; camera tx %+.1f, ty %+.1f", rowBlob.txDeg, rowBlob.tyDeg) : camera == null ? "" : "; camera sees nothing");
            if (!driftLine.isEmpty()) telemetry.addData("Drift", driftLine);
            if (!fitLine.isEmpty()) telemetry.addData("Fit", fitLine);
            telemetry.addData("Pose x / y (in), heading (deg)", "%.1f / %.1f / %.1f   %s", pose.position.x, pose.position.y, pose.heading.toDegrees(), loc.getDeviceStatus());
            telemetry.addLine("Hold RB = drive, X = skip this step");
            telemetry.update();
        }
        drive.stop();
        if (!resultLogged) fitAndLog(fitSamples, mount, pollenField, pollenRadius, looksWithCamera, camera != null, "the opmode was stopped in step " + Math.min(si + 1, Math.max(1, steps.size())));
        if (camera != null) camera.stop();
    }

    /** Runs the fit on the looks that are good for it, logs the result, and returns the line for the screen. */
    /**
     * Every blob the camera saw during the look, grouped (blobs within 1.5 deg of each other in tx and ty are one), each with where it is on the floor and in the field for the assumed mount (2026-12-06).
     * One CALBLOB line per group: look, frames it was in, frames of the look, tx, ty, size, width and height in px, floor ahead and left of the robot, field x and y, and the distance in inches from the
     * calibration pollen's place. The PC tool (tools/vision) merges the lines of all looks into a list of the other pollen in view.
     */
    private static void logLookBlobs(String tag, int look, Pose2d pose, PollenCameraModel model, Pose2d pollenField, List<double[]> blobs, int frames) {
        List<double[]> groups = new ArrayList<>();   // sums: tx, ty, area, w, h, count, nSize
        for (double[] b : blobs) {
            double[] g = null;
            for (double[] c : groups) {
                if (Math.hypot(c[0] / c[5] - b[0], c[1] / c[5] - b[1]) <= 1.5) {
                    g = c;
                    break;
                }
            }
            if (g == null) {
                g = new double[7];
                groups.add(g);
            }
            g[0] += b[0];
            g[1] += b[1];
            g[2] += b[2];
            g[5] += 1.0;
            if (!Double.isNaN(b[3])) {
                g[3] += b[3];
                g[4] += b[4];
                g[6] += 1.0;
            }
        }
        for (double[] g : groups) {
            double tx = g[0] / g[5], ty = g[1] / g[5];
            PollenCameraModel.Floor f = model.floor(tx, ty);
            double fx = Double.NaN, fy = Double.NaN, dist = Double.NaN;
            if (f.valid) {
                double[] fld = PollenCameraModel.robotToField(pose.position.x, pose.position.y, pose.heading.toDouble(), f.fwdIn, f.leftIn);
                fx = fld[0];
                fy = fld[1];
                dist = Math.hypot(fx - pollenField.position.x, fy - pollenField.position.y);
            }
            RunLog.event(String.format(Locale.US, "%s,%d,%d,%d,%.2f,%.2f,%.4f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f", tag, look, (int) g[5], frames, tx, ty, g[2] / g[5],
                    g[6] > 0 ? g[3] / g[6] : Double.NaN, g[6] > 0 ? g[4] / g[6] : Double.NaN, f.valid ? f.fwdIn : Double.NaN, f.valid ? f.leftIn : Double.NaN, fx, fy, dist));
        }
    }

    private static String fitAndLog(List<PollenCameraFit.Sample> samples, PollenCameraModel.Mount mount, Pose2d pollenField, double pollenRadius, int looksWithCamera, boolean hasCamera, String stopped) {
        String line;
        if (!hasCamera) {
            line = "no camera in this run: nothing to fit (the log has the predicted picture of every look)";
        } else {
            boolean[] flipped = new boolean[1];
            PollenCameraFit.Result r = PollenCameraFit.fitEitherTySign(samples, PollenCameraFit.startValues(mount, pollenField.position.x, pollenField.position.y), PollenCameraFit.anglesAndPollen(), pollenRadius,
                    PRIOR_DEG_PER_IN, flipped);
            if (!r.problem.isEmpty()) {
                line = String.format(Locale.US, "no fit from %d good looks of %d seen: %s", samples.size(), looksWithCamera, r.problem);
            } else {
                line = String.format(Locale.US, "PITCH_DOWN_DEG %.2f, YAW_DEG %.2f, ROLL_DEG %.2f (enter them in PollenCamera)%s | the pollen was %.1f in from where it was said to be | %s",
                        r.values[PollenCameraFit.PITCH], r.values[PollenCameraFit.YAW], r.values[PollenCameraFit.ROLL],
                        flipped[0] ? "; the camera's ty is positive " + (PollenCamera.TY_UP_POSITIVE ? "DOWN: set TY_UP_POSITIVE false" : "UP: set TY_UP_POSITIVE true") : "",
                        Math.hypot(r.values[PollenCameraFit.POLLEN_X] - pollenField.position.x, r.values[PollenCameraFit.POLLEN_Y] - pollenField.position.y), r.summary());
            }
        }
        RunLog.event("CAL FIT " + line + (stopped.isEmpty() ? "" : " | the run did not finish: " + stopped));
        if (hasCamera && !samples.isEmpty()) {
            // 2026-12-06: with the pollen placed exactly, the lens position is fitted instead (the pollen held where it was placed): the angles then do not hide a sideways lens offset
            boolean[] signOfAngles = new boolean[1];
            PollenCameraFit.fitEitherTySign(samples, PollenCameraFit.startValues(mount, pollenField.position.x, pollenField.position.y), PollenCameraFit.anglesAndPollen(), pollenRadius, PRIOR_DEG_PER_IN, signOfAngles);
            PollenCameraFit.Result l = PollenCameraFit.fitWithTySign(samples, PollenCameraFit.startValues(mount, pollenField.position.x, pollenField.position.y), PollenCameraFit.anglesAndLens(), pollenRadius,
                    PRIOR_DEG_PER_IN, signOfAngles[0]);
            if (l.problem.isEmpty()) {
                RunLog.event(String.format(Locale.US, "CAL FIT LENS (the pollen exactly at its place): PITCH_DOWN_DEG %.2f, YAW_DEG %.2f, ROLL_DEG %.2f, LENS_LEFT_IN %.2f, LENS_HEIGHT_IN %.2f, LENS_FWD_IN %.2f | %s (check the lens values with a tape: height is the least certain, it is 0.9 alike to the pitch)",
                        l.values[PollenCameraFit.PITCH], l.values[PollenCameraFit.YAW], l.values[PollenCameraFit.ROLL], l.values[PollenCameraFit.LEFT], l.values[PollenCameraFit.HEIGHT], l.values[PollenCameraFit.FWD], l.summary()));
            }
        }
        return line;
    }
}
