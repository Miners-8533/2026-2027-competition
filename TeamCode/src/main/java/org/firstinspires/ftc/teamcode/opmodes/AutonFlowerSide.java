package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.motion.InstantAction;
import org.firstinspires.ftc.teamcode.motion.Jostle;
import org.firstinspires.ftc.teamcode.motion.ParallelAction;
import org.firstinspires.ftc.teamcode.motion.SequentialAction;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * AUTON - FLOWER SIDE (2026-12-11, the user's design; built, NOT run). The name was the deleted audience-wall auto's (2026-12-07); this is a new program. Blue frame; red is turned 180 deg about the
 * center. Every piece is Daryl's as of 2026-12-11 (the same switches: DARYL_LAUNCH_MAPS_1D, D2_* aim and release options, D_TELEOP_LOAD_CONTROL, the preload's assumed PPPP and still feed wheel);
 * the values of its own are DuoAutos.FS_*.
 *
 *   1. Start with the back flush to the AUDIENCE wall at y FS_START_Y_IN (8: our rear-wall start (-63.4, 16, 0) mirrored across the field, then over y 12), heading 180. The flywheel spins up, the arm
 *      goes to the launch-ready angle, the robot aims at the AUDIENCE cell (the 2-D grid's aim: the residual here is about +7 deg) and rests aimed until the wait set in INIT (gamepad 1 D-pad up / down in 0.5 s steps, default FS_PRELOAD_NOT_BEFORE_SEC 6 s);
 *      the preload goes the moment it passes.
 *   2. Straight off the wall to x FS_CLEAR_X (room to turn), then the audience-wall flower CENTRED: on the opening's centre line, blue y FS_FLOWER_Y 23.4, straight in at heading 0 (FS_FLOWER_APPROACH_DEG 0); ram, one jostle cycle, straight back-out.
 *   3. To the launch spot FS_LAUNCH (58, 8), nearly on the cell's axis and near the audience wall (the ramp stows in the turn), and the flower pollen into the audience cell (the whole salvo).
 *   4. One nectar at the loading zone's inner audience-side corner (blue 46.6, 59.1): a swoop TOWARD the Blue Wall, heading 90 with the intake leading, on x FS_NECTAR_X from y FS_SWOOP_START_Y
 *      to FS_SWOOP_END_Y (the front 3 in short of the wall), no settle; the full guard as Daryl's swoop.
 *   5. Back to the same launch spot and the nectar into the audience cell (the assumed load FS_ASSUMED_LOAD "N", checked against the track sensors; a mixed reading launches as a mixed salvo).
 *   6. Park toward the loading zone's audience-side corner, x FS_PARK_X 44, the REAR toward the Blue Wall (heading 270) and FS_PARK_REAR_GAP_IN 2 in off it; ramp stowed, flywheel stopped. No time guard (as Daryl).
 */
@Autonomous(name = "Auton - Flower Side", group = "Auto")
public class AutonFlowerSide extends AutonDuoBase {

    @Override
    protected boolean launchMaps1D() {
        return DuoAutos.DARYL_LAUNCH_MAPS_1D;
    }

    @Override
    protected double aimAlignedDeg() {
        return DuoAutos.D2_AIM_ALIGNED_DEG;
    }

    @Override
    protected boolean aimAcceptOnArrival() {
        return DuoAutos.D2_AIM_ACCEPT_ON_ARRIVAL;
    }

    @Override
    protected double releaseMarginDeg() {
        return DuoAutos.D2_RELEASE_MARGIN_DEG;
    }

    @Override
    protected boolean spinBeforeConfigDump() {
        return DuoAutos.D2_SPIN_BEFORE_CONFIG;
    }

    @Override
    protected String launchMapsSwitch() {
        return "DuoAutos.DARYL_LAUNCH_MAPS_1D";
    }

    @Override
    protected String autoName() {
        return "Auton - Flower Side";
    }

    @Override
    protected Pose2d blueStart(ChassisProfile profile) {
        return DuoKit.pose(wallStartX(profile, 1.0), DuoAutos.FS_START_Y_IN, 180.0);
    }

    @Override
    protected String placementText(boolean blue) {
        return "Back against the " + (blue ? "AUDIENCE" : "REAR") + " wall at y " + (blue ? "+" : "-") + DuoAutos.FS_START_Y_IN + " (beside the centre line), facing the field.";
    }

    /** The preload wait of this run, set in INIT (D-pad up / down), from DuoAutos.FS_PRELOAD_NOT_BEFORE_SEC. */
    private double waitSec = Double.NaN;
    private boolean upWas = false, downWas = false;

    @Override
    protected String initSettings(com.qualcomm.robotcore.hardware.Gamepad g) {
        if (Double.isNaN(waitSec)) waitSec = DuoAutos.FS_PRELOAD_NOT_BEFORE_SEC;
        if (g.dpad_up && !upWas) waitSec = Math.min(DuoAutos.FS_WAIT_MAX_SEC, waitSec + DuoAutos.FS_WAIT_STEP_SEC);
        if (g.dpad_down && !downWas) waitSec = Math.max(0.0, waitSec - DuoAutos.FS_WAIT_STEP_SEC);
        upWas = g.dpad_up;
        downWas = g.dpad_down;
        return String.format(java.util.Locale.US, "PRELOAD WAIT: %.1f s after Start   (D-pad up / down: +/- %.1f s, 0 to %.0f)", waitSec, DuoAutos.FS_WAIT_STEP_SEC, DuoAutos.FS_WAIT_MAX_SEC);
    }

    @Override
    protected Action buildAuto(Context c) {
        final double wait = Double.isNaN(waitSec) ? DuoAutos.FS_PRELOAD_NOT_BEFORE_SEC : waitSec;
        RunLog.event(String.format(java.util.Locale.US, "AUTO FLOWER SIDE preload wait %.1f s (set in INIT; default FS_PRELOAD_NOT_BEFORE_SEC %.1f)", wait, DuoAutos.FS_PRELOAD_NOT_BEFORE_SEC));
        MecanumDrive drive = c.drive;
        Mechanisms m = c.mechanisms;
        DuoKit k = c.kit;
        boolean blue = c.blue;
        k.fastLegs(DuoAutos.P_LEG_MAX_POWER, DuoAutos.P_CROSS_MAX_POWER, DuoAutos.P_PASS_SETTLE_SEC);
        m.setPusherCheckAfterSalvo(DuoAutos.D2_PUSHER_CHECK);   // as Daryl: no pusher check after a salvo, the encoder re-home instead
        RunLog.event("AUTO pusher check after a salvo: " + (DuoAutos.D2_PUSHER_CHECK ? "ON" : "OFF (the encoder re-home instead; DuoAutos.D2_PUSHER_CHECK)"));
        m.setManualLoadControl(DuoAutos.D_TELEOP_LOAD_CONTROL);   // as Daryl: the feed wheel as the TeleOp; no launch-ready requests (ready())
        if (DuoAutos.D_TELEOP_LOAD_CONTROL) RunLog.event("AUTO TeleOp load control (DuoAutos.D_TELEOP_LOAD_CONTROL): feed wheel forward with the intake, the arm at HOLD until each salvo (no launch-ready requests)");

        HiveTarget audCell = DuoKit.cellForAlliance(HiveTarget.BLUE_AUDIENCE, blue);   // blue: audience, red: rear (the cell on our start side)
        m.setOpenCell(audCell);

        // the launch spot for the flower and the nectar salvos, with the grid's aim (the bearing plus the grid's residual there)
        Pose2d launchXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FS_LAUNCH_X, DuoAutos.FS_LAUNCH_Y, 0.0), blue);
        LaunchGridMap.Result grid = DuoKit.launchData(audCell, launchXY.position.x, launchXY.position.y, blue);
        double aim = grid.hasValues()
                ? Math.atan2(audCell.y - launchXY.position.y, audCell.x - launchXY.position.x) + Math.toRadians(grid.residualDeg)
                : TargetLock.aimHeadingRad(launchXY.position.x, launchXY.position.y, audCell, 0.0);
        Pose2d launchSpot = new Pose2d(launchXY.position.x, launchXY.position.y, aim + Math.toRadians(DuoAutos.FS_LAUNCH_TRIM_DEG));

        // the audience-wall flower on its centre line, straight in (or turned FS_FLOWER_APPROACH_DEG); the back-out square
        double flowerHeading = DuoAutos.FLOWER_HEADING_DEG + DuoAutos.FS_FLOWER_APPROACH_DEG;
        Pose2d flowerPre = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_PRE_X, DuoAutos.FS_FLOWER_Y, flowerHeading), blue);
        Pose2d flowerRam = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_AT_X + DuoAutos.FLOWER_RAM_OVERSHOOT_IN, DuoAutos.FS_FLOWER_Y, flowerHeading), blue);
        Pose2d flowerBack = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_AT_X - DuoAutos.FLOWER_BACKOFF_IN, DuoAutos.FS_FLOWER_Y, DuoAutos.FLOWER_HEADING_DEG), blue);
        double flowerAimTurn = DuoKit.forAlliance(DuoKit.pose(0, 0, DuoAutos.FLOWER_HEADING_DEG), blue).heading.toDouble();

        // the nectar swoop toward the Blue Wall through the loading zone's inner audience-side corner, heading 90 (the intake leading)
        Pose2d swoopStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FS_NECTAR_X, DuoAutos.FS_SWOOP_START_Y, 90.0), blue);
        Pose2d swoopEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FS_NECTAR_X, DuoAutos.FS_SWOOP_END_Y, 90.0), blue);

        Pose2d clear = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FS_CLEAR_X, DuoAutos.FS_START_Y_IN, 180.0), blue);   // off the wall before the turn
        double parkY = FieldGeometry.HALF_IN - c.profile.originFromBackIn - DuoAutos.FS_PARK_REAR_GAP_IN;   // the rear FS_PARK_REAR_GAP_IN off the Blue Wall
        Pose2d park = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FS_PARK_X, parkY, DuoAutos.FS_PARK_HEADING_DEG), blue);

        RunLog.event(String.format(java.util.Locale.US, "AUTO FLOWER SIDE plan (blue frame): start (audience wall, y %.1f), preload not before %.1f s, flower centred on y %.1f (turned %+.0f deg), "
                + "launch spot (%.1f, %.1f) aim %.1f deg (grid %s), nectar swoop toward the wall at x %.1f from y %.1f to %.1f (power %.2f), assumed %s, park (%.1f, %.1f) heading %.0f",
                DuoAutos.FS_START_Y_IN, wait, DuoAutos.FS_FLOWER_Y, DuoAutos.FS_FLOWER_APPROACH_DEG,
                DuoAutos.FS_LAUNCH_X, DuoAutos.FS_LAUNCH_Y, Math.toDegrees(launchSpot.heading.toDouble()), grid.hasValues() ? "values" : "none, formula aim",
                DuoAutos.FS_NECTAR_X, DuoAutos.FS_SWOOP_START_Y, DuoAutos.FS_SWOOP_END_Y, DuoAutos.FS_SWOOP_POWER, DuoAutos.FS_ASSUMED_LOAD,
                DuoAutos.FS_PARK_X, parkY, DuoAutos.FS_PARK_HEADING_DEG));

        final DuoKit.FullGuard swoopGuard = new DuoKit.FullGuard(m, "nectar swoop", DuoAutos.D2_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        return new SequentialAction(
                // 1. spin up, the arm to launch-ready, aim at the audience cell (the grid's aim) and wait (set in INIT); then the preload (4 assumed, as Daryl's)
                new InstantAction(() -> m.setLaunchGrid(true, "Auton - Flower Side, from Start (the preload: the grid's flywheel speed)")),
                ready(m),
                new InstantAction(() -> {
                    m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN);
                    if (DuoAutos.D_PRELOAD_FEED_WHEEL_STILL) m.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
                    m.setNextSalvoPulseScale(DuoAutos.PRELOAD_PULSE_SCALE, "the preload (DuoAutos.PRELOAD_PULSE_SCALE)");   // 2026-12-12 (user): pulse 3 shorter, the 4th pollen flew long
                    if (!m.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, "the preload, at Start")) m.setNextLaunchApproach();
                }),
                k.aimWaitLaunch(drive, m, audCell, blue, "preload", DuoAutos.FS_PRELOAD_TRIM_DEG, "preload wait (set in INIT)", wait, true),

                // 2. the audience-wall flower, centred: pre-position, ramp, ram, jostle, straight back-out
                new InstantAction(m::requestDeploy),
                k.passLeg("off the wall (room to turn)", drive, clear),
                k.note("To the audience flower pre-position on its centre line, turning to the flower"),
                k.wallPreLegSettle("flower pre-position (centred)", drive, flowerPre, DuoAutos.D2_PRE_SETTLE_SEC),
                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                k.note("Intake ON: audience flower (held IN)"),
                m.setIntake(true),
                m.forceIntakeIn(true),
                k.flowerRamLeg("ram the flower", drive, flowerRam, DuoAutos.FS_FLOWER_APPROACH_DEG != 0.0 ? AutonSolo.FLOWER_RAM_MAX_TURN : Double.NaN),
                k.timed("flower jostle", new Jostle(drive, k.jostleDone(m, DuoAutos.FS_FLOWER_JOSTLE_DEADLINE_SEC),
                        () -> m.counter == null ? 0 : m.counter.count(), DuoAutos.FLOWER_PAUSE_MAX_SEC)),
                k.backOutPassLeg("flower back-out (straight, not stopping)", drive, flowerBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),

                // 3. the flower salvo from the centred launch spot (the ramp stows in the turn)
                ready(m),
                k.readyWhenClose(k.stowWhenTurned(k.launchLeg("launch spot (flower)", drive, launchSpot), drive, m, flowerAimTurn), drive, m, launchSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                k.launchOnGrid(drive, m, audCell, blue, "flower pollen", DuoAutos.FS_LAUNCH_TRIM_DEG),
                DuoAutos.D2_FORCED_INTAKE_RELEASE ? new SequentialAction(m.forceIntakeIn(false), m.setIntake(true)) : new InstantAction(() -> { }),

                // 4. one nectar: the swoop toward the Blue Wall through the loading zone's inner audience-side corner, the intake leading, no settle
                new InstantAction(() -> m.setAssumedLoad(DuoAutos.FS_ASSUMED_LOAD, DuoAutos.D2_CHECK_LOAD)),
                new InstantAction(() -> m.startNectarCheck("nectar swoop")),   // the ALLIANCE CHECK (2026-12-12, user): a sure nectar picked up here is our colour; to the TeleOp by PoseStorage
                k.note("Nectar swoop: toward the Blue Wall through the loading zone corner nearest us, intake ON"),
                new ParallelAction(swoopGuard, new SequentialAction(
                        k.passLeg("nectar swoop start", drive, swoopStart),
                        k.timed("drive: nectar swoop (through the nectar)", new DriveToPose(drive, swoopEnd).withMaxOutput(DuoAutos.FS_SWOOP_POWER)
                                .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.FS_SWOOP_MAX_SEC)),

                        // 5. back to the same launch spot
                        ready(m),
                        k.readyWhenClose(k.launchLeg("launch spot (nectar)", drive, launchSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, launchSpot,
                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC),
                        new InstantAction(swoopGuard::finish))),
                new InstantAction(swoopGuard::release),
                new InstantAction(() -> m.setMixedSalvoAllowed(true)),   // a leftover pollen with the nectar launches each at its own speed
                k.launchOnGrid(drive, m, audCell, blue, "nectar (assumed " + DuoAutos.FS_ASSUMED_LOAD + ")", DuoAutos.FS_LAUNCH_TRIM_DEG),
                new InstantAction(() -> m.setMixedSalvoAllowed(false)),

                // 6. the park toward the loading zone's audience-side corner, the rear toward the Blue Wall and off it
                k.note("Park: toward the loading zone's audience-side corner, the rear to the Blue Wall, full power"),
                k.parkLeg("park (full power)", drive, park),
                k.timed("ramp stow (final)", k.rampTo(m, false)),
                new InstantAction(m::stopFlywheel)
        );
    }

    /** The launch-ready request: nothing with D_TELEOP_LOAD_CONTROL (the arm stays at HOLD until the salvo, as in the TeleOp, Solo and Daryl). */
    private static Action ready(Mechanisms m) {
        return new InstantAction(() -> { if (!DuoAutos.D_TELEOP_LOAD_CONTROL) m.requestLaunchReady(); });
    }
}
