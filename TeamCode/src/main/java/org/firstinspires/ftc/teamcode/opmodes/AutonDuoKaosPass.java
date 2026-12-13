package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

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

import java.util.Locale;

/**
 * KAOS PASS (2026-12-12, the user's design for playing with team 8646 KAOS; built, NOT run). Plan and pictures: specs/kaos-auto-plan.md, robot-logs/plots/kaos-plan. Supremo up to the garden, then different.
 * KAOS launches its preload and its flower salvo only into the blue AUDIENCE cell (timer, no tip detection); everything of ours after the garden goes into the REAR cell. Blue frame; red is turned 180 deg
 * about the center. The new values are DuoAutos.K_*; the rest is Supremo's / Daryl's (S_*, D_*, D2_*).
 *
 *   1. Preload into the REAR cell (as Supremo).
 *   2. Garden slide and jam kick (as Supremo), then ONE straight full-power leg to the audience spot (56, 36), no east helper; ALL 4 garden pollen into the AUDIENCE cell.
 *   3. THE NECTAR CARRY: the arm to K_GRAB_BLOCK_DEG (closes the track), the intake IN at K_GRAB_INTAKE_SCALE; a slow approach straight at the Blue Wall at x K_GRAB_X picks up our 2 nectar into the intake's
 *      mouth; back off; carry them along y K_CARRY_Y at heading 180 into the rear/Blue Wall corner at heading 135; back off one nectar with the intake OUT gently (it runs on to the flower pre-position).
 *   4. The Blue Wall flower (as Supremo); to the rear launch spot; WAIT until K_FLOWER_SALVO_NOT_BEFORE_SEC (21.5) for tip 2; the flower salvo into the REAR cell.
 *   5. The corner grab: into the corner with the intake on (the 2 nectar), the turn to heading -90 in place, sideways to the reversed slide's start, the slide at K_SLIDE_POWER, the blind salvo (mixed allowed)
 *      into the REAR cell. Skipped after K_GATHER_LATEST_START_SEC.
 *   6. The PARK DASH (K_PARK_DASH): the drive FLOATs; through the via (-20, 44) at heading K_PARK_HEADING_DEG, not stopping, straight to the stop pose (K_PARK_X, K_PARK_Y) in the loading zone. If the auto ends
 *      first, the coast carries it on along the same line.
 */
@Disabled   // user, 2026-12-13: KAOS Pass hidden, Clover is the auto for KAOS (KAOS keeps its tip detection)
@Autonomous(name = "Auton - KAOS Pass", group = "Auto")
public class AutonDuoKaosPass extends AutonDuoBase {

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
        return "Auton - KAOS Pass";
    }

    @Override
    protected Pose2d blueStart(ChassisProfile profile) {
        return DuoKit.pose(wallStartX(profile, -1.0), DuoAutos.G_START_Y_IN, 0.0);
    }

    @Override
    protected String placementText(boolean blue) {
        return "Back against the REAR wall at y " + (blue ? "+" : "-") + DuoAutos.G_START_Y_IN + ", facing the field.";
    }

    @Override
    protected Action buildAuto(Context c) {
        MecanumDrive drive = c.drive;
        Mechanisms m = c.mechanisms;
        DuoKit k = c.kit;
        final DuoKit.BeamGather wallGather = new DuoKit.BeamGather(m);
        boolean blue = c.blue;
        ChassisProfile profile = c.profile;
        k.fastLegs(DuoAutos.P_LEG_MAX_POWER, DuoAutos.P_CROSS_MAX_POWER, DuoAutos.P_PASS_SETTLE_SEC);
        m.setPusherCheckAfterSalvo(DuoAutos.D2_PUSHER_CHECK);
        RunLog.event("AUTO pusher check after a salvo: " + (DuoAutos.D2_PUSHER_CHECK ? "ON" : "OFF (the encoder re-home instead; DuoAutos.D2_PUSHER_CHECK)"));
        m.setManualLoadControl(DuoAutos.D_TELEOP_LOAD_CONTROL);
        if (DuoAutos.D_TELEOP_LOAD_CONTROL) RunLog.event("AUTO TeleOp load control (DuoAutos.D_TELEOP_LOAD_CONTROL): feed wheel forward with the intake, the arm at HOLD until each salvo (no launch-ready requests)");

        HiveTarget rearCell = DuoKit.cellForAlliance(HiveTarget.BLUE_REAR, blue);
        HiveTarget audCell = DuoKit.cellForAlliance(HiveTarget.BLUE_AUDIENCE, blue);
        m.setOpenCell(rearCell);

        // the audience launch spot (56, 36), the grid's aim (as Supremo)
        Pose2d audXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_LAUNCH_X, DuoAutos.D_LAUNCH_Y, 0.0), blue);
        LaunchGridMap.Result audGrid = DuoKit.launchData(audCell, audXY.position.x, audXY.position.y, blue);
        double audAim = audGrid.hasValues()
                ? Math.atan2(audCell.y - audXY.position.y, audCell.x - audXY.position.x) + Math.toRadians(audGrid.residualDeg)
                : TargetLock.aimHeadingRad(audXY.position.x, audXY.position.y, audCell, 0.0);
        Pose2d audSpot = new Pose2d(audXY.position.x, audXY.position.y, audAim + Math.toRadians(DuoAutos.D_GRID_TRIM_DEG));

        // the garden slide (as Supremo)
        double sideIn = profile.originFromSideIn();
        double slideFlushX = -(FieldGeometry.HALF_IN - sideIn);
        double slideFlushY = FieldGeometry.HALF_IN - profile.originFromFrontIn();
        Pose2d slidePre = DuoKit.forAlliance(DuoKit.pose(slideFlushX + AutonSolo.GARDEN_SLIDE_PRE_GAP_IN, AutonSolo.GARDEN_SLIDE_PRE_Y, 90.0), blue);
        Pose2d slidePress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - AutonSolo.GARDEN_SLIDE_INTO_WALL_IN, slideFlushY + AutonSolo.GARDEN_SLIDE_OVERSHOOT_IN, 90.0), blue);
        double flowerHeading = DuoAutos.FLOWER_HEADING_DEG + DuoAutos.D_FLOWER_APPROACH_DEG;

        // the Blue Wall flower (as Supremo)
        Pose2d wallPre = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_PRE_X, DuoAutos.FLOWER_PRE_Y, flowerHeading))), blue);
        Pose2d wallRam = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X + DuoAutos.FLOWER_RAM_OVERSHOOT_IN, DuoAutos.FLOWER_AT_Y, flowerHeading))), blue);
        Pose2d wallBack = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X - DuoAutos.FLOWER_BACKOFF_IN, DuoAutos.FLOWER_AT_Y, DuoAutos.FLOWER_HEADING_DEG))), blue);

        // the rear launch spot (-55.6, 26.2), the grid's aim (as Supremo)
        Pose2d rearXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_REAR_LAUNCH_X, DuoAutos.D_REAR_LAUNCH_Y, 0.0), blue);
        LaunchGridMap.Result rearGrid = DuoKit.launchData(rearCell, rearXY.position.x, rearXY.position.y, blue);
        double rearAim = rearGrid.hasValues()
                ? Math.atan2(rearCell.y - rearXY.position.y, rearCell.x - rearXY.position.x) + Math.toRadians(rearGrid.residualDeg)
                : TargetLock.aimHeadingRad(rearXY.position.x, rearXY.position.y, rearCell, 0.0);
        Pose2d rearSpot = new Pose2d(rearXY.position.x, rearXY.position.y, rearAim + Math.toRadians(DuoAutos.D_REAR_TRIM_DEG));

        // THE NECTAR CARRY (K_*)
        Pose2d grabStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_GRAB_X, DuoAutos.K_GRAB_START_Y, 90.0), blue);
        Pose2d grabAt = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_GRAB_X, DuoAutos.K_GRAB_AT_Y, 90.0), blue);
        Pose2d grabBack = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_GRAB_X, DuoAutos.K_GRAB_BACK_Y, 90.0), blue);
        Pose2d carryPass = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_CARRY_PASS_X, DuoAutos.K_CARRY_Y, 180.0), blue);
        Pose2d corner = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_CORNER_X, DuoAutos.K_CORNER_Y, 135.0), blue);
        double diag = Math.sqrt(0.5);   // the corner diagonal: back off along (+x, -y), press along (-x, +y) in the blue frame
        Pose2d release = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_CORNER_X + DuoAutos.K_RELEASE_BACKOFF_IN * diag, DuoAutos.K_CORNER_Y - DuoAutos.K_RELEASE_BACKOFF_IN * diag, 135.0), blue);
        Pose2d cornerPress = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_CORNER_X - DuoAutos.K_CORNER_PRESS_IN * diag, DuoAutos.K_CORNER_Y + DuoAutos.K_CORNER_PRESS_IN * diag, 135.0), blue);
        Pose2d cornerTurn = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_CORNER_X, DuoAutos.K_CORNER_Y, -90.0), blue);

        // the reversed gather (Supremo's poses; the power K_SLIDE_POWER)
        final DuoKit.FullGuard fullGuard = new DuoKit.FullGuard(m, "blind gather", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        Pose2d rgStart = DuoKit.forAlliance(DuoKit.pose(slideFlushX + DuoAutos.S_RG_START_GAP_IN, DuoAutos.S_RG_START_Y, -90.0), blue);
        Pose2d rgEnd = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_RG_INTO_WALL_IN, DuoAutos.S_RG_END_Y, -90.0), blue);

        // the park dash
        Pose2d parkVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.K_PARK_HEADING_DEG), blue);
        Pose2d parkStop = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_PARK_X, DuoAutos.K_PARK_Y, DuoAutos.K_PARK_HEADING_DEG), blue);

        RunLog.event(String.format(Locale.US, "AUTO KAOS PASS plan: preload (rear), garden slide, %s garden salvo (audience), the nectar carry from x %.1f into the corner (%.1f, %.1f), the Blue Wall flower, "
                        + "its salvo (rear) not before %.1f s, %s, %s (blue frame)", DuoAutos.K_GARDEN_ALL ? "a FULL" : "a PARTIAL", DuoAutos.K_GRAB_X, DuoAutos.K_CORNER_X, DuoAutos.K_CORNER_Y,
                DuoAutos.K_FLOWER_SALVO_NOT_BEFORE_SEC, DuoAutos.K_CORNER_GRAB ? "the corner grab + reversed slide + blind salvo (rear)" : "no corner grab",
                DuoAutos.K_PARK_DASH ? String.format(Locale.US, "the park dash to (%.1f, %.1f) at %.0f deg%s", DuoAutos.K_PARK_X, DuoAutos.K_PARK_Y, DuoAutos.K_PARK_HEADING_DEG, DuoAutos.K_PARK_FLOAT ? ", drive FLOAT" : "") : "no park"));

        return new SequentialAction(
                // 1. the preload into the rear cell (as Supremo)
                new InstantAction(() -> m.setLaunchGrid(true, "Auton - KAOS Pass, from Start (the preload: the grid's flywheel speed only)")),
                ready(m),
                new InstantAction(() -> {
                    m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN);
                    if (DuoAutos.D_PRELOAD_FEED_WHEEL_STILL) m.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
                    if (!m.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, "the preload, at Start")) m.setNextLaunchApproach();
                }),
                k.launch(drive, m, rearCell, blue, "preload", DuoAutos.D_PRELOAD_TRIM_DEG),

                // 2. the garden slide and jam kick (as Supremo)
                k.note("Garden slide: to the pre-position at heading 90, the side to the rear wall"),
                k.slidePreLeg("garden slide pre-position", drive, slidePre),
                k.note("Intake ON: garden slide along the rear wall into the corner"),
                m.setIntake(true),
                k.slideLegUntilStill("garden slide (along the wall into the corner)", drive, slidePress, DuoAutos.D2_SLIDE_MIN_SEC, DuoAutos.D2_SLIDE_STILL_IN_PER_S, DuoAutos.D2_SLIDE_STILL_LOOPS),
                new InstantAction(() -> { if (DuoAutos.D_GARDEN_KICK) m.scheduleIntakeKick(AutonSolo.GARDEN_KICK_AFTER_SEC, AutonSolo.GARDEN_KICK_SEC, AutonSolo.GARDEN_KICK_POWER, AutonSolo.GARDEN_KICK_CHECK_SEC, "garden jam kick"); }),

                // ... one straight full-power leg to the audience spot (no east helper, user 2026-12-12), the garden pollen into the AUDIENCE cell
                new InstantAction(() -> m.setOpenCell(audCell)),
                ready(m),
                k.readyWhenClose(k.launchLeg("audience launch spot (straight from the garden, no helper)", drive, audSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, audSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                DuoAutos.K_GARDEN_ALL
                        ? k.launchOnGrid(drive, m, audCell, blue, "garden pollen (all, audience cell)", DuoAutos.D_GRID_TRIM_DEG)
                        : new SequentialAction(
                                k.timed("aim: garden pollen (partial)", DuoKit.withLaunchData(new org.firstinspires.ftc.teamcode.motion.AimAtCell(drive, audCell, blue, DuoAutos.D_GRID_TRIM_DEG, 0.0))),
                                k.timed("partial salvo: garden pollen", m.launchPartial(DuoAutos.S_GARDEN_PARTIAL_COUNT, DuoAutos.D2_PARTIAL_RELEASE_MARGIN_DEG))),

                // 3. THE NECTAR CARRY: the arm closes the track (once it has stopped after the salvo), the intake IN slowly, the slow approach at the Blue Wall
                new InstantAction(() -> m.setOpenCell(rearCell)),
                k.note("Nectar carry: the arm across the track, the intake IN slowly; to the grab start"),
                new InstantAction(() -> m.setCarryMode(Mechanisms.CarryMode.HOLD, DuoAutos.K_GRAB_INTAKE_SCALE, "the nectar grab")),
                new ParallelAction(
                        k.timed("drive: nectar grab start", new DriveToPose(drive, grabStart).withMaxOutput(DuoAutos.D2_LONG_LEG_POWER)
                                .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(2.5)),
                        armWhenStill(m, true, 2.0)),
                k.timed("drive: nectar grab approach (into the Blue Wall, the wall jams them into the intake)", new DriveToPose(drive, grabAt).withMaxOutput(DuoAutos.K_GRAB_APPROACH_POWER)
                        .withTolerance(DuoAutos.K_GRAB_AT_TOL_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.K_GRAB_APPROACH_MAX_SEC)),
                k.timed("drive: nectar grab back-off", new DriveToPose(drive, grabBack).withMaxOutput(DuoAutos.K_GRAB_BACK_POWER)
                        .withTolerance(DuoAutos.D2_PASS_TOL_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(1.0)),
                new InstantAction(() -> m.setCarryMode(Mechanisms.CarryMode.HOLD, DuoAutos.K_CARRY_INTAKE_SCALE, "the nectar carry to the corner (0: the intake stopped, the nectar held by its grip)")),
                k.note("Nectar carry: along the Blue Wall side at heading 180, into the corner"),
                k.timed("drive: nectar carry (not stopping)", new DriveToPose(drive, carryPass).withMaxOutput(DuoAutos.K_CARRY_POWER)
                        .withTolerance(DuoAutos.D2_PASS_TOL_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(3.0)),
                k.timed("drive: nectar carry into the corner", new DriveToPose(drive, corner).withMaxOutput(DuoAutos.K_CARRY_POWER)
                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.K_CORNER_MAX_SEC)),
                k.note("Nectar release: back off one nectar, the intake OUT gently"),
                new InstantAction(() -> m.setCarryMode(Mechanisms.CarryMode.RELEASE, DuoAutos.K_RELEASE_OUT_SCALE, "the nectar release in the corner")),
                k.timed("drive: nectar release back-off", new DriveToPose(drive, release).withMaxOutput(DuoAutos.K_RELEASE_POWER)
                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(1.0)),
                k.timed("nectar release dwell (the outtake on)", new org.firstinspires.ftc.teamcode.motion.SleepAction(DuoAutos.K_RELEASE_DWELL_SEC)),

                // 4. the Blue Wall flower (as Supremo); the outtake runs on until the pre-position, the arm goes back to its rest spot on the way
                new InstantAction(m::requestDeploy),
                k.note("To the Blue Wall flower pre-position (the outtake still on)"),
                new ParallelAction(
                        k.wallPreLegSettle("wall flower pre-position", drive, wallPre, DuoAutos.D2_PRE_SETTLE_SEC, DuoAutos.WALL_FLOWER_PRE_POS_TOL_IN),
                        armWhenStill(m, false, 2.0)),
                new InstantAction(() -> m.setCarryMode(Mechanisms.CarryMode.NONE, 1.0, "the carry is over: at the flower pre-position")),
                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                k.note("Intake ON: Blue Wall flower (held IN)"),
                m.setIntake(true),
                m.forceIntakeIn(true),
                new InstantAction(wallGather::mark),
                k.flowerRamLeg("ram the wall flower", drive, wallRam, DuoAutos.D_FLOWER_APPROACH_DEG != 0.0 ? AutonSolo.FLOWER_RAM_MAX_TURN : Double.NaN),
                k.timed("wall flower jostle", new Jostle(drive, DuoAutos.D2_WALL_LEAVE_ON_FOUR
                        ? k.doneOrFourIn(k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC), wallGather, DuoAutos.D2_WALL_FOUR, DuoAutos.D2_WALL_FOUR_QUIET_SEC)
                        : k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC),
                        () -> m.counter == null ? 0 : m.counter.count(), DuoAutos.FLOWER_PAUSE_MAX_SEC)),
                DuoAutos.D2_WALL_LEAVE_ON_FOUR ? k.timed("wall flower extra press", k.pressUntilFourIn("GATHER wall flower extra press", drive, wallGather, DuoAutos.D2_WALL_FOUR,
                        DuoAutos.D2_WALL_FOUR_QUIET_SEC, DuoAutos.D2_WALL_EXTRA_PRESS_SEC)) : new InstantAction(() -> { }),
                k.backOutPassLeg("wall flower back-out (straight, not stopping)", drive, wallBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                new InstantAction(m::requestStowNow),
                ready(m),
                k.readyWhenClose(k.launchLeg("rear launch spot (wall flower)", drive, rearSpot), drive, m, rearSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                        DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),
                k.waitUntil("flower salvo (tip 2 from KAOS's flower salvo)", DuoAutos.K_FLOWER_SALVO_NOT_BEFORE_SEC),
                k.launchOnGrid(drive, m, rearCell, blue, "wall flower pollen (rear cell)", DuoAutos.D_REAR_TRIM_DEG),

                // 5. the corner grab of the 2 nectar, the turn in place, the reversed slide, the blind salvo (rear cell)
                DuoAutos.K_CORNER_GRAB
                        ? k.unlessLate("corner grab + blind gather", DuoAutos.K_GATHER_LATEST_START_SEC, new SequentialAction(
                                k.note("Corner grab: the intake into the corner where the 2 nectar were left"),
                                m.forceIntakeIn(false),
                                m.setIntake(true),
                                new InstantAction(() -> m.startNectarCheck("corner grab")),
                                new ParallelAction(fullGuard, new SequentialAction(
                                        k.timed("drive: to the corner (grab)", new DriveToPose(drive, corner).withMaxOutput(DuoAutos.D2_LONG_LEG_POWER)
                                                .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.K_CORNER_MAX_SEC)),
                                        k.timed("drive: corner press (grab)", new DriveToPose(drive, cornerPress).withMaxOutput(DuoAutos.K_CORNER_PRESS_POWER)
                                                .withTolerance(0.5, 2.0).withSettle(0.0).withTimeout(DuoAutos.K_CORNER_GRAB_SEC)),
                                        k.timed("drive: turn to -90 in place (room to turn)", new DriveToPose(drive, cornerTurn).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.S_TURN_TOL_DEG)
                                                .withSettle(0.0).withTimeout(1.2)),
                                        k.passLeg("reversed gather start (sideways from the corner)", drive, rgStart),
                                        ready(m),
                                        k.readyWhenClose(k.slideUntilY("reversed wall slide (back along the rear wall toward the start, full power)", drive, rgEnd, blue, DuoAutos.S_RG_END_Y, DuoAutos.S_RG_END_TOL_IN,
                                                        DuoAutos.K_SLIDE_POWER, DuoAutos.S_RG_SLIDE_MAX_SEC, DuoAutos.S_RG_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS), drive, m, rgEnd,
                                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                                        new InstantAction(fullGuard::finish))),
                                new InstantAction(fullGuard::release),
                                new InstantAction(() -> m.setMixedSalvoAllowed(DuoAutos.S_GATHER_MIXED)),
                                k.launchOnGrid(drive, m, rearCell, blue, "blind gather (corner nectar, rear cell" + (DuoAutos.S_GATHER_MIXED ? ", mixed allowed)" : ")"), DuoAutos.S_SHOOT_TRIM_DEG, DuoAutos.S_RG_AIM_TIMEOUT_SEC),
                                new InstantAction(() -> m.setMixedSalvoAllowed(false))))
                        : new InstantAction(() -> { }),

                // 6. THE PARK DASH: the drive FLOATs (the coast carries on if the auto ends first), through the via at the dash heading, straight to the stop pose in the loading zone
                DuoAutos.K_PARK_DASH
                        ? new SequentialAction(
                                new InstantAction(() -> {
                                    if (DuoAutos.K_PARK_FLOAT) drive.setCoast(true);
                                    m.requestStowNow();
                                    RunLog.event(String.format(Locale.US, "PARK DASH at %.2f s into the auto (drive %s)", k.autoClock.seconds(), DuoAutos.K_PARK_FLOAT ? "FLOAT: it coasts if the auto ends first" : "BRAKE"));
                                }),
                                k.crossPassLeg("park dash via point (not stopping)", drive, parkVia, DuoAutos.D2_PASS_TOL_IN),
                                k.parkLeg("park dash (full power, straight into the zone)", drive, parkStop))
                        : k.note("No park (K_PARK_DASH off)"),
                k.timed("ramp stow (final)", k.rampTo(m, false)),
                new InstantAction(m::stopFlywheel)
        );
    }

    /** The launch-ready request: nothing with D_TELEOP_LOAD_CONTROL (as Supremo). */
    private static Action ready(Mechanisms m) {
        return new InstantAction(() -> { if (!DuoAutos.D_TELEOP_LOAD_CONTROL) m.requestLaunchReady(); });
    }

    /** As Supremo: a blue-frame Blue Wall flower pose onto the approach line D2_WALL_FLOWER_X, plus the Dashboard nudge. */
    private static Pose2d nudge(Pose2d p) {
        return new Pose2d(p.position.x + (DuoAutos.D2_WALL_FLOWER_X + DuoAutos.FLOWER_AT_Y) + DuoAutos.WALL_FLOWER_DX_IN, p.position.y + DuoAutos.WALL_FLOWER_DY_IN, p.heading.toDouble());
    }

    /**
     * The carry's arm move, sent as soon as the pusher has stopped (the salvo before it ends while the arm still finishes its sweep): block true = to K_GRAB_BLOCK_DEG (the track closed), false = back to
     * the rest spot. Gives up (logged) after maxSec; runs beside a drive leg, so it never holds the auto up.
     */
    private static Action armWhenStill(Mechanisms m, boolean block, double maxSec) {
        return new Action() {
            private final ElapsedTime clock = new ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    clock.reset();
                }
                boolean sent = block ? m.requestCarryBlock(DuoAutos.K_GRAB_BLOCK_DEG, "the nectar carry") : m.requestCarryUnblock("the carry is over");
                if (sent) return false;
                if (clock.seconds() >= maxSec) {
                    RunLog.event(String.format(Locale.US, "CARRY %s NOT SENT in %.1f s (the pusher was busy or moving)", block ? "BLOCK" : "UNBLOCK", maxSec));
                    return false;
                }
                return true;
            }
        };
    }
}
