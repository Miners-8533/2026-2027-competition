package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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
 * CLOVER (2026-12-13, the user's second KAOS auto; built, NOT run). Plan and time budget: specs/clover-auto-plan.md. KAOS launches its preload and flower salvo only into the blue AUDIENCE cell on a timer.
 * Blue frame; red turned 180 deg. The new values are DuoAutos.C_*; the rest is Supremo's / Daryl's / KAOS Pass's.
 *
 *   1. Preload into the REAR cell; garden slide; one straight full-power leg to (56, 36); ALL 4 garden pollen into the AUDIENCE cell (as KAOS Pass).
 *   2. The nectar swoop (as Supremo) and the NECTAR COUNT: the human player puts out 2 nectar after an early tip 2, else 1. TWO at once when the beam break counts 2 blocks within C_COUNT_WINDOW_SEC
 *      of the swoop leg's start; else TWO if the track reads two nectar letters held C_COUNT_HOLD_SEC; else ONE (the 2026-12-12 log study: 23 of 24 each, never a false 2 by the beam).
 *      TWO = EARLY tip 2 (the rear cell is up again), ONE = LATE tip 2 (from KAOS's flower salvo, about 21.1 s).
 *   3. The BLIND PICK straight after the swoop (both cases): via (-20, 44), the seam ram along y 7.5 into the rear wall, the turn, the press, the slide into the corner (Supremo's seam path, S_*).
 *   4. Back one robot-width off the rear wall to the rear spot (-55.6, 26.2), aiming while driving; the MIXED salvo (the nectar + the blind pollen) into the REAR cell: at once when EARLY, not before
 *      C_MIXED_LATE_NOT_BEFORE_SEC (23.0 since 2026-12-13; 21.5 before) when LATE.
 *   5. The FAST FLOWER: the Blue Wall flower through a pass point at y C_PRE_Y (no stop) into a short ram (C_RAM_SEC), the jostle (the extra press only when EARLY unless C_LATE_EXTRA_PRESS), the back-out,
 *      a pass point C_TURN_HOLD_IN along the line (the ramp clear of the stand before the turn), the flower salvo into the REAR cell from the measured grid spot C_FLOWER_SPOT (-43.1, 34.8), aiming while driving.
 *   6. The PARK DASH (as KAOS Pass; always tried): the drive FLOATs, via (-20, 44) at 15 deg to the stop pose (30, 57.4).
 */
@Autonomous(name = "Auton - Clover", group = "Auto")
public class AutonDuoClover extends AutonDuoBase {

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
        return "Auton - Clover";
    }

    @Override
    protected Pose2d blueStart(ChassisProfile profile) {
        return DuoKit.pose(wallStartX(profile, -1.0), DuoAutos.G_START_Y_IN, 0.0);
    }

    @Override
    protected String placementText(boolean blue) {
        return "Back against the REAR wall at y " + (blue ? "+" : "-") + DuoAutos.G_START_Y_IN + ", facing the field.";
    }

    /** The nectar count's answer: null until decided, then TRUE = two nectar (EARLY tip 2), FALSE = one or none (LATE). */
    private Boolean early = null;
    /** ZERO (user, 2026-12-13; switch C_ZERO_CASE): nothing came in from the swoop, so our preload missed and tip 1 never happened: go back, flower salvo into the 1st (rear) cell, then a blind pick back to the audience spot. */
    private boolean zero = false;
    private int countBase = 0;
    private boolean countUseThread = false;
    private double countStartSec = Double.NaN;

    @Override
    protected Action buildAuto(Context c) {
        MecanumDrive drive = c.drive;
        Mechanisms m = c.mechanisms;
        DuoKit k = c.kit;
        final DuoKit.BeamGather wallGather = new DuoKit.BeamGather(m);
        boolean blue = c.blue;
        ChassisProfile profile = c.profile;
        early = null;
        zero = false;
        countStartSec = Double.NaN;
        k.fastLegs(DuoAutos.P_LEG_MAX_POWER, DuoAutos.P_CROSS_MAX_POWER, DuoAutos.P_PASS_SETTLE_SEC);
        m.setPusherCheckAfterSalvo(DuoAutos.D2_PUSHER_CHECK);
        m.setManualLoadControl(DuoAutos.D_TELEOP_LOAD_CONTROL);
        if (DuoAutos.C_BEAM_THREAD) m.setBeamThreadAllowed(true);   // the 15 ms beam reads (the auto's once-per-loop read missed 4 of 33 nectar passes)
        RunLog.event("AUTO CLOVER: beam thread " + (DuoAutos.C_BEAM_THREAD ? "ON" : "off") + ", aim while driving " + (DuoAutos.C_AIM_WHILE_DRIVING ? "ON" : "off"));

        HiveTarget rearCell = DuoKit.cellForAlliance(HiveTarget.BLUE_REAR, blue);
        HiveTarget audCell = DuoKit.cellForAlliance(HiveTarget.BLUE_AUDIENCE, blue);
        m.setOpenCell(rearCell);

        Pose2d audSpot = gridSpot(audCell, DuoAutos.D_LAUNCH_X, DuoAutos.D_LAUNCH_Y, DuoAutos.D_GRID_TRIM_DEG, blue);
        Pose2d rearSpot = gridSpot(rearCell, DuoAutos.D_REAR_LAUNCH_X, DuoAutos.D_REAR_LAUNCH_Y, DuoAutos.D_REAR_TRIM_DEG, blue);
        Pose2d flowerSpot = gridSpot(rearCell, DuoAutos.C_FLOWER_SPOT_X, DuoAutos.C_FLOWER_SPOT_Y, DuoAutos.D_REAR_TRIM_DEG, blue);

        // the garden slide (as Supremo)
        double sideIn = profile.originFromSideIn();
        double slideFlushX = -(FieldGeometry.HALF_IN - sideIn);
        double slideFlushY = FieldGeometry.HALF_IN - profile.originFromFrontIn();
        Pose2d slidePre = DuoKit.forAlliance(DuoKit.pose(slideFlushX + AutonSolo.GARDEN_SLIDE_PRE_GAP_IN, AutonSolo.GARDEN_SLIDE_PRE_Y, 90.0), blue);
        Pose2d slidePress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - AutonSolo.GARDEN_SLIDE_INTO_WALL_IN, slideFlushY + AutonSolo.GARDEN_SLIDE_OVERSHOOT_IN, 90.0), blue);

        // the nectar swoop (as Supremo)
        Pose2d swoopStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_START_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        Pose2d swoopEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_END_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        Pose2d rearVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.D2_REAR_VIA_HEADING_DEG), blue);

        // the blind pick: Supremo's seam path (S_*)
        double frontFlushX = -(FieldGeometry.HALF_IN - profile.originFromFrontIn());
        Pose2d seamStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.S_SEAM_START_X, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamRam = DuoKit.forAlliance(DuoKit.pose(frontFlushX - DuoAutos.S_RAM_INTO_WALL_IN, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamBack = DuoKit.forAlliance(DuoKit.pose(frontFlushX + DuoAutos.S_TURN_BACKOFF_IN, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamTurn = DuoKit.forAlliance(DuoKit.pose(frontFlushX + DuoAutos.S_TURN_BACKOFF_IN, DuoAutos.S_SEAM_Y_IN, 90.0), blue);
        Pose2d wallPress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_PRESS_INTO_WALL_IN, DuoAutos.S_SEAM_Y_IN, 90.0), blue);
        Pose2d cornerPress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_SLIDE_INTO_WALL_IN, slideFlushY + AutonSolo.GARDEN_SLIDE_OVERSHOOT_IN, 90.0), blue);
        final DuoKit.FullGuard fullGuard = new DuoKit.FullGuard(m, "blind pick", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        // the return: sideways off the rear wall (heading 90), then the rear spot
        Pose2d returnPass = DuoKit.forAlliance(DuoKit.pose(slideFlushX + DuoAutos.C_RETURN_OFF_WALL_IN, DuoAutos.C_RETURN_Y, 90.0), blue);   // heading 90 still: off the wall before the turn (12 in turning radius)

        // the fast flower: the Blue Wall flower's line (Supremo's), a pass point at y C_PRE_Y, the ram, the back-out
        double flowerHeading = DuoAutos.FLOWER_HEADING_DEG + DuoAutos.D_FLOWER_APPROACH_DEG;
        Pose2d wallPre = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_PRE_X, DuoAutos.FLOWER_PRE_Y, flowerHeading))), blue);
        Pose2d wallRam = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X + DuoAutos.FLOWER_RAM_OVERSHOOT_IN, DuoAutos.FLOWER_AT_Y, flowerHeading))), blue);
        Pose2d wallBack = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X - DuoAutos.FLOWER_BACKOFF_IN, DuoAutos.FLOWER_AT_Y, DuoAutos.FLOWER_HEADING_DEG))), blue);
        Pose2d wallPreBlue = blue ? wallPre : DuoKit.forAlliance(wallPre, false);   // the blue-frame pre-position, to place the pass point on the same line
        Pose2d prePass = DuoKit.forAlliance(DuoKit.pose(wallPreBlue.position.x, DuoAutos.C_PRE_Y, Math.toDegrees(wallPreBlue.heading.toDouble())), blue);
        Pose2d wallBackBlue = blue ? wallBack : DuoKit.forAlliance(wallBack, false);
        Pose2d flowerSpotBlue = blue ? flowerSpot : DuoKit.forAlliance(flowerSpot, false);
        double hx = flowerSpotBlue.position.x - wallBackBlue.position.x, hy = flowerSpotBlue.position.y - wallBackBlue.position.y, hd = Math.hypot(hx, hy);
        Pose2d turnHold = DuoKit.forAlliance(DuoKit.pose(wallBackBlue.position.x + hx / hd * DuoAutos.C_TURN_HOLD_IN, wallBackBlue.position.y + hy / hd * DuoAutos.C_TURN_HOLD_IN, 90.0), blue);
        Pose2d lateSpot = DuoAutos.C_LATE_CLOSER_SPOT ? flowerSpot : rearSpot;   // the LATE flower salvo: the rear spot (user, 2026-12-13) unless C_LATE_CLOSER_SPOT

        // the park dash (KAOS Pass's values)
        Pose2d parkVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.K_PARK_HEADING_DEG), blue);
        Pose2d parkStop = DuoKit.forAlliance(DuoKit.pose(DuoAutos.K_PARK_X, DuoAutos.K_PARK_Y, DuoAutos.K_PARK_HEADING_DEG), blue);

        // ZERO: the blind pick back along the swoop line, the intake leading toward the audience end (heading 0), east of the Blue Wall flower
        Pose2d zbVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.C_ZB_VIA_X, DuoAutos.C_ZB_VIA_Y, 0.0), blue);
        Pose2d zbStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.C_ZB_START_X, DuoAutos.D2_SWOOP_Y, 0.0), blue);
        Pose2d zbEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.C_ZB_END_X, DuoAutos.D2_SWOOP_Y, 0.0), blue);
        final DuoKit.FullGuard zeroGuard = new DuoKit.FullGuard(m, "ZERO blind pick back", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);

        RunLog.event(String.format(Locale.US, "AUTO CLOVER plan: preload (rear), garden (all 4, audience), the nectar swoop + count, the blind pick (seam path), the mixed salvo (rear) at once if TWO nectar else not before %.1f s, "
                        + "the fast flower (pass at y %.1f, ram %.2f s) and its salvo (rear) from (%.1f, %.1f), the park dash (blue frame)", DuoAutos.C_MIXED_LATE_NOT_BEFORE_SEC, DuoAutos.C_PRE_Y, DuoAutos.C_RAM_SEC,
                DuoAutos.C_FLOWER_SPOT_X, DuoAutos.C_FLOWER_SPOT_Y));

        return new SequentialAction(
                // 1. the preload into the rear cell (as Supremo)
                new InstantAction(() -> m.setLaunchGrid(true, "Auton - Clover, from Start (the preload: the grid's flywheel speed only)")),
                ready(m),
                new InstantAction(() -> {
                    m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN);
                    if (DuoAutos.D_PRELOAD_FEED_WHEEL_STILL) m.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
                    if (!m.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, "the preload, at Start")) m.setNextLaunchApproach();
                }),
                k.launch(drive, m, rearCell, blue, "preload", DuoAutos.D_PRELOAD_TRIM_DEG),

                // ... the garden slide and the jam kick, one straight leg to the audience spot, all 4 into the AUDIENCE cell (as KAOS Pass)
                k.note("Garden slide"),
                k.slidePreLeg("garden slide pre-position", drive, slidePre),
                m.setIntake(true),
                k.slideLegUntilStill("garden slide (along the wall into the corner)", drive, slidePress, DuoAutos.D2_SLIDE_MIN_SEC, DuoAutos.D2_SLIDE_STILL_IN_PER_S, DuoAutos.D2_SLIDE_STILL_LOOPS),
                new InstantAction(() -> { if (DuoAutos.D_GARDEN_KICK) m.scheduleIntakeKick(AutonSolo.GARDEN_KICK_AFTER_SEC, AutonSolo.GARDEN_KICK_SEC, AutonSolo.GARDEN_KICK_POWER, AutonSolo.GARDEN_KICK_CHECK_SEC, "garden jam kick"); }),
                new InstantAction(() -> m.setOpenCell(audCell)),
                ready(m),
                k.readyWhenClose(launchLeg(k, "audience launch spot (straight from the garden)", drive, audSpot, audCell, blue, DuoAutos.D_GRID_TRIM_DEG), drive, m, audSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                k.launchOnGrid(drive, m, audCell, blue, "garden pollen (all, audience cell)", DuoAutos.D_GRID_TRIM_DEG),

                // 2. the nectar swoop (as Supremo) with the NECTAR COUNT running beside it
                new InstantAction(() -> m.setOpenCell(rearCell)),
                new InstantAction(() -> m.setAssumedLoad(DuoAutos.C_ASSUMED_LOAD_EARLY, DuoAutos.D2_CHECK_LOAD)),   // the first out is a nectar either way; the count replaces it
                new InstantAction(() -> m.startNectarCheck("nectar swoop")),
                k.note("Nectar swoop: across the loading zone corner, intake ON, not stopping; the nectar count starts with the swoop leg"),
                m.setIntake(true),
                k.passLeg("nectar swoop start", drive, swoopStart),
                // the count runs beside the swoop, the via and the seam start legs (about 4 s; the count decides within C_COUNT_WINDOW_SEC + C_COUNT_HOLD_SEC, so it never holds the auto up)
                new ParallelAction(
                        new SequentialAction(
                                k.timed("drive: nectar swoop (through the nectar)", new DriveToPose(drive, swoopEnd).withMaxOutput(DuoAutos.D2_SWOOP_POWER)
                                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.D2_SWOOP_MAX_SEC)),
                                // 3. the BLIND PICK straight after the swoop: via, the seam ram, the turn, the press, the slide into the corner
                                k.crossPassLeg("rear via point (clear of the hive's foot bar, not stopping)", drive, rearVia, DuoAutos.D2_REAR_VIA_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                                zeroCheck(m, k),
                                branch(() -> zero, new InstantAction(() -> { }), k.passLeg("seam ram start", drive, seamStart))),
                        nectarCount(m, k)),
                branch(() -> zero, new SequentialAction(
                        // ZERO: our preload missed, tip 1 never happened (the rear cell is still up): the fast flower into the REAR cell (no wait), then the blind pick back to the audience spot
                        k.note("ZERO: tip 1 never happened: the Blue Wall flower into the 1st (rear) cell, then the blind pick back and the audience cell"),
                        new InstantAction(() -> {
                            m.setAssumedLoad(null);
                            m.setOpenCell(rearCell);
                            m.requestDeploy();
                        }),
                        k.timed("drive: ZERO wall flower pass (not stopping, slowed to ram speed)", new DriveToPose(drive, prePass).withMaxOutput(DuoAutos.P_LEG_MAX_POWER)
                                .withSlowZone(DuoAutos.C_PRE_SLOW_ZONE_IN, DuoAutos.FLOWER_RAM_POWER)
                                .withTolerance(DuoAutos.C_PRE_PASS_TOL_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(2.5)),
                        k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                        m.setIntake(true),
                        m.forceIntakeIn(true),
                        new InstantAction(wallGather::mark),
                        k.timed("drive: ZERO ram the wall flower (short)", new DriveToPose(drive, wallRam).withMaxOutput(DuoAutos.FLOWER_RAM_POWER).withTolerance(0.5, 5.0)
                                .withTimeout(DuoAutos.C_RAM_SEC).withMaxTurn(AutonSolo.FLOWER_RAM_MAX_TURN)),
                        k.timed("ZERO wall flower jostle", new Jostle(drive, k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC),
                                () -> m.counter == null ? 0 : m.counter.count(), Math.min(DuoAutos.FLOWER_PAUSE_MAX_SEC, DuoAutos.C_ZERO_JOSTLE_MAX_SEC))),
                        k.backOutPassLeg("ZERO wall flower back-out (straight, not stopping)", drive, wallBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                        new InstantAction(m::requestStowNow),
                        k.crossPassLeg("ZERO turn hold (the ramp clear of the stand before the turn, not stopping)", drive, turnHold, DuoAutos.C_TURN_HOLD_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                        ready(m),
                        k.readyWhenClose(launchLeg(k, "ZERO flower salvo spot (measured grid spot)", drive, flowerSpot, rearCell, blue, DuoAutos.D_REAR_TRIM_DEG), drive, m, flowerSpot,
                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                                DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),
                        k.launchOnGrid(drive, m, rearCell, blue, "ZERO wall flower pollen (rear cell: tip 1)", DuoAutos.D_REAR_TRIM_DEG),
                        m.forceIntakeIn(false),
                        // the blind pick back: east of the flower, along the swoop line toward the audience end, intake on, under a full guard
                        new InstantAction(() -> m.setOpenCell(audCell)),
                        m.setIntake(true),
                        new ParallelAction(zeroGuard, new SequentialAction(
                                k.crossPassLeg("ZERO blind pick back via (east of the Blue Wall flower, not stopping)", drive, zbVia, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                                k.crossPassLeg("ZERO blind pick back start (not stopping)", drive, zbStart, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                                k.timed("drive: ZERO blind pick back (along the swoop line)", new DriveToPose(drive, zbEnd).withMaxOutput(DuoAutos.C_ZB_POWER)
                                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.C_ZB_MAX_SEC)),
                                ready(m),
                                k.readyWhenClose(launchLeg(k, "ZERO audience launch spot", drive, audSpot, audCell, blue, DuoAutos.D_GRID_TRIM_DEG), drive, m, audSpot,
                                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                                new InstantAction(zeroGuard::finish))),
                        new InstantAction(zeroGuard::release),
                        k.waitUntil("ZERO audience salvo (tip 1 done)", DuoAutos.C_ZERO_AUD_NOT_BEFORE_SEC),
                        new InstantAction(() -> m.setMixedSalvoAllowed(true)),   // the pick back may get late nectar with the pollen
                        k.launchOnGrid(drive, m, audCell, blue, "ZERO blind pick back (audience cell)", DuoAutos.D_GRID_TRIM_DEG),
                        new InstantAction(() -> m.setMixedSalvoAllowed(false)),
                        // the park: straight into the loading zone
                        new InstantAction(() -> {
                            if (DuoAutos.K_PARK_FLOAT) drive.setCoast(true);
                            m.requestStowNow();
                            RunLog.event(String.format(Locale.US, "PARK (ZERO) at %.2f s into the auto", k.autoClock.seconds()));
                        }),
                        k.parkLeg("ZERO park (straight into the zone)", drive, parkStop),
                        k.timed("ramp stow (final)", k.rampTo(m, false)),
                        new InstantAction(m::stopFlywheel)),
                new SequentialAction(
                new ParallelAction(fullGuard, new SequentialAction(
                        k.slideLegUntilStill("seam ram (along the middle seam into the rear wall)", drive, seamRam, DuoAutos.S_RAM_POWER, DuoAutos.S_RAM_MAX_SEC,
                                DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                        k.backOutPassLeg("back off the rear wall (room to turn)", drive, seamBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                        k.timed("drive: turn to slide along the rear wall", new DriveToPose(drive, seamTurn).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.S_TURN_TOL_DEG)
                                .withSettle(0.0).withTimeout(1.0)),
                        k.slideLegUntilStill("press onto the rear wall (sideways)", drive, wallPress, DuoAutos.S_PRESS_POWER, DuoAutos.S_PRESS_MAX_SEC,
                                DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                        k.slideLegUntilStill("wall slide (along the rear wall into the corner)", drive, cornerPress, DuoAutos.S_SLIDE_POWER, DuoAutos.S_SLIDE_MAX_SEC,
                                DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                        // 4. back one robot-width off the wall to the rear spot, aiming while driving
                        k.crossPassLeg("return pass (one robot-width off the rear wall, not stopping)", drive, returnPass, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                        ready(m),
                        k.readyWhenClose(launchLeg(k, "rear launch spot (mixed salvo)", drive, rearSpot, rearCell, blue, DuoAutos.D_REAR_TRIM_DEG), drive, m, rearSpot,
                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC),
                        new InstantAction(fullGuard::finish))),
                new InstantAction(fullGuard::release),

                // ... the MIXED salvo (the nectar + the blind pollen): at once when EARLY, not before C_MIXED_LATE_NOT_BEFORE_SEC when LATE
                new InstantAction(() -> {
                    boolean e = isEarly();
                    RunLog.event(String.format(Locale.US, "CLOVER mixed salvo: %s tip 2 (%s), not before %.1f s", e ? "EARLY" : "LATE",
                            early == null ? "the count never decided: LATE" : "counted", e ? DuoAutos.C_MIXED_EARLY_NOT_BEFORE_SEC : DuoAutos.C_MIXED_LATE_NOT_BEFORE_SEC));
                }),
                waitUntilFloor(k),
                new InstantAction(() -> m.setMixedSalvoAllowed(true)),
                k.launchOnGrid(drive, m, rearCell, blue, "MIXED (nectar + blind pick, rear cell)", DuoAutos.D_REAR_TRIM_DEG),
                new InstantAction(() -> m.setMixedSalvoAllowed(false)),

                // 5. the Blue Wall flower: EARLY (time to spare) Supremo's own method (C_EARLY_OLD_FLOWER); LATE the FAST FLOWER
                new InstantAction(m::requestDeploy),
                branch(() -> isEarly() && DuoAutos.C_EARLY_OLD_FLOWER,
                        new SequentialAction(
                                k.note("EARLY: the Blue Wall flower as Supremo (pre-position stop, full ram, extra press, rear spot)"),
                                k.wallPreLegSettle("wall flower pre-position", drive, wallPre, DuoAutos.D2_PRE_SETTLE_SEC, DuoAutos.WALL_FLOWER_PRE_POS_TOL_IN),
                                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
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
                                k.readyWhenClose(launchLeg(k, "rear launch spot (wall flower)", drive, rearSpot, rearCell, blue, DuoAutos.D_REAR_TRIM_DEG), drive, m, rearSpot,
                                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                                        DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),
                                k.launchOnGrid(drive, m, rearCell, blue, "wall flower pollen (rear cell)", DuoAutos.D_REAR_TRIM_DEG)),
                        new SequentialAction(
                                k.note("LATE: the fast flower (through the pass point into the short ram, no stop)"),
                                k.timed("drive: wall flower pass (not stopping, slowed to ram speed)", new DriveToPose(drive, prePass).withMaxOutput(DuoAutos.P_LEG_MAX_POWER)
                                        .withSlowZone(DuoAutos.C_PRE_SLOW_ZONE_IN, DuoAutos.FLOWER_RAM_POWER)
                                        .withTolerance(DuoAutos.C_PRE_PASS_TOL_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(2.5)),
                                k.timed("ramp deploy (wait; normally already down)", k.rampTo(m, true)),
                                m.setIntake(true),
                                m.forceIntakeIn(true),
                                new InstantAction(wallGather::mark),
                                k.timed("drive: ram the wall flower (short)", new DriveToPose(drive, wallRam).withMaxOutput(DuoAutos.FLOWER_RAM_POWER).withTolerance(0.5, 5.0)
                                        .withTimeout(DuoAutos.C_RAM_SEC).withMaxTurn(AutonSolo.FLOWER_RAM_MAX_TURN)),
                                k.timed("wall flower jostle", new Jostle(drive, DuoAutos.D2_WALL_LEAVE_ON_FOUR
                                        ? k.doneOrFourIn(k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC), wallGather, DuoAutos.D2_WALL_FOUR, DuoAutos.D2_WALL_FOUR_QUIET_SEC)
                                        : k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC),
                                        () -> m.counter == null ? 0 : m.counter.count(), Math.min(DuoAutos.FLOWER_PAUSE_MAX_SEC, DuoAutos.C_LATE_JOSTLE_MAX_SEC))),
                                DuoAutos.D2_WALL_LEAVE_ON_FOUR && DuoAutos.C_LATE_EXTRA_PRESS
                                        ? k.timed("wall flower extra press", k.pressUntilFourIn("GATHER wall flower extra press", drive, wallGather, DuoAutos.D2_WALL_FOUR,
                                                DuoAutos.D2_WALL_FOUR_QUIET_SEC, DuoAutos.D2_WALL_EXTRA_PRESS_SEC))
                                        : k.note("No extra press (LATE: C_LATE_EXTRA_PRESS off)"),
                                k.backOutPassLeg("wall flower back-out (straight, not stopping)", drive, wallBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                                new InstantAction(m::requestStowNow),
                                DuoAutos.C_LATE_CLOSER_SPOT
                                        ? k.crossPassLeg("turn hold (the ramp clear of the stand before the turn, not stopping)", drive, turnHold, DuoAutos.C_TURN_HOLD_TOL_IN, DuoAutos.D2_LONG_LEG_POWER)
                                        : new InstantAction(() -> { }),
                                ready(m),
                                k.readyWhenClose(launchLeg(k, DuoAutos.C_LATE_CLOSER_SPOT ? "flower salvo spot (measured grid spot)" : "rear launch spot (wall flower)", drive, lateSpot, rearCell, blue, DuoAutos.D_REAR_TRIM_DEG), drive, m, lateSpot,
                                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                                        DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),
                                k.launchOnGrid(drive, m, rearCell, blue, DuoAutos.C_LATE_CLOSER_SPOT ? "wall flower pollen (rear cell, closer spot)" : "wall flower pollen (rear cell)", DuoAutos.D_REAR_TRIM_DEG))),
                m.forceIntakeIn(false),

                // 6. the park dash (always tried; the coast carries on if the auto ends first)
                new InstantAction(() -> {
                    if (DuoAutos.K_PARK_FLOAT) drive.setCoast(true);
                    m.requestStowNow();
                    RunLog.event(String.format(Locale.US, "PARK DASH at %.2f s into the auto", k.autoClock.seconds()));
                }),
                k.crossPassLeg("park dash via point (not stopping)", drive, parkVia, DuoAutos.D2_PASS_TOL_IN),
                k.parkLeg("park dash (full power, straight into the zone)", drive, parkStop),
                k.timed("ramp stow (final)", k.rampTo(m, false)),
                new InstantAction(m::stopFlywheel)))
        );
    }

    private boolean isEarly() {
        return early != null && early;
    }

    /** A launch spot (blue frame x, y) with the launch data's aim at the cell, for this alliance. */
    private static Pose2d gridSpot(HiveTarget cell, double bx, double by, double trimDeg, boolean blue) {
        Pose2d xy = DuoKit.forAlliance(DuoKit.pose(bx, by, 0.0), blue);
        LaunchGridMap.Result g = DuoKit.launchData(cell, xy.position.x, xy.position.y, blue);
        double aim = g.hasValues() ? Math.atan2(cell.y - xy.position.y, cell.x - xy.position.x) + Math.toRadians(g.residualDeg)
                : TargetLock.aimHeadingRad(xy.position.x, xy.position.y, cell, 0.0);
        return new Pose2d(xy.position.x, xy.position.y, aim + Math.toRadians(trimDeg));
    }

    /** A launch leg at full power that aims while driving (C_AIM_WHILE_DRIVING), else the plain launch leg at full power. */
    private static Action launchLeg(DuoKit k, String label, MecanumDrive drive, Pose2d spot, HiveTarget cell, boolean blue, double trimDeg) {
        return DuoAutos.C_AIM_WHILE_DRIVING
                ? k.launchLegAimed(label, drive, spot, DuoAutos.C_LAUNCH_LEG_POWER, cell, blue, trimDeg, DuoAutos.C_AIM_LIVE_WITHIN_IN)
                : k.launchLeg(label, drive, spot, DuoAutos.C_LAUNCH_LEG_POWER);
    }

    /** The launch-ready request: nothing with D_TELEOP_LOAD_CONTROL (as Supremo). */
    private static Action ready(Mechanisms m) {
        return new InstantAction(() -> { if (!DuoAutos.D_TELEOP_LOAD_CONTROL) m.requestLaunchReady(); });
    }

    /** As Supremo: a blue-frame Blue Wall flower pose onto the approach line D2_WALL_FLOWER_X, plus the Dashboard nudge. */
    private static Pose2d nudge(Pose2d p) {
        return new Pose2d(p.position.x + (DuoAutos.D2_WALL_FLOWER_X + DuoAutos.FLOWER_AT_Y) + DuoAutos.WALL_FLOWER_DX_IN, p.position.y + DuoAutos.WALL_FLOWER_DY_IN, p.heading.toDouble());
    }

    /** Runs a or b, chosen when it starts. */
    private static Action branch(java.util.function.BooleanSupplier pick, Action a, Action b) {
        return new Action() {
            private Action chosen = null;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (chosen == null) chosen = pick.getAsBoolean() ? a : b;
                return chosen.run(packet);
            }
        };
    }

    /** Waits until the mixed salvo's floor for the counted case (an undecided count is LATE). */
    private Action waitUntilFloor(DuoKit k) {
        return new Action() {
            private boolean logged = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                double floor = isEarly() ? DuoAutos.C_MIXED_EARLY_NOT_BEFORE_SEC : DuoAutos.C_MIXED_LATE_NOT_BEFORE_SEC;
                double now = k.autoClock.seconds();
                if (now >= floor) {
                    RunLog.event(String.format(Locale.US, "CLOVER WAIT over at %.2f s (floor %.1f s, %s)", now, floor, isEarly() ? "EARLY" : "LATE"));
                    return false;
                }
                if (!logged) {
                    logged = true;
                    RunLog.event(String.format(Locale.US, "CLOVER WAIT at %.2f s until %.1f s (%s)", now, floor, isEarly() ? "EARLY" : "LATE"));
                }
                return true;
            }
        };
    }

    /** The beam blocks so far from the source the count chose (the 15 ms thread's merged count, else the once-per-loop read). */
    private int countBlocks(Mechanisms m) {
        if (countUseThread) return m.beamThread.mergedCount();   // blocks closer than BeamBreak.THREAD_MERGE_GAP_MS are one element (no double count from a bounce)
        return m.beamBreak == null ? 0 : m.beamBreak.count();
    }

    /**
     * ZERO CHECK at the rear via (C_ZERO_CASE, user 2026-12-13): no beam block since the swoop leg started and an empty track at least C_ZERO_MIN_SEC after it started means no nectar came in,
     * which means our preload missed and tip 1 never happened (the human player puts nectar out only after a tip). Waits for C_ZERO_MIN_SEC if the via came sooner. A TWO already counted is never ZERO.
     */
    private Action zeroCheck(Mechanisms m, DuoKit k) {
        return new Action() {
            @Override
            public boolean run(TelemetryPacket packet) {
                if (!DuoAutos.C_ZERO_CASE || Double.isNaN(countStartSec) || isEarly()) return false;
                double since = k.autoClock.seconds() - countStartSec;
                if (since < DuoAutos.C_ZERO_MIN_SEC) return true;
                int beam = countBlocks(m) - countBase;
                boolean trackEmpty = m.counter == null || !m.counter.isValid() || m.counter.count() == 0;
                zero = beam == 0 && trackEmpty;
                RunLog.event(String.format(Locale.US, "CLOVER ZERO CHECK at the via: %s (beam %d blocks, track %s, %.2f s after the swoop started; %.2f s into the auto)", zero ? "ZERO: nothing came in, tip 1 never happened: go back"
                        : "not zero", beam, m.counter == null ? "-" : m.counter.slotsCompact(), since, k.autoClock.seconds()));
                return false;
            }
        };
    }

    /**
     * THE NECTAR COUNT (runs beside the swoop leg and on through the blind pick; it never holds the auto up): TWO as soon as the beam break (the 15 ms thread when it runs, else the once-per-loop read)
     * counts C_COUNT_TWO_BLOCKS blocks within C_COUNT_WINDOW_SEC of the swoop leg's start; at the window's end TWO if the track has read two nectar letters for C_COUNT_HOLD_SEC; else ONE.
     */
    private Action nectarCount(Mechanisms m, DuoKit k) {
        final Action watch = new Action() {   // ends when it decides; the answer goes to early and to the assumed load
            private final ElapsedTime clock = new ElapsedTime();
            private final ElapsedTime twoHeld = new ElapsedTime();
            private boolean started = false, trackTwo = false, trackTwoHeld = false;
            private int blocks() {
                return countBlocks(m);
            }

            private int trackNectar() {
                if (m.counter == null || !m.counter.isValid()) return 0;
                int n = 0;
                for (char ch : m.counter.sensedLetters().toCharArray()) if (ch == 'N') n++;
                return n;
            }

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    clock.reset();
                    countUseThread = DuoAutos.C_BEAM_THREAD && m.beamThread != null;
                    countBase = blocks();
                    countStartSec = k.autoClock.seconds();
                    RunLog.event(String.format(Locale.US, "CLOVER COUNT start: beam %d (%s), track %s", countBase, countUseThread ? "thread" : "loop read", m.counter == null ? "-" : m.counter.slotsCompact()));
                }
                if (zero) return false;   // ZERO decided at the via: the count is over
                double t = clock.seconds();
                int beam = blocks() - countBase;
                boolean two = trackNectar() >= 2;
                if (two && !trackTwo) twoHeld.reset();
                trackTwo = two;
                if (two && twoHeld.seconds() >= DuoAutos.C_COUNT_HOLD_SEC) trackTwoHeld = true;
                if (t <= DuoAutos.C_COUNT_WINDOW_SEC && beam >= DuoAutos.C_COUNT_TWO_BLOCKS) {
                    early = true;
                    m.setAssumedLoad(DuoAutos.C_ASSUMED_LOAD_EARLY, DuoAutos.D2_CHECK_LOAD);
                    RunLog.event(String.format(Locale.US, "CLOVER COUNT TWO nectar (EARLY tip 2) by the beam: %d blocks at +%.2f s; %.2f s into the auto", beam, t, k.autoClock.seconds()));
                    return false;
                }
                if (t >= DuoAutos.C_COUNT_WINDOW_SEC + DuoAutos.C_COUNT_HOLD_SEC) {
                    early = trackTwoHeld;
                    m.setAssumedLoad(trackTwoHeld ? DuoAutos.C_ASSUMED_LOAD_EARLY : DuoAutos.C_ASSUMED_LOAD_LATE, DuoAutos.D2_CHECK_LOAD);
                    RunLog.event(String.format(Locale.US, "CLOVER COUNT %s at +%.2f s (beam %d blocks, track %s, two nectar letters held: %s); %.2f s into the auto",
                            trackTwoHeld ? "TWO nectar (EARLY tip 2) by the track" : "ONE nectar (LATE tip 2)", t, beam, m.counter == null ? "-" : m.counter.slotsCompact(), trackTwoHeld, k.autoClock.seconds()));
                    return false;
                }
                return true;
            }
        };
        return watch;
    }
}
