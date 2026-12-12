package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.AimAtCell;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.motion.InstantAction;
import org.firstinspires.ftc.teamcode.motion.Jostle;
import org.firstinspires.ftc.teamcode.motion.ParallelAction;
import org.firstinspires.ftc.teamcode.motion.SequentialAction;
import org.firstinspires.ftc.teamcode.motion.SquareOnWall;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Duo DARYL (2026-11-06, the user's design): the rear-wall start, garden first. Blue frame; red is turned 180 deg about the center.
 *
 *   1. Start at the rear wall (back flush, y 16, heading 0); the flywheel spins from Start and the pusher moves to the LAUNCH-READY position meanwhile (Mechanisms.requestLaunchReady, Pusher.LAUNCH_READY_DEG, 141 deg: the
 *      preload salvo turns 259 deg instead of 400; it was the 90 deg lock, Mechanisms.preparePusherForLaunch, before 2026-11-20, and that method has had no callers since 2026-12-07). Launch the preload into the REAR cell.
 *   2. (2026-11-07: the solo auto's garden instead, angled pre-position, slow pickup, squaring approach, then the squaring; the one-leg version ended too far from the wall, D_GARDEN_SLOW_* and DuoKit.gardenLeg are unused by this auto; Blaser's Gambit uses them.) Before: the garden in ONE leg from the start straight to the wall squaring pose, the last D_GARDEN_SLOW_ZONE_IN (12.5 in: four pollen of about 2.8 in end to end plus margin) limited to D_GARDEN_SLOW_POWER
 *      (0.5), then square on the wall (side wall, then front wall).
 *   3. Around the outside of the hive via the east helper to the audience launch spot, blue (56, 36) since 2026-11-20 (DuoAutos.D_LAUNCH_X / Y; it was (50, 26.3)); launch into the AUDIENCE cell with the 2-D grid's speed and aim.
 *   4. The Blue Wall flower (the audience flower's poses turned 90 deg): ram, one-cycle jostle, back out; the ramp stows.
 *   5. (2026-11-21, the user) The Blue Wall flower's pollen go into the ORIGINAL cell, the one the preload went into (blue the rear cell, red the audience cell): from the back-out straight to the rear launch
 *      spot, blue (-55.6, 26.2) (the deleted Triple Tip auto's, 35 in away, on the same side of the hive), the ramp stowing and the pusher going to launch-ready on the way, then the 2-D grid's speed and aim.
 *      The robot aims at once and rests aimed; the salvo starts as LATE as the park allows, not before D_LAST_SALVO_NOT_BEFORE_SEC (23.8 s: the park then ends about 2 s before the 30 s; user, 2026-11-21).
 *   6. Park in the hive-side corner of the loading zone, (22, 55.1), through the via point (-20, 44) (clear of the hive's foot bar) at heading 30 deg, as Blaser's Gambit does; ramp stowed.
 * Before 2026-11-21 steps 5 to 8 were: the partner's window (not back at the audience spot before 18 s), a second salvo into the AUDIENCE cell from (56, 36), the audience-wall flower (skipped when late, its
 * pollen kept for the TeleOp) and the park at heading 90. Those are gone: no wait, no second trip around the hive, no audience flower. Built 2026-11-21; run three times that day outside a match (one finished, in 27.0 s).
 * Legs at the solo auto's powers (DuoAutos.P_LEG_MAX_POWER, P_CROSS_MAX_POWER; Blaser's Gambit uses the same); always launches every salvo (the autos never skip on an empty count). The estimate (specs/autos.md): the robot is at the rear launch spot at about 17.8 s, waits to 23.8 s, and is parked at about 28 s.
 * Measured in the one run that finished (2026-11-21 17:05): aimed at the rear launch spot at 16.9 s, the wait ended at 23.8 s, parked at 27.0 s.
 *
 * REPLACED 2026-12-10 (user; built, NOT run): preload; Solo's garden slide + jam kick and the garden salvo into the audience cell from (56, 36); the audience flower as Solo (angled ram) and a PARTIAL salvo
 * of 2 (Mechanisms.requestPartialLaunch); the nectar swoop across the loading zone's inner corner (2 nectar, intake leading, not stopping); straight to the rear launch spot (the via point dropped the same day) and a MIXED salvo of the
 * ASSUMED load PPNN (Mechanisms.setAssumedLoad); the Blue Wall flower and its salvo into the rear cell; the park (added back 2026-12-10, no guard), no partner wait. See DuoAutos.D2_*. The steps above are the plan before that day.
 */
@Autonomous(name = "Auton - Duo Daryl", group = "Auto")
public class AutonDuoDaryl extends AutonDuoBase {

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
        return "Auton - Duo Daryl";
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
        final DuoKit.BeamGather wallGather = new DuoKit.BeamGather(m);   // 2026-12-10: the wall flower's beam count (DuoAutos.D2_WALL_*)
        boolean blue = c.blue;
        ChassisProfile profile = c.profile;
        k.fastLegs(DuoAutos.P_LEG_MAX_POWER, DuoAutos.P_CROSS_MAX_POWER, DuoAutos.P_PASS_SETTLE_SEC);
        m.setPusherCheckAfterSalvo(DuoAutos.D2_PUSHER_CHECK);   // review, 2026-12-10: no pusher check after ANY salvo (the 02:41 checks parked the arm 33 deg behind the HOLD while intaking and twice
        // ended aborted, once 170 deg off); the encoder re-home brings the arm back instead
        RunLog.event("AUTO pusher check after a salvo: " + (DuoAutos.D2_PUSHER_CHECK ? "ON" : "OFF (the encoder re-home instead; DuoAutos.D2_PUSHER_CHECK)"));
        m.setManualLoadControl(DuoAutos.D_TELEOP_LOAD_CONTROL);   // 2026-12-10 (parity with Solo): the feed wheel as the TeleOp; no launch-ready requests (ready())
        if (DuoAutos.D_TELEOP_LOAD_CONTROL) RunLog.event("AUTO TeleOp load control (DuoAutos.D_TELEOP_LOAD_CONTROL): feed wheel forward with the intake, the arm at HOLD until each salvo (no launch-ready requests)");

        HiveTarget rearCell = DuoKit.cellForAlliance(HiveTarget.BLUE_REAR, blue);        // blue: rear, red: audience
        HiveTarget audCell = DuoKit.cellForAlliance(HiveTarget.BLUE_AUDIENCE, blue);     // blue: audience, red: rear
        m.setOpenCell(rearCell);

        // the audience launch spot: the heading is the aim at the audience cell, from the grid below (the solo auto's spot; the far-cell extra is not used in the autos)
        // 2026-11-20 (user): the Solo auto's launch spot, blue (56, 36) / red (-56, -36), one spot for both audience-cell salvos, with the 2-D grid's aim (the bearing plus the grid's residual there) and speed
        Pose2d audXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_LAUNCH_X, DuoAutos.D_LAUNCH_Y, 0.0), blue);
        LaunchGridMap.Result audGrid = DuoKit.launchData(audCell, audXY.position.x, audXY.position.y, blue);
        double audAim = audGrid.hasValues()
                ? Math.atan2(audCell.y - audXY.position.y, audCell.x - audXY.position.x) + Math.toRadians(audGrid.residualDeg)
                : TargetLock.aimHeadingRad(audXY.position.x, audXY.position.y, audCell, 0.0);
        Pose2d audSpot = new Pose2d(audXY.position.x, audXY.position.y, audAim + Math.toRadians(DuoAutos.D_GRID_TRIM_DEG));

        // the garden as in the solo auto (2026-11-07, user: the one-leg garden ended too far from the wall): the angled pre-position, the slow pickup, the squaring approach, then the squaring
        Pose2d gardenPre = DuoKit.forAlliance(DuoKit.pose(DuoAutos.GARDEN_PRE_X, DuoAutos.GARDEN_PRE_Y, DuoAutos.GARDEN_HEADING_DEG), blue);
        Pose2d gardenEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.GARDEN_END_X, DuoAutos.GARDEN_END_Y, DuoAutos.GARDEN_HEADING_DEG), blue);
        double sideIn = profile.originFromSideIn();
        double squareX = -(FieldGeometry.HALF_IN - sideIn - DuoAutos.SQUARE_GAP_IN);
        Pose2d squarePre = DuoKit.forAlliance(DuoKit.pose(squareX, DuoAutos.GARDEN_END_Y, 90.0), blue);
        double squareFlushX = (blue ? -1.0 : 1.0) * (FieldGeometry.HALF_IN - sideIn);
        double squareFlushY = (blue ? 1.0 : -1.0) * (FieldGeometry.HALF_IN - profile.originFromFrontIn());
        double squareHeadingRad = Math.toRadians(blue ? 90.0 : 270.0);
        // the garden slide (D_GARDEN_SLIDE, 2026-12-10, Solo's poses and values): along the rear wall at heading 90, the side on the wall, into the corner
        double slideFlushX = -(FieldGeometry.HALF_IN - sideIn);
        double slideFlushY = FieldGeometry.HALF_IN - profile.originFromFrontIn();
        Pose2d slidePre = DuoKit.forAlliance(DuoKit.pose(slideFlushX + AutonSolo.GARDEN_SLIDE_PRE_GAP_IN, AutonSolo.GARDEN_SLIDE_PRE_Y, 90.0), blue);
        Pose2d slidePress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - AutonSolo.GARDEN_SLIDE_INTO_WALL_IN, slideFlushY + AutonSolo.GARDEN_SLIDE_OVERSHOOT_IN, 90.0), blue);
        double flowerHeading = DuoAutos.FLOWER_HEADING_DEG + DuoAutos.D_FLOWER_APPROACH_DEG;   // the angled approach (2026-12-10); the back-out stays square

        // the Blue Wall flower: the audience-wall flower's poses turned 90 deg counterclockwise, plus the Dashboard nudge
        Pose2d wallPre = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_PRE_X, DuoAutos.FLOWER_PRE_Y, flowerHeading))), blue);
        Pose2d wallRam = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X + DuoAutos.FLOWER_RAM_OVERSHOOT_IN, DuoAutos.FLOWER_AT_Y, flowerHeading))), blue);
        Pose2d wallBack = DuoKit.forAlliance(nudge(DuoKit.rotate90(DuoKit.pose(DuoAutos.FLOWER_AT_X - DuoAutos.FLOWER_BACKOFF_IN, DuoAutos.FLOWER_AT_Y, DuoAutos.FLOWER_HEADING_DEG))), blue);

        // the rear launch spot (2026-11-21, user: the Blue Wall flower's pollen go into the ORIGINAL cell): the deleted Triple Tip auto's spot, blue (-55.6, 26.2) / red (55.6, -26.2), with the 2-D grid's aim and speed
        Pose2d rearXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_REAR_LAUNCH_X, DuoAutos.D_REAR_LAUNCH_Y, 0.0), blue);
        LaunchGridMap.Result rearGrid = DuoKit.launchData(rearCell, rearXY.position.x, rearXY.position.y, blue);
        double rearAim = rearGrid.hasValues()
                ? Math.atan2(rearCell.y - rearXY.position.y, rearCell.x - rearXY.position.x) + Math.toRadians(rearGrid.residualDeg)
                : TargetLock.aimHeadingRad(rearXY.position.x, rearXY.position.y, rearCell, 0.0);
        Pose2d rearSpot = new Pose2d(rearXY.position.x, rearXY.position.y, rearAim + Math.toRadians(DuoAutos.D_REAR_TRIM_DEG));

        Pose2d eastHelper = DuoKit.forAlliance(DuoKit.pose(DuoAutos.P_EAST_HELPER_X, DuoAutos.P_EAST_HELPER_Y, DuoAutos.P_HELPER_HEADING_DEG), blue);
        Pose2d rearVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.D2_REAR_VIA_HEADING_DEG), blue);
        Pose2d parkVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.D_PARK_HEADING_DEG), blue);
        Pose2d park = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_X, DuoAutos.D_PARK_Y + DuoAutos.PARK_OVERSHOOT_IN, DuoAutos.D_PARK_HEADING_DEG), blue);

        // ---- THE 2026-12-10 PLAN (user; built, NOT run): see DuoAutos.D2_* ----
        // the audience flower as in Solo: the pre-position and the ram turned D_FLOWER_APPROACH_DEG on the straight-in path, the back-out square
        Pose2d flowerPre = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_PRE_X, DuoAutos.D2_FLOWER_Y, flowerHeading), blue);
        Pose2d flowerRam = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_AT_X + DuoAutos.FLOWER_RAM_OVERSHOOT_IN, DuoAutos.D2_FLOWER_Y, flowerHeading), blue);
        Pose2d flowerBack = DuoKit.forAlliance(DuoKit.pose(DuoAutos.FLOWER_AT_X - DuoAutos.FLOWER_BACKOFF_IN, DuoAutos.D2_FLOWER_Y, DuoAutos.FLOWER_HEADING_DEG), blue);
        // the nectar swoop: across the loading zone's inner corner nearest the garden, heading 180 (the intake leading), at limited power, never stopping
        Pose2d swoopStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_START_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        Pose2d swoopEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_END_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        double flowerAimTurn = DuoKit.forAlliance(DuoKit.pose(0, 0, DuoAutos.FLOWER_HEADING_DEG), blue).heading.toDouble();
        RunLog.event(String.format(java.util.Locale.US, "AUTO DARYL 2026-12-10 plan: garden slide, %s, audience flower (turned %+.0f deg), a PARTIAL salvo of %d, the nectar swoop at y %.1f from x %.1f to %.1f (power %.2f), "
                + "straight to the rear spot (no via), the ASSUMED load %s into the rear cell, the Blue Wall flower, its salvo into the rear cell, the park in the loading zone corner (blue frame)", DuoAutos.D_GARDEN_KICK ? "jam kick" : "no kick",
                DuoAutos.D_FLOWER_APPROACH_DEG, DuoAutos.D2_PARTIAL_COUNT, DuoAutos.D2_SWOOP_Y, DuoAutos.D2_SWOOP_START_X, DuoAutos.D2_SWOOP_END_X, DuoAutos.D2_SWOOP_POWER,
                DuoAutos.D2_ASSUMED_LOAD));

        // the full guards (D2_FULL_GUARD, 2026-12-11, from Supremo; built, not run): the intake OUT and the feed wheel still once the robot reads full for S_GUARD_TRIP_SEC
        final DuoKit.FullGuard swoopGuard = new DuoKit.FullGuard(m, "nectar swoop", DuoAutos.D2_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        final DuoKit.FullGuard wallGuard = new DuoKit.FullGuard(m, "wall flower", DuoAutos.D2_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        return new SequentialAction(
                // 1. the preload into the rear cell (formula aim, the grid's speed), from HOLD
                new InstantAction(() -> m.setLaunchGrid(true, "Auton - Duo Daryl, from Start (the preload: the grid's flywheel speed only)")),
                ready(m),
                new InstantAction(() -> {
                    m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN);
                    // 2026-12-10 (user, after the 19:36-19:39 runs): the wheel still while the arm waits at 141 deg, and the preload's 4 assumed, not counted
                    if (DuoAutos.D_PRELOAD_FEED_WHEEL_STILL) m.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
                    m.setNextSalvoPulseScale(DuoAutos.PRELOAD_PULSE_SCALE, "the preload (DuoAutos.PRELOAD_PULSE_SCALE)");   // 2026-12-12 (user): pulse 3 shorter, the 4th pollen flew long
                    // the arm to the launch-ready 141 deg AT ONCE with the fast move, during the spin-up and the aim (time review 2026-12-10; was the plain move after the aim); the old approach if refused
                    if (!m.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, "the preload, at Start")) m.setNextLaunchApproach();
                }),
                k.launch(drive, m, rearCell, blue, "preload", DuoAutos.D_PRELOAD_TRIM_DEG),

                // 2. the garden: Solo's slide and the jam kick while driving on (D_GARDEN_SLIDE); else the old pre-position, slow pickup and squaring
                DuoAutos.D_GARDEN_SLIDE
                        ? new SequentialAction(
                                k.note("Garden slide: to the pre-position at heading 90, the side to the rear wall"),
                                k.slidePreLeg("garden slide pre-position", drive, slidePre),
                                k.note("Intake ON: garden slide along the rear wall into the corner"),
                                m.setIntake(true),
                                k.slideLegUntilStill("garden slide (along the wall into the corner)", drive, slidePress, DuoAutos.D2_SLIDE_MIN_SEC, DuoAutos.D2_SLIDE_STILL_IN_PER_S, DuoAutos.D2_SLIDE_STILL_LOOPS),
                                new InstantAction(() -> { if (DuoAutos.D_GARDEN_KICK) m.scheduleIntakeKick(AutonSolo.GARDEN_KICK_AFTER_SEC, AutonSolo.GARDEN_KICK_SEC, AutonSolo.GARDEN_KICK_POWER, AutonSolo.GARDEN_KICK_CHECK_SEC, "garden jam kick"); }))
                        : new SequentialAction(
                                k.note("Garden pre-position"),
                                k.passLeg("garden pre-position", drive, gardenPre),
                                k.note("Intake ON: garden, slow"),
                                m.setIntake(true),
                                k.slowLeg("garden pickup (slow)", drive, gardenEnd),
                                k.note("Square on the wall"),
                                k.passLeg("square approach", drive, squarePre),
                                k.timed("square on the wall", new SquareOnWall(drive, squareHeadingRad, squareFlushX, squareFlushY))),

                // 3. around the hive to the audience launch spot (56, 36): the garden pollen into the audience cell, as Solo
                k.note("Around the outside of the hive support rails, intake still ON so every element gets in"),
                k.crossPassLeg("east helper (outside the support rails, not stopping)", drive, eastHelper, DuoAutos.D2_PASS_TOL_IN),
                new InstantAction(() -> m.setOpenCell(audCell)),
                ready(m),
                k.readyWhenClose(k.launchLeg("audience launch spot", drive, audSpot), drive, m, audSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),   // the arm at the HOLD while intaking, to the four-pollen launch-ready as late as possible (user)
                k.launchOnGrid(drive, m, audCell, blue, "garden pollen", DuoAutos.D_GRID_TRIM_DEG),

                // 4. the audience flower as Solo (angled ram, jostle, straight back-out, the ramp stowing in the turn), then a PARTIAL salvo: 2 pollen out, 2 kept at the front of the track
                new InstantAction(m::requestDeploy),
                k.note("To the audience flower pre-position, turning to the flower"),
                k.wallPreLegSettle("flower pre-position", drive, flowerPre, DuoAutos.D2_PRE_SETTLE_SEC),   // no settle: the ram follows (time review)   // the wall flower's tolerances (2.5 in / 4 deg): the 02:24 run sat still 1.0 in short until the 2.2 s timeout; the ram corrects the rest
                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                k.note("Intake ON: audience flower (held IN)"),
                m.setIntake(true),
                m.forceIntakeIn(true),
                k.flowerRamLeg("ram the flower", drive, flowerRam, DuoAutos.D_FLOWER_APPROACH_DEG != 0.0 ? AutonSolo.FLOWER_RAM_MAX_TURN : Double.NaN),
                k.timed("flower jostle", new Jostle(drive, k.jostleDone(m, DuoAutos.D2_FLOWER_JOSTLE_DEADLINE_SEC),
                        () -> m.counter == null ? 0 : m.counter.count(), DuoAutos.FLOWER_PAUSE_MAX_SEC)),
                k.backOutPassLeg("flower back-out (straight, not stopping)", drive, flowerBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                ready(m),
                k.readyWhenClose(k.stowWhenTurned(k.launchLeg("audience launch spot (after the flower)", drive, audSpot), drive, m, flowerAimTurn), drive, m, audSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),   // the arm ahead as late as the predicted arrival allows (user, 2026-12-10)
                // no wait for the ramp to stow (user, 2026-12-10: the ramp does not block a shot; the 02:41 run stood 0.39 s here): it stows during the aim and the salvo
                k.note("Aim (grid) and a PARTIAL salvo of " + DuoAutos.D2_PARTIAL_COUNT + ": the rest stay at the front of the track"),
                k.timed("aim: flower pollen (partial)", DuoKit.withLaunchData(new AimAtCell(drive, audCell, blue, DuoAutos.D_GRID_TRIM_DEG, 0.0))),
                k.timed("partial salvo: flower pollen", m.launchPartial(DuoAutos.D2_PARTIAL_COUNT, DuoAutos.D2_PARTIAL_RELEASE_MARGIN_DEG)),   // ends once the 2nd is out (time review)
                DuoAutos.D2_FORCED_INTAKE_RELEASE ? new SequentialAction(m.forceIntakeIn(false), m.setIntake(true)) : new InstantAction(() -> { }),   // 2026-12-11: the stop at full applies again for the swoop, the intake asked IN (Supremo's 23:50 jam)

                // 5. the nectar swoop across the loading zone's inner corner nearest the garden, the intake leading, never stopping
                // the assumed load from here: the flywheel stays at the POLLEN speed for its first element while the nectar come in (the 02:24 run: it went to the nectar speed and the salvo waited ~0.7 s)
                new InstantAction(() -> m.setAssumedLoad(DuoAutos.D2_ASSUMED_LOAD, DuoAutos.D2_CHECK_LOAD)),   // checked against the track sensors before the launch (user: trust the sensors)
                new InstantAction(() -> m.startNectarCheck("nectar swoop")),   // the ALLIANCE CHECK (2026-12-12, user): a sure nectar picked up here is our colour; to the TeleOp by PoseStorage
                k.note("Nectar swoop: across the loading zone corner, intake ON, not stopping"),
                new ParallelAction(swoopGuard, new SequentialAction(
                k.passLeg("nectar swoop start", drive, swoopStart),
                k.timed("drive: nectar swoop (through the nectar)", new DriveToPose(drive, swoopEnd).withMaxOutput(DuoAutos.D2_SWOOP_POWER)
                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.D2_SWOOP_MAX_SEC)),
                // the via point back as a NON-stopping pass at full power (time review 2026-12-10): without it the 02:41 leg ran along x at y 32 and its front corner rode the hive's foot bar (23.15 to 23.6 s)
                DuoAutos.D2_REAR_VIA ? k.crossPassLeg("rear via point (clear of the hive's foot bar, not stopping)", drive, rearVia, DuoAutos.D2_REAR_VIA_TOL_IN, DuoAutos.D2_LONG_LEG_POWER)
                        : new InstantAction(() -> { }),

                // 6. the mixed salvo into the rear cell from the rear launch spot, in the ASSUMED order (the kept pollen first, the nectar last)
                new InstantAction(() -> m.setOpenCell(rearCell)),
                ready(m),
                k.readyWhenClose(k.launchLeg("rear launch spot (straight from the swoop)", drive, rearSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, rearSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC),   // the arm to launch-ready as late as the predicted arrival allows (user)
                new InstantAction(swoopGuard::finish))),
                new InstantAction(swoopGuard::release),   // the outtake stops before the mixed salvo
                new InstantAction(() -> m.setMixedSalvoAllowed(true)),   // the pusher check is off from INIT (D2_PUSHER_CHECK)
                k.launchOnGrid(drive, m, rearCell, blue, "MIXED " + DuoAutos.D2_ASSUMED_LOAD + " (kept pollen + nectar)", DuoAutos.D_REAR_TRIM_DEG),
                new InstantAction(() -> m.setMixedSalvoAllowed(false)),

                // 7. the Blue Wall flower, its pollen into the same (rear) cell from the rear launch spot; then the park (step 8)
                new InstantAction(m::requestDeploy),
                k.note("To the Blue Wall flower pre-position"),
                k.wallPreLegSettle("wall flower pre-position", drive, wallPre, DuoAutos.D2_PRE_SETTLE_SEC),
                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                k.note("Intake ON: Blue Wall flower (held IN)"),
                m.setIntake(true),
                m.forceIntakeIn(true),
                new InstantAction(wallGather::mark),   // 2026-12-10: the beam counts what the wall flower gives (D2_WALL_*)
                new ParallelAction(wallGuard, new SequentialAction(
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
                        DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),   // 2026-12-10: waits while a pollen is still on its way in   // the arm at the HOLD while intaking, to the four-pollen launch-ready as late as possible (user)
                new InstantAction(wallGuard::finish))),
                new InstantAction(wallGuard::release),   // the outtake stops before the wall flower salvo
                // no wait for the ramp to stow (user, 2026-12-10: the ramp does not block a shot; the 02:41 run stood 0.39 s here): it stows during the aim and the salvo
                k.launchOnGrid(drive, m, rearCell, blue, "wall flower pollen (rear cell)", DuoAutos.D_REAR_TRIM_DEG),   // ends once the last pollen is out: the park starts while the arm finishes
                DuoAutos.D2_FORCED_INTAKE_RELEASE ? m.forceIntakeIn(false) : new InstantAction(() -> { }),   // 2026-12-11: the wall flower's forced intake let go for the park

                // 8. the park (user, 2026-12-10, no time guard): the hive-side corner of the loading zone (22, 55.1) at heading 30 through the via point (-20, 44), not stopping there; full power
                k.note("Park through the via point (clear of the hive's foot bar), full power"),
                k.crossPassLeg("park via point (not stopping)", drive, parkVia, DuoAutos.D2_PASS_TOL_IN),
                k.parkLeg("park (full power)", drive, park),
                k.timed("ramp stow (final)", k.rampTo(m, false)),
                new InstantAction(m::stopFlywheel)
        );
    }

    /** The launch-ready request: nothing with D_TELEOP_LOAD_CONTROL (the arm stays at HOLD until the salvo, as in the TeleOp and Solo). */
    private static Action ready(Mechanisms m) {
        return new InstantAction(() -> { if (!DuoAutos.D_TELEOP_LOAD_CONTROL) m.requestLaunchReady(); });
    }

    /** Moves a blue-frame Blue Wall flower pose onto the approach line D2_WALL_FLOWER_X and adds the Dashboard nudge. */
    private static Pose2d nudge(Pose2d p) {
        // the approach line on the flower's centre (D2_WALL_FLOWER_X, 2026-12-10 late): the turned audience line is at x -FLOWER_AT_Y, moved to D2_WALL_FLOWER_X
        return new Pose2d(p.position.x + (DuoAutos.D2_WALL_FLOWER_X + DuoAutos.FLOWER_AT_Y) + DuoAutos.WALL_FLOWER_DX_IN, p.position.y + DuoAutos.WALL_FLOWER_DY_IN, p.heading.toDouble());
    }
}
