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
import org.firstinspires.ftc.teamcode.motion.ParallelAction;
import org.firstinspires.ftc.teamcode.motion.Jostle;
import org.firstinspires.ftc.teamcode.motion.SequentialAction;
import org.firstinspires.ftc.teamcode.motion.SquareOnWall;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * SUPREMO (2026-12-10 late, the user's design; built, NOT run): the Duo Daryl plan without the audience flower (the partner takes it, with its preload, for 8 pollen), plus a BLIND GATHER along the rear wall.
 * Blue frame; red is turned 180 deg about the center. Everything not listed here is Daryl's (DuoAutos.D_*, D2_*); the new values are DuoAutos.S_*.
 *
 *   1. Preload into the REAR cell (as Daryl).
 *   2. Garden slide and jam kick (as Daryl), around the hive by the east helper to the audience launch spot (56, 36); a PARTIAL salvo of S_GARDEN_PARTIAL_COUNT (2) into the AUDIENCE cell,
 *      the other 2 kept at the front of the track.
 *   3. Straight on to the nectar swoop; the ASSUMED load S_ASSUMED_LOAD (PPN: only 1 nectar assumed, user 2026-12-10 late), checked by the track sensors; the via point; the MIXED salvo into the
 *      REAR cell from (-55.6, 26.2) (as Daryl).
 *   4. The Blue Wall flower and its salvo into the REAR cell (as Daryl).
 *   5. The BLIND GATHER (S_OPEN_GATHER, user 2026-12-10 late): RAM along the middle seam on our side (heading 180, intake leading, centre at y S_SEAM_Y_IN) from x S_SEAM_START_X into the rear wall;
 *      back off S_TURN_BACKOFF_IN and turn to heading 90 in place; a FAST SLIDE along the rear wall all the way into the corner (herding what it does not swallow); to the shooting spot
 *      (S_SHOOT_X, S_SHOOT_Y) near the start, nearly straight at the rear cell, and a salvo into the REAR cell (whatever came in; autos always launch).
 *   6. NO PARK (S_PARK false, user 2026-12-10 late); the ramp stowed and the flywheel stopped at the end. The estimate: the last salvo ends at about 30.8 s; the user will speed it up.
 * 2026-12-12 (user; built, NOT run): step 3's mixed salvo waits until S_MIXED_NOT_BEFORE_SEC (15.4 s since the 15:19 run; 14.4 before) for the partner's 2nd tip; step 5 is REVERSED (S_REVERSE_GATHER): one leg to the corner end
 *   of the rear wall at heading -90, a fast slide back along the wall to y S_RG_END_Y near the start, the salvo there (estimate 4.4 s, the salvo done about 28.3 s); skipped when it would start after
 *   S_GATHER_LATEST_START_SEC (25.3 s). Ran 11 times before (to 12-12 14:50) with the seam ram path, finishing at 29.5 to 30.0 s.
 */
@Autonomous(name = "Auton - Supremo", group = "Auto")
public class AutonDuoSupremo extends AutonDuoBase {

    /** ZERO (S_ZERO_CASE): nothing came in from the swoop, so our preload missed and tip 1 never happened. */
    private boolean zero = false;
    private int zeroBeamBase = 0;
    private int zeroCountBase = 0;
    private boolean zeroUseThread = false;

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
        return "Auton - Supremo";
    }

    /** The audience launch spot of the partial salvo (and the ZERO case's audience salvo), blue frame; Volts overrides it. */
    protected double audLaunchX() {
        return DuoAutos.D_LAUNCH_X;
    }

    protected double audLaunchY() {
        return DuoAutos.D_LAUNCH_Y;
    }

    /** True replaces the quick pick with the FULL blind pick (Clover's seam path into the garden corner) before the mixed salvo (Volts). */
    protected boolean fullBlindPick() {
        return false;
    }

    /** True skips the blind gather and parks after the flower salvo (Volts). */
    protected boolean parkAfterFlower() {
        return false;
    }

    /** True launches ALL the garden pollen at the audience spot instead of the partial (Volts). */
    protected boolean fullAudienceSalvo() {
        return false;
    }

    /** The assumed load of the mixed salvo after the swoop (and the quick pick); Volts overrides it (nothing kept from the garden). */
    protected String mixedAssumedLoad() {
        return DuoAutos.S_QUICK_PICK ? DuoAutos.S_QP_ASSUMED_LOAD : DuoAutos.S_ASSUMED_LOAD;
    }

    /** The east helper point before the audience spot, blue frame; Volts overrides it. */
    protected double helperX() {
        return DuoAutos.P_EAST_HELPER_X;
    }

    protected double helperY() {
        return DuoAutos.P_EAST_HELPER_Y;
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

        zero = false;
        if (DuoAutos.S_ZERO_CASE) {
            m.setBeamThreadAllowed(true);   // the 15 ms beam reads for the ZERO check (the once-per-loop read misses passes)
            RunLog.event("AUTO SUPREMO ZERO check ON (DuoAutos.S_ZERO_CASE): nothing in from the swoop = tip 1 never happened: the kept PP into the rear cell, the Blue Wall flower into the audience cell, the park");
        }
        HiveTarget rearCell = DuoKit.cellForAlliance(HiveTarget.BLUE_REAR, blue);        // blue: rear, red: audience
        HiveTarget audCell = DuoKit.cellForAlliance(HiveTarget.BLUE_AUDIENCE, blue);     // blue: audience, red: rear
        m.setOpenCell(rearCell);

        // the audience launch spot: the heading is the aim at the audience cell, from the grid below (the solo auto's spot; the far-cell extra is not used in the autos)
        // 2026-11-20 (user): the Solo auto's launch spot, blue (56, 36) / red (-56, -36), one spot for both audience-cell salvos, with the 2-D grid's aim (the bearing plus the grid's residual there) and speed
        Pose2d audXY = DuoKit.forAlliance(DuoKit.pose(audLaunchX(), audLaunchY(), 0.0), blue);   // Volts (a fork) tucks it in clear of a partner in the audience flower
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

        Pose2d eastHelper = DuoKit.forAlliance(DuoKit.pose(helperX(), helperY(), DuoAutos.P_HELPER_HEADING_DEG), blue);
        Pose2d rearVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.D2_REAR_VIA_HEADING_DEG), blue);
        Pose2d parkVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_VIA_X, DuoAutos.D_PARK_VIA_Y, DuoAutos.D_PARK_HEADING_DEG), blue);
        Pose2d park = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D_PARK_X, DuoAutos.D_PARK_Y + DuoAutos.PARK_OVERSHOOT_IN, DuoAutos.D_PARK_HEADING_DEG), blue);
        Pose2d zeroRgVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.S_Z_RG_VIA_X, DuoAutos.S_Z_RG_VIA_Y, -90.0), blue);   // ZERO: from the audience spot back past the Blue Wall flower's south side
        Pose2d zeroAudVia = DuoKit.forAlliance(DuoKit.pose(DuoAutos.S_Z_AUD_VIA_X, DuoAutos.S_Z_AUD_VIA_Y, 0.0), blue);   // ZERO: from the flower to the audience spot, north of the hive's foot bar

        // ---- THE 2026-12-10 PLAN (user; built, NOT run): see DuoAutos.D2_* ----
        // the nectar swoop: across the loading zone's inner corner nearest the garden, heading 180 (the intake leading), at limited power, never stopping
        Pose2d swoopStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_START_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        Pose2d swoopEnd = DuoKit.forAlliance(DuoKit.pose(DuoAutos.D2_SWOOP_END_X, DuoAutos.D2_SWOOP_Y, 180.0), blue);
        RunLog.event(String.format(java.util.Locale.US, "AUTO SUPREMO plan: preload, garden slide (%s), a PARTIAL salvo of %d into the audience cell, the nectar swoop, the MIXED %s (assumed, sensor-checked) "
                + "into the rear cell, the Blue Wall flower and its salvo, %s, %s (blue frame)", DuoAutos.D_GARDEN_KICK ? "jam kick" : "no kick", DuoAutos.S_GARDEN_PARTIAL_COUNT, DuoAutos.S_ASSUMED_LOAD,
                DuoAutos.S_OPEN_GATHER ? String.format(java.util.Locale.US, "the BLIND GATHER (seam ram at y %.1f from x %.1f at %.2f, slide into the corner at %.2f, salvo from (%.1f, %.1f))",
                        DuoAutos.S_SEAM_Y_IN, DuoAutos.S_SEAM_START_X, DuoAutos.S_RAM_POWER, DuoAutos.S_SLIDE_POWER, DuoAutos.S_SHOOT_X, DuoAutos.S_SHOOT_Y) : "no blind gather (S_OPEN_GATHER off)",
                DuoAutos.S_PARK ? "the park" : "NO park (S_PARK off)"));

        // the blind gather (S_*): the seam ram into the rear wall, the turn off the wall, the slide into the corner, the shooting spot near the start
        double frontFlushX = -(FieldGeometry.HALF_IN - profile.originFromFrontIn());   // heading 180, the front on the rear wall
        Pose2d seamStart = DuoKit.forAlliance(DuoKit.pose(DuoAutos.S_SEAM_START_X, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamRam = DuoKit.forAlliance(DuoKit.pose(frontFlushX - DuoAutos.S_RAM_INTO_WALL_IN, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamBack = DuoKit.forAlliance(DuoKit.pose(frontFlushX + DuoAutos.S_TURN_BACKOFF_IN, DuoAutos.S_SEAM_Y_IN, 180.0), blue);
        Pose2d seamTurn = DuoKit.forAlliance(DuoKit.pose(frontFlushX + DuoAutos.S_TURN_BACKOFF_IN, DuoAutos.S_SEAM_Y_IN, 90.0), blue);
        Pose2d wallPress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_PRESS_INTO_WALL_IN, DuoAutos.S_SEAM_Y_IN, 90.0), blue);
        Pose2d cornerPress = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_SLIDE_INTO_WALL_IN, slideFlushY + AutonSolo.GARDEN_SLIDE_OVERSHOOT_IN, 90.0), blue);
        final DuoKit.FullGuard fullGuard = new DuoKit.FullGuard(m, "blind gather", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        final DuoKit.FullGuard bpGuard = new DuoKit.FullGuard(m, "full blind pick", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        Pose2d bpReturn = DuoKit.forAlliance(DuoKit.pose(slideFlushX + DuoAutos.C_RETURN_OFF_WALL_IN, DuoAutos.C_RETURN_Y, 90.0), blue);   // Volts' full blind pick: off the rear wall (Clover's return)
        final DuoKit.FullGuard quickGuard = new DuoKit.FullGuard(m, "quick blind pick", DuoAutos.S_GATHER_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        // the reversed gather (S_REVERSE_GATHER, 2026-12-12): heading -90 (the intake facing along the rear wall toward the start), the RIGHT side on the rear wall
        Pose2d rgStart = DuoKit.forAlliance(DuoKit.pose(slideFlushX + DuoAutos.S_RG_START_GAP_IN, DuoAutos.S_RG_START_Y, -90.0), blue);
        Pose2d rgEnd = DuoKit.forAlliance(DuoKit.pose(slideFlushX - DuoAutos.S_RG_INTO_WALL_IN, DuoAutos.S_RG_END_Y, -90.0), blue);
        Pose2d shootXY = DuoKit.forAlliance(DuoKit.pose(DuoAutos.S_SHOOT_X, DuoAutos.S_SHOOT_Y, 0.0), blue);
        LaunchGridMap.Result shootGrid = DuoKit.launchData(rearCell, shootXY.position.x, shootXY.position.y, blue);
        double shootAim = shootGrid.hasValues()
                ? Math.atan2(rearCell.y - shootXY.position.y, rearCell.x - shootXY.position.x) + Math.toRadians(shootGrid.residualDeg)
                : TargetLock.aimHeadingRad(shootXY.position.x, shootXY.position.y, rearCell, 0.0);
        Pose2d shootSpot = new Pose2d(shootXY.position.x, shootXY.position.y, shootAim + Math.toRadians(DuoAutos.S_SHOOT_TRIM_DEG));

        return new SequentialAction(
                // 1. the preload into the rear cell (formula aim, the grid's speed), from HOLD
                new InstantAction(() -> m.setLaunchGrid(true, autoName() + ", from Start (the preload: the grid's flywheel speed only)")),
                ready(m),
                new InstantAction(() -> {
                    m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN);
                    // 2026-12-10 (user, after the 19:36-19:39 runs): the wheel still while the arm waits at 141 deg, and the preload's 4 assumed, not counted
                    if (DuoAutos.D_PRELOAD_FEED_WHEEL_STILL) m.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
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
                k.note(fullAudienceSalvo() ? "Aim (grid) and a FULL salvo of the garden pollen (Volts)" : "Aim (grid) and a PARTIAL salvo of " + DuoAutos.S_GARDEN_PARTIAL_COUNT + " of the garden pollen: the rest stay at the front of the track"),
                k.timed("aim: garden pollen (partial)", DuoKit.withLaunchData(new AimAtCell(drive, audCell, blue, DuoAutos.D_GRID_TRIM_DEG, 0.0))),
                fullAudienceSalvo()
                        ? k.launchOnGrid(drive, m, audCell, blue, "garden pollen (FULL, audience cell)", DuoAutos.D_GRID_TRIM_DEG)
                        : k.timed("partial salvo: garden pollen", m.launchPartial(DuoAutos.S_GARDEN_PARTIAL_COUNT, DuoAutos.D2_PARTIAL_RELEASE_MARGIN_DEG)),
                // (no audience flower: the partner takes it)

                // 5. the nectar swoop across the loading zone's inner corner nearest the garden, the intake leading, never stopping
                // the assumed load from here: the flywheel stays at the POLLEN speed for its first element while the nectar come in (the 02:24 run: it went to the nectar speed and the salvo waited ~0.7 s)
                new InstantAction(() -> m.setAssumedLoad(mixedAssumedLoad(), DuoAutos.D2_CHECK_LOAD)),   // checked against the track sensors before the launch (user: trust the sensors)
                new InstantAction(() -> m.startNectarCheck("nectar swoop")),   // the ALLIANCE CHECK (2026-12-12, user): a sure nectar picked up here is our colour; to the TeleOp by PoseStorage
                k.note("Nectar swoop: across the loading zone corner, intake ON, not stopping"),
                new InstantAction(() -> {
                    if (!DuoAutos.S_ZERO_CASE) return;
                    zeroUseThread = m.beamThread != null;
                    zeroBeamBase = zeroBlocks(m);
                    zeroCountBase = m.counter != null && m.counter.isValid() ? m.counter.count() : 0;
                    RunLog.event(String.format(java.util.Locale.US, "SUPREMO ZERO count start: beam %d (%s), track %s", zeroBeamBase, zeroUseThread ? "thread" : "loop read",
                            m.counter == null ? "-" : m.counter.slotsCompact()));
                }),
                k.passLeg("nectar swoop start", drive, swoopStart),
                k.timed("drive: nectar swoop (through the nectar)", new DriveToPose(drive, swoopEnd).withMaxOutput(DuoAutos.D2_SWOOP_POWER)
                        .withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0).withTimeout(DuoAutos.D2_SWOOP_MAX_SEC)),
                // the via point back as a NON-stopping pass at full power (time review 2026-12-10): without it the 02:41 leg ran along x at y 32 and its front corner rode the hive's foot bar (23.15 to 23.6 s)
                DuoAutos.D2_REAR_VIA ? k.crossPassLeg("rear via point (clear of the hive's foot bar, not stopping)", drive, rearVia, DuoAutos.D2_REAR_VIA_TOL_IN, DuoAutos.D2_LONG_LEG_POWER)
                        : new InstantAction(() -> { }),
                DuoAutos.S_ZERO_CASE ? zeroCheck(m, k) : new InstantAction(() -> { }),
                branch(() -> zero, new SequentialAction(
                        // ZERO (S_ZERO_CASE, user 2026-12-13; built, NOT run): tip 1 never happened, the rear cell is still up: no quick pick, no wait; the kept PP into the REAR cell at once,
                        // the Blue Wall flower into the AUDIENCE cell from the audience spot, the park
                        k.note("ZERO: tip 1 never happened: the kept pollen into the rear cell, then the Blue Wall flower into the audience cell, then the park"),
                        new InstantAction(() -> {
                            m.setAssumedLoad(null);
                            m.setOpenCell(rearCell);
                        }),
                        ready(m),
                        k.readyWhenClose(k.launchLeg("ZERO rear launch spot (the kept pollen)", drive, rearSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, rearSpot,
                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC),
                        k.launchOnGrid(drive, m, rearCell, blue, "ZERO kept pollen (rear cell: tip 1)", DuoAutos.D_REAR_TRIM_DEG),
                        new InstantAction(m::requestDeploy),
                        k.wallPreLegSettle("ZERO wall flower pre-position", drive, wallPre, DuoAutos.D2_PRE_SETTLE_SEC, DuoAutos.WALL_FLOWER_PRE_POS_TOL_IN),
                        k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                        m.setIntake(true),
                        m.forceIntakeIn(true),
                        new InstantAction(wallGather::mark),
                        k.flowerRamLeg("ZERO ram the wall flower", drive, wallRam, DuoAutos.D_FLOWER_APPROACH_DEG != 0.0 ? AutonSolo.FLOWER_RAM_MAX_TURN : Double.NaN),
                        k.timed("ZERO wall flower jostle", new Jostle(drive, DuoAutos.D2_WALL_LEAVE_ON_FOUR
                                ? k.doneOrFourIn(k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC), wallGather, DuoAutos.D2_WALL_FOUR, DuoAutos.D2_WALL_FOUR_QUIET_SEC)
                                : k.jostleDone(m, DuoAutos.D2_WALL_JOSTLE_DEADLINE_SEC),
                                () -> m.counter == null ? 0 : m.counter.count(), DuoAutos.FLOWER_PAUSE_MAX_SEC)),
                        DuoAutos.D2_WALL_LEAVE_ON_FOUR ? k.timed("ZERO wall flower extra press", k.pressUntilFourIn("GATHER wall flower extra press", drive, wallGather, DuoAutos.D2_WALL_FOUR,
                                DuoAutos.D2_WALL_FOUR_QUIET_SEC, DuoAutos.D2_WALL_EXTRA_PRESS_SEC)) : new InstantAction(() -> { }),
                        k.backOutPassLeg("ZERO wall flower back-out (straight, not stopping)", drive, wallBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                        new InstantAction(m::requestStowNow),
                        m.forceIntakeIn(false),
                        new InstantAction(() -> m.setOpenCell(audCell)),
                        k.crossPassLeg("ZERO audience via (north of the hive, not stopping)", drive, zeroAudVia, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                        ready(m),
                        k.readyWhenClose(k.launchLeg("ZERO audience launch spot (wall flower)", drive, audSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, audSpot,
                                DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                                DuoAutos.D2_WALL_READY_WAITS ? wallGather : null, DuoAutos.D2_WALL_READY_WAIT_MAX_SEC),
                        k.launchOnGrid(drive, m, audCell, blue, "ZERO wall flower pollen (audience cell)", DuoAutos.D_GRID_TRIM_DEG),
                        // then the normal blind pick (the reversed slide along the rear wall) at FULL power, no salvo (the load goes to the TeleOp), and the park (user, 2026-12-13)
                        k.note("ZERO: the reversed blind pick at full power (no salvo), then the park"),
                        m.setIntake(true),
                        new ParallelAction(fullGuard, new SequentialAction(
                                k.crossPassLeg("ZERO blind pick via (clear of the Blue Wall flower, not stopping)", drive, zeroRgVia, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                                k.passLeg("ZERO reversed gather start (corner end of the rear wall)", drive, rgStart),
                                k.slideUntilY("ZERO reversed wall slide (full power)", drive, rgEnd, blue, DuoAutos.S_RG_END_Y, DuoAutos.S_RG_END_TOL_IN,
                                        () -> DuoAutos.S_Z_RG_SLIDE_POWER, DuoAutos.S_RG_SLIDE_MAX_SEC, DuoAutos.S_RG_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                new InstantAction(fullGuard::finish))),
                        new InstantAction(fullGuard::release),
                        new InstantAction(() -> RunLog.event(String.format(java.util.Locale.US, "PARK (Supremo ZERO) at %.2f s into the auto", k.autoClock.seconds()))),
                        k.crossPassLeg("ZERO park via point (not stopping)", drive, parkVia, DuoAutos.D2_PASS_TOL_IN),
                        k.parkLeg("ZERO park (full power)", drive, park),
                        k.timed("ramp stow (final)", k.rampTo(m, false)),
                        new InstantAction(m::stopFlywheel)),
                new SequentialAction(

                // 5b. THE QUICK BLIND PICK (S_QUICK_PICK, 2026-12-13, user; built, NOT run): in the wait before the mixed salvo, the seam ram beside the centerline into the rear wall (intake on, at most
                // one more element fits after PP + N), back off, then on to the rear spot as before. Skipped when the swoop ended after S_QP_LATEST_START_SEC.
                // 5a. THE FULL BLIND PICK (Volts, fullBlindPick(), user 2026-12-13; built, NOT run): Clover's seam path in place of the quick pick: the seam ram, back off, turn, press onto the rear wall,
                // the slide into the garden corner, the return pass; then the rear spot and the mixed salvo as before
                fullBlindPick() ? new SequentialAction(
                        k.note("FULL blind pick: the seam ram, the turn, the press, the slide along the rear wall into the corner, the return pass"),
                        m.setIntake(true),
                        new ParallelAction(bpGuard, new SequentialAction(
                                k.passLeg("blind pick: seam ram start", drive, seamStart),
                                k.slideLegUntilStill("blind pick: seam ram (along the seam into the rear wall)", drive, seamRam, DuoAutos.S_RAM_POWER, DuoAutos.S_RAM_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                k.backOutPassLeg("blind pick: back off the rear wall (room to turn)", drive, seamBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                                k.timed("drive: blind pick: turn to slide along the rear wall", new DriveToPose(drive, seamTurn).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.S_TURN_TOL_DEG)
                                        .withSettle(0.0).withTimeout(1.0)),
                                k.slideLegUntilStill("blind pick: press onto the rear wall (sideways)", drive, wallPress, DuoAutos.S_PRESS_POWER, DuoAutos.S_PRESS_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                k.slideLegUntilStill("blind pick: wall slide (along the rear wall into the corner)", drive, cornerPress, DuoAutos.S_SLIDE_POWER, DuoAutos.S_SLIDE_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                k.crossPassLeg("blind pick: return pass (off the rear wall, not stopping)", drive, bpReturn, DuoAutos.D2_PASS_TOL_IN, DuoAutos.D2_LONG_LEG_POWER),
                                new InstantAction(bpGuard::finish))),
                        new InstantAction(bpGuard::release))
                : DuoAutos.S_QUICK_PICK
                        ? k.unlessLate("quick blind pick", DuoAutos.S_QP_LATEST_START_SEC, new SequentialAction(
                                k.note("Quick blind pick: the seam ram beside the centerline into the rear wall, then the rear launch spot"),
                                new ParallelAction(quickGuard, new SequentialAction(
                                        new ParallelAction(
                                                k.passLeg("quick pick: seam ram start", drive, seamStart),
                                                armPastHold(m, DuoAutos.S_QP_ARM_DEG, 2.0, "the quick blind pick: the track opened")),
                                        k.slideLegUntilStill("quick pick: seam ram (along the seam into the rear wall)", drive, seamRam, DuoAutos.S_RAM_POWER, DuoAutos.S_RAM_MAX_SEC,
                                                DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                        k.backOutPassLeg("quick pick: back off the rear wall (room to turn)", drive, seamBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                                        new InstantAction(quickGuard::finish))),
                                new InstantAction(quickGuard::release)))
                        : new InstantAction(() -> { }),

                // 6. the mixed salvo into the rear cell from the rear launch spot, in the ASSUMED order (the kept pollen first, the nectar last)
                new InstantAction(() -> m.setOpenCell(rearCell)),
                ready(m),
                k.readyWhenClose(k.launchLeg("rear launch spot (straight from the swoop)", drive, rearSpot, DuoAutos.D2_LONG_LEG_POWER), drive, m, rearSpot,
                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC),   // the arm to launch-ready as late as the predicted arrival allows (user)
                k.waitUntil("mixed salvo (the partner's 2nd tip)", DuoAutos.S_MIXED_NOT_BEFORE_SEC),   // 2026-12-12 (user): not before 15.4 s (14.4 until the 15:19 run), so the partner's second tip has landed
                new InstantAction(() -> m.setMixedSalvoAllowed(true)),   // the pusher check is off from INIT (D2_PUSHER_CHECK)
                k.launchOnGrid(drive, m, rearCell, blue, "MIXED " + mixedAssumedLoad() + " (assumed; kept pollen + nectar)", DuoAutos.D_REAR_TRIM_DEG),
                new InstantAction(() -> m.setMixedSalvoAllowed(false)),

                // 7. the Blue Wall flower, its pollen into the same (rear) cell from the rear launch spot; then the park (step 8)
                new InstantAction(m::requestDeploy),
                k.note("To the Blue Wall flower pre-position"),
                k.wallPreLegSettle("wall flower pre-position", drive, wallPre, DuoAutos.D2_PRE_SETTLE_SEC, DuoAutos.WALL_FLOWER_PRE_POS_TOL_IN),
                k.timed("ramp deploy (wait)", k.rampTo(m, true)),
                k.note("Intake ON: Blue Wall flower (held IN)"),
                m.setIntake(true),
                m.forceIntakeIn(true),
                new InstantAction(wallGather::mark),   // 2026-12-10: the beam counts what the wall flower gives (D2_WALL_*)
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
                // no wait for the ramp to stow (user, 2026-12-10: the ramp does not block a shot; the 02:41 run stood 0.39 s here): it stows during the aim and the salvo
                k.launchOnGrid(drive, m, rearCell, blue, "wall flower pollen (rear cell)", DuoAutos.D_REAR_TRIM_DEG),   // ends once the last pollen is out: the park starts while the arm finishes

                // 7b. the BLIND GATHER (S_OPEN_GATHER): REVERSED (S_REVERSE_GATHER, 2026-12-12): to the corner end of the rear wall, a fast slide back along it toward the start, the salvo there;
                // else the seam ram, the turn, the slide into the corner, the salvo near the start. Skipped when it would start after S_GATHER_LATEST_START_SEC.
                parkAfterFlower() ? k.note("No blind gather (Volts: the park after the flower salvo)")
                : DuoAutos.S_OPEN_GATHER && DuoAutos.S_REVERSE_GATHER
                        ? k.unlessLate("blind gather (reversed)", DuoAutos.S_GATHER_LATEST_START_SEC, new SequentialAction(
                                k.note("Blind gather (reversed): to the corner end of the rear wall, the intake facing back along it"),
                                m.forceIntakeIn(false),
                                m.setIntake(true),
                                new ParallelAction(fullGuard, new SequentialAction(
                                k.passLeg("reversed gather start (corner end of the rear wall)", drive, rgStart),
                                ready(m),
                                k.readyWhenClose(k.slideUntilY("reversed wall slide (back along the rear wall toward the start)", drive, rgEnd, blue, DuoAutos.S_RG_END_Y, DuoAutos.S_RG_END_TOL_IN,
                                                () -> {
                                                    double now = k.autoClock.seconds();
                                                    double slideSec = DuoAutos.S_RG_FINISH_SEC - now - DuoAutos.S_RG_AFTER_SLIDE_SEC;
                                                    double pw = slideSec > 0 ? DuoAutos.S_RG_SLIDE_POWER * DuoAutos.S_RG_SLIDE_SEC_AT_POWER / slideSec : DuoAutos.S_RG_SLIDE_POWER_MAX;
                                                    pw = Math.max(DuoAutos.S_RG_SLIDE_POWER, Math.min(DuoAutos.S_RG_SLIDE_POWER_MAX, pw));
                                                    RunLog.event(String.format(java.util.Locale.US, "SLIDE POWER %.2f at %.2f s into the auto (%.2f s for the slide to finish by %.2f s; %.2f to %.2f)",
                                                            pw, now, slideSec, DuoAutos.S_RG_FINISH_SEC, DuoAutos.S_RG_SLIDE_POWER, DuoAutos.S_RG_SLIDE_POWER_MAX));
                                                    return pw;
                                                }, DuoAutos.S_RG_SLIDE_MAX_SEC, DuoAutos.S_RG_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS), drive, m, rgEnd,
                                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                                new InstantAction(fullGuard::finish))),
                                new InstantAction(fullGuard::release),
                                new InstantAction(() -> m.setMixedSalvoAllowed(DuoAutos.S_GATHER_MIXED)),
                                k.launchOnGrid(drive, m, rearCell, blue, "blind gather (reversed, rear cell" + (DuoAutos.S_GATHER_MIXED ? ", mixed allowed)" : ")"), DuoAutos.S_SHOOT_TRIM_DEG, DuoAutos.S_RG_AIM_TIMEOUT_SEC),
                                new InstantAction(() -> m.setMixedSalvoAllowed(false))))
                        : DuoAutos.S_OPEN_GATHER
                        ? new SequentialAction(
                                k.note("Blind gather: to the seam ram start, the intake leading toward the rear wall"),
                                m.forceIntakeIn(false),   // the wall flower's forced intake let go (the 23:50 jam): a full robot stops the intake again
                                m.setIntake(true),
                                new ParallelAction(fullGuard, new SequentialAction(
                                k.passLeg("seam ram start", drive, seamStart),
                                k.slideLegUntilStill("seam ram (along the middle seam into the rear wall)", drive, seamRam, DuoAutos.S_RAM_POWER, DuoAutos.S_RAM_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                k.backOutPassLeg("back off the rear wall (room to turn)", drive, seamBack, DuoAutos.D2_BACKOUT_PASS_TOL_IN),
                                k.timed("drive: turn to slide along the rear wall", new DriveToPose(drive, seamTurn).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.S_TURN_TOL_DEG)
                                        .withSettle(0.0).withTimeout(1.0)),
                                k.slideLegUntilStill("press onto the rear wall (sideways)", drive, wallPress, DuoAutos.S_PRESS_POWER, DuoAutos.S_PRESS_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                k.note("Blind gather: FAST slide along the rear wall into the corner"),
                                k.slideLegUntilStill("wall slide (along the rear wall into the corner)", drive, cornerPress, DuoAutos.S_SLIDE_POWER, DuoAutos.S_SLIDE_MAX_SEC,
                                        DuoAutos.S_STILL_MIN_SEC, DuoAutos.S_STILL_IN_PER_S, DuoAutos.S_STILL_LOOPS),
                                ready(m),
                                k.readyWhenClose(k.launchLeg("shooting spot near the start", drive, shootSpot, DuoAutos.S_SHOOT_LEG_POWER), drive, m, shootSpot,
                                        DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG),
                                new InstantAction(fullGuard::finish))),
                                new InstantAction(fullGuard::release),
                                new InstantAction(() -> m.setMixedSalvoAllowed(DuoAutos.S_GATHER_MIXED)),   // a pollen + nectar each at its own speed (the 23:26 and 23:38 runs: one sweep at the nectar speed)
                                k.launchOnGrid(drive, m, rearCell, blue, "blind gather (rear cell" + (DuoAutos.S_GATHER_MIXED ? ", mixed allowed)" : ")"), DuoAutos.S_SHOOT_TRIM_DEG),
                                new InstantAction(() -> m.setMixedSalvoAllowed(false)))
                        : new InstantAction(() -> { }),

                // 8. the park only with S_PARK (off since 2026-12-10 late, user; Daryl's park): the hive-side corner of the loading zone (22, 55.1) at heading 30 through the via point (-20, 44), not stopping there; full power
                DuoAutos.S_PARK || parkAfterFlower()
                        ? new SequentialAction(
                                k.note("Park through the via point (clear of the hive's foot bar), full power"),
                                new InstantAction(() -> RunLog.event(String.format(java.util.Locale.US, "PARK at %.2f s into the auto", k.autoClock.seconds()))),
                                k.crossPassLeg("park via point (not stopping)", drive, parkVia, DuoAutos.D2_PASS_TOL_IN),
                                k.parkLeg("park (full power)", drive, park))
                        : k.note("No park (S_PARK off): ramp stow and flywheel stop"),
                k.timed("ramp stow (final)", k.rampTo(m, false)),
                new InstantAction(m::stopFlywheel)))
        );
    }

    /** The beam blocks so far (the 15 ms thread's merged count when it runs, else the once-per-loop read). */
    private int zeroBlocks(Mechanisms m) {
        if (zeroUseThread && m.beamThread != null) return m.beamThread.mergedCount();
        return m.beamBreak == null ? 0 : m.beamBreak.count();
    }

    /**
     * ZERO CHECK after the rear via (S_ZERO_CASE, user 2026-12-13): no beam block since the swoop started, no nectar letter and no unknown (?) letter on the track, and the count no higher than at the swoop start (the kept PP stay) means nothing came in, so our preload
     * missed and tip 1 never happened (the human player puts nectar out only after a tip). Logged either way.
     */
    private Action zeroCheck(Mechanisms m, DuoKit k) {
        return new InstantAction(() -> {
            int beam = zeroBlocks(m) - zeroBeamBase;
            boolean valid = m.counter != null && m.counter.isValid();
            String letters = valid ? m.counter.sensedLetters() : "";
            boolean nectarOnTrack = letters.indexOf('N') >= 0;
            boolean unknownOnTrack = letters.indexOf('?') >= 0;   // a nectar's edge often reads OTHER (2 of 15 Supremo swoops): something came in
            boolean countRose = valid && m.counter.count() > zeroCountBase;
            zero = beam == 0 && !nectarOnTrack && !unknownOnTrack && !countRose;
            RunLog.event(String.format(java.util.Locale.US, "SUPREMO ZERO CHECK after the via: %s (beam %d blocks since the swoop start, track %s, letters %s, count %d from %d); %.2f s into the auto",
                    zero ? "ZERO: nothing came in, tip 1 never happened: the kept pollen into the rear cell, the flower into the audience cell" : "not zero (as before)",
                    beam, m.counter == null ? "-" : m.counter.slotsCompact(), letters, valid ? m.counter.count() : -1, zeroCountBase, k.autoClock.seconds()));
        });
    }

    /** Runs a or b, chosen when it starts. */
    private static Action branch(java.util.function.BooleanSupplier pick, Action a, Action b) {
        return new Action() {
            private Action chosen = null;

            @Override
            public boolean run(com.acmerobotics.dashboard.telemetry.TelemetryPacket packet) {
                if (chosen == null) chosen = pick.getAsBoolean() ? a : b;
                return chosen.run(packet);
            }
        };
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

    /**
     * The arm to deg past HOLD once the pusher is still (Mechanisms.requestArmPastHold), polled beside a drive leg so it never holds the auto up; gives up (logged) after maxSec. deg NaN or 0: nothing.
     * The quick blind pick's open track (S_QP_ARM_DEG 30, user 2026-12-13: forward of HOLD opens the track; the -25 rest spot shrinks it).
     */
    private static Action armPastHold(Mechanisms m, double deg, double maxSec, String why) {
        return new Action() {
            private final com.qualcomm.robotcore.util.ElapsedTime clock = new com.qualcomm.robotcore.util.ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(com.acmerobotics.dashboard.telemetry.TelemetryPacket packet) {
                if (Double.isNaN(deg) || deg == 0.0) return false;
                if (!started) {
                    started = true;
                    clock.reset();
                }
                if (m.requestArmPastHold(deg, why)) return false;
                if (clock.seconds() >= maxSec) {
                    RunLog.event(String.format(java.util.Locale.US, "ARM MOVE to %.0f deg NOT SENT in %.1f s (the pusher was busy or moving): %s", deg, maxSec, why));
                    return false;
                }
                return true;
            }
        };
    }
}
