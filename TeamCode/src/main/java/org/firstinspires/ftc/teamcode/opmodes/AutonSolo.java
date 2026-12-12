package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.drive.HubImu;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointInitWatch;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.drive.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.FloorMapper;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.Actions;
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

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * SOLO AUTO ON THE 2-D LAUNCH GRID (2026-11-19, the user's decision; run on the robot from that evening and in six matches at the Novi Qualifier, 2026-11-21). Until then the audience-cell launch spot (for the garden pollen and the flower pollen) was (50.0, 26.3), which the
 * grid measured as a NO SHOT zone (the nearest measured spot, (48, 24), could not score). It was first (48.0, 36.0) and is (56, 36) since the same day (LAUNCH_X / LAUNCH_Y below, with the reason); (48, 36) is the grid's measured spot 18 of the far cell (GOOD, 35.3 in from the cell, 12 in from the
 * nearest no-shot spot, 12 in from the flower pose and 12.6 in from the helper point). From there the flywheel speed and the aim come from the grid (the grid is switched on after the preload, which keeps the
 * launch map and its trim from the start wall, where the grid only extrapolates), and the aim is the grid's: the bearing plus the spot's residual, with no trim (the old -2.5 deg trims were for the
 * formula aim at the old spot). The legs, the flower, the final gather and the park are unchanged. The earlier version is in the git history (before the commit that made this change).
 *
 * Solo auto (our partner just parks and stays out of the way). One path, written for BLUE from poses marked with the Auto Waypoint Marker
 * (2026-11-02) and snapped to the nearest 90 deg; RED is the same path turned 180 deg about the field center, (x, y, heading) to
 * (-x, -y, heading + 180), the field's symmetry. The alliance is picked in INIT with gamepad 1 (D-pad right = BLUE, left = RED).
 *
 * The robot finishes each action before it starts the next one (a drive settles, a salvo completes, the ramp settles). The flywheel runs from
 * Start and the launch map follows the distance to the open cell, so it is already up to speed when the robot gets to a launch spot.
 *
 *   1. Start (the TeleOp's start pose: back against the wall, y 16): turn onto the rear cell and launch the preload.
 *   2. Garden pre-position (heading 90, facing the Blue Wall), then the garden pickup with the intake running, driving along the rear wall. (Since 2026-11-19 in ONE leg at the angled heading, GARDEN_ONE_LEG; since 2026-11-20 with the squaring on the walls after it, at most GARDEN_SQUARING_MAX_SEC.)
 *   3. Around the outside of the hive's support rails via a helper point (HELPER_X, HELPER_Y), then to the launch spot (on the flower's line, LAUNCH_X, LAUNCH_Y) for the audience cell (the open cell
 *      after the first tip), with the intake still running so every element gets in (it stops by itself at 4, and is switched off on arrival); aim, launch.
 *   4. Deploy the ramp (after the salvo, or during it with RAMP_DEPLOY_DURING_LAUNCH) while backing to the flower pre-position and turning to heading 0, wait for it to settle;
 *      drive onto the flower with the intake running; jostle it (back and push, repeated: see Jostle) until the robot holds 4 elements (at most FLOWER_PAUSE_MAX_SEC).
 *   5. Stow the ramp, back off along the flower's line to the launch spot while turning onto the cell (FLOWER_TURN_WHILE_BACKING), aim, launch.
 *   6. FINAL GATHER (2026-11-05, FINAL_FLOWER_ENABLED, always runs when enabled): around the outside of the hive via the helper point to the flower on the robot's own
 *      alliance wall (the Blue Wall flower for blue), ram, a one-cycle jostle (ends by FINAL_JOSTLE_DEADLINE_SEC), back out, the ramp stows, and park in the hive-side corner of the loading zone
 *      (FINAL_PARK_X / Y); the intake is held IN from the ram to the park and the pollen stay for the TeleOp. THIRD GARDEN SALVO (2026-11-19, user, THIRD_SALVO_ENABLED): before that park the robot drives to the
 *      same launch spot again (LAUNCH_X / LAUNCH_Y; at first it was the grid's BLUE_AUDIENCE spot 2 at (36.3, 47.7)) and launches what it holds into the same cell as the garden and flower salvos; the jostle ends by THIRD_JOSTLE_DEADLINE_SEC; the park is tried after it. Otherwise: the old park (straight from the launch spot; PARK_VIA_POINT can add a point level with it).
 *
 * The launch spot's heading is not snapped: it is the heading that points the launcher's line at the cell from there ({@link TargetLock#aimHeadingRad},
 * with the launcher offset; the far-cell extra is not used in the autos from 2026-11-17, each launch's trim holds its whole allowance), and {@link AimAtCell} takes out what is left before each launch. The straight run from the garden
 * to the launch spot has no intermediate point (assumed clear of the HIVE support; watch the first runs slowly).
 *
 * The final pose is saved for the TeleOp, which starts from it when it is fresh.
 */
@Config
@Autonomous(name = "Auton - Solo", group = "Auto")
public class AutonSolo extends LinearOpMode {

    /** The Driver Station name, for the log and the INIT screen (a subclass gives its own: {@link AutonSoloHatTrick}). */
    protected String autoName() {
        return "Auton - Solo";
    }

    /**
     * False: the Solo auto. True ({@link AutonSoloHatTrick}, 2026-12-08, user): the same up to and including the audience flower's salvo (tip 2), then the HAT TRICK FINISH below instead of the final gather:
     * the seam pickup and the Blue Wall flower, both into the FIRST (preload's) cell from the rear launch spot (tip 3), and the park is tried.
     */
    protected boolean hatTrickFinish() {
        return false;
    }

    /** False: the garden ends with the squaring (GARDEN_SQUARING). True (the Hat Trick): the QUICK GARDEN, a straight push on into the corner (the deeper push) for at most HT_GARDEN_PUSH_SEC instead of the squaring. */
    /**
     * THE GARDEN SLIDE (2026-12-08, user: "we should be sliding along the wall straight on into the garden"; Solo only for now; built, NOT run): instead of the angled pickup (heading 105) and the squaring, the robot
     * lines up at (the side-flush x + GARDEN_SLIDE_PRE_GAP_IN, GARDEN_SLIDE_PRE_Y) at heading 90, the left side to the rear wall and the front short of the garden (the garden starts at about y 47; the front is 9.88 in ahead
     * of the origin), then drives straight along the wall into the corner at GARDEN_SLIDE_POWER, the target GARDEN_SLIDE_INTO_WALL_IN past the side-flush x (a light push that keeps the side on the wall) and
     * GARDEN_SLIDE_OVERSHOOT_IN past the front-flush y, so the leg ends by its time limit GARDEN_SLIDE_SEC pressed in the corner (TIMED OUT is expected, as at the seam). It then waits, intake on, until full or
     * GARDEN_SLIDE_HOLD_MAX_SEC. No squaring follows: the robot is already square on both walls. The Hat Trick keeps its quick garden (it overrides this with false).
     */
    protected boolean slideGarden() {
        return GARDEN_SLIDE;
    }

    public static boolean GARDEN_SLIDE = true;
    public static double GARDEN_SLIDE_PRE_Y = 35.0, GARDEN_SLIDE_PRE_GAP_IN = 0.5, GARDEN_SLIDE_PRE_TOL_IN = 2.5, GARDEN_SLIDE_PRE_HEADING_TOL_DEG = 5.0;
    public static double GARDEN_SLIDE_POWER = 0.5, GARDEN_SLIDE_INTO_WALL_IN = 3.0, GARDEN_SLIDE_OVERSHOOT_IN = 2.0, GARDEN_SLIDE_SEC = 1.3, GARDEN_SLIDE_HOLD_MAX_SEC = 0.0;   // 1.3 and 0 since 2026-12-09 late (user: "we do not need the extra square anymore the first jab get the pollen"; built, not run): the six 12-08 slides reached the corner (y 59+) 0.94 to 1.04 s in, then pressed there to 2.0 s and held 0.5 s more (1.5 s spent in the corner); now 0.3 s of margin past arrival and no hold (it was 2.0 and 0.5)

    protected boolean quickGarden() {
        return false;
    }

    /**
     * THE HAT TRICK (Auton - Solo Hat Trick, 2026-12-08, the user's design; built, NOT run). Blue frame; red is turned 180 deg as everywhere. After Solo's audience flower salvo (8 pollen in the second cell: tip 2, so the first
     * cell is up again; no partner):
     *   SEAM: four pollen lie in a line along the CENTER TILE SEAM (x = 0) from our alliance wall inward (blue: the Blue Wall between the Blue Wall flower at x -23.4 and the loading zone from x 23.9; red: the Red Wall,
     *   turned). The robot goes to (HT_SEAM_X, HT_SEAM_PRE_Y) at heading 90 (the front, the intake mouth, toward the wall; its front edge is then about 6 in short of the line's inner end: four pollen of about 2.8 in
     *   end to end reach about y 59.8), then drives along the seam INTO THE WALL at HT_SEAM_PICKUP_POWER, the target HT_SEAM_OVERSHOOT_IN past the front-flush pose, so the leg ends by its time limit
     *   HT_SEAM_PICKUP_SEC pressed on the wall (TIMED OUT is expected, as at the flowers); the wall is the backstop for any pollen pushed ahead. It then waits at the wall, intake on, until full or HT_SEAM_HOLD_MAX_SEC.
     *   REAR SALVO 1: straight to the rear launch spot (HT_REAR_LAUNCH_X / Y, (-48, 36): the launch grid's rear spot 19; Daryl's (-55.6, 26.2) until the user's change the same day), the arm launch-ready on the way; launch at the first cell.
     *   WALL FLOWER: the Blue Wall flower as in Solo (pre-position, ram, jostle ending by HT_WALL_JOSTLE_DEADLINE_SEC, back-out); back to the rear spot; launch at the first cell (tip 3).
     *   PARK: tried last (the user: very unlikely in time), through the via point (HT_PARK_VIA_X / Y) to Solo's park corner at HT_PARK_HEADING_DEG, as Daryl's and Blaser's Gambit's park.
     * No step is skipped for time: the salvos come before the park.
     */
    public static double HT_SEAM_X = 0.0, HT_SEAM_PRE_Y = 44.0, HT_SEAM_PRE_TOL_IN = 2.5, HT_SEAM_PRE_HEADING_TOL_DEG = 5.0;
    public static double HT_SEAM_PICKUP_POWER = 0.5, HT_SEAM_OVERSHOOT_IN = 2.0, HT_SEAM_PICKUP_SEC = 1.0, HT_SEAM_HOLD_MAX_SEC = 0.5;
    public static double HT_REAR_LAUNCH_X = -48.0, HT_REAR_LAUNCH_Y = 36.0, HT_REAR_AIM_TRIM_DEG = 0.0;   // (-48, 36) from 2026-12-08 (user; it was (-55.6, 26.2), Daryl's and Blaser's Gambit's spot): the launch grid's rear spot 19, 35.3 in from the cell at 139 deg around it, between the 1-D maps' measured points; the three rear-side legs 100 in instead of 133
    public static double HT_WALL_JOSTLE_DEADLINE_SEC = 25.5;
    public static double HT_PARK_VIA_X = -20.0, HT_PARK_VIA_Y = 44.0, HT_PARK_HEADING_DEG = 30.0;
    /** The quick garden's push into the corner (to GARDEN_DEEPER_X / GARDEN_DEEPER_END_Y at GARDEN_DEEPER_POWER): its time limit. It took 0.37 s and 0.84 s (the x stall, since fixed by GARDEN_DEEPER_X) on 2026-11-19/20; the squaring it replaces took about 1.0 s with its approach. */
    public static double HT_GARDEN_PUSH_SEC = 0.5;

    // ---- the path, BLUE frame: x, y in inches, heading in degrees (the start pose comes from the chassis profile) ----
    // The x values are the waypoint marks of 2026-11-02 + 1.0: those were recorded in a pose frame seeded at x = -64.4 (a 72 in field half-width), and the walls are
    // at 71 (start x = -63.4), so the same physical places read 1.0 more. (Odometry only adds displacement to the seed, so shifting every x is exact; y is unchanged.)
    public static double START_Y_IN = 16.0;
    /**
     * The garden is approached at an ANGLE, the front (intake mouth) turned 15 deg toward the rear wall (heading 105 since 2026-11-03, was 130), so the pollen lying along the wall are caught between
     * the angled mouth and the wall instead of being plowed ahead in a line (the straight approach at heading 90 did that, 2026-11-03). At 105 deg the front corners swing out
     * about 9.2 in in x and 11.3 in in y from the origin, so the poses are 11.2 in from the rear wall (the wall-side corner about 2 in off it) and the end is at y 58.5; the
     * pre-position is nearer the Blue Wall (y 46, was 37.1) so the slow leg is short and reaches the pollen (the 2026-11-03 run reached only y 53.8 in 3.1 s).
     * (Red: the same, turned 180 deg.) The pre-position and the end keep the same heading so the robot translates along the wall at that angle.
     */
    public static double GARDEN_PRE_X = -59.8, GARDEN_PRE_Y = 46.0, GARDEN_HEADING_DEG = 105.0;
    public static double GARDEN_END_X = -59.8, GARDEN_END_Y = 58.5;
    /**
     * After the garden the robot squares on the rear wall: it turns to heading 90 (its left side to the wall) SQUARE_GAP_IN off the wall at the end's y, then strafes into the wall
     * (SquareOnWall), then drives forward into the Blue Wall (red: the Red Wall) to square on that too. The pose is not reseeded; the log lines say how far the pose was from the flush heading, x and y.
     */
    public static double SQUARE_GAP_IN = 3.0;
    /**
     * THE GARDEN IN ONE MOVEMENT (2026-11-19, user; the MIDDLE version): ONE leg from the start straight to the END of the garden pickup (GARDEN_END, at the angled heading GARDEN_HEADING_DEG), the last
     * GARDEN_SLOW_ZONE_IN inches limited to GARDEN_SLOW_POWER (12.5 in: four pollen of about 2.8 in end to end plus margin), then the squaring approach and the squaring as before. It replaces the angled
     * pre-position leg and the slow pickup leg (about 1.9 s together on the 2026-11-07 Solo runs). The first idea, the garden of Duo Daryl's first version (one leg to the squaring pose at heading 90), ended 2.9 to
     * 3.5 in off the wall on 2026-11-07: the side squaring was 'stopped by the wall' with the pose still 2.9 in from the flush x (the angled garden's runs ended 0.6 in off), probably pollen pinched between the
     * side and the wall; the angled approach (the mouth turned toward the wall) keeps them in front of the mouth, so this version keeps the angle. In every Solo run since 2026-11-19, the Novi Qualifier's included. False: the pre-position and the pickup as two legs.
     */
    public static boolean GARDEN_ONE_LEG = true;
    /**
     * THE SQUARING AFTER THE GARDEN: ON again since 2026-11-20 with the limit GARDEN_SQUARING_MAX_SEC (it was OFF for one day, 2026-11-19, user: get rid of it; what follows is that day's reasoning). It was the approach to (-61.2, 58.5) at heading 90 and the two wall pushes (side wall about 0.5 s, front wall about 0.5 s): about 1.2 s
     * (0.14 + 1.02 in the 22:34 run). It never reseeded the pose, so what is lost is the robot standing flush for the helper leg, and the time the intake kept running at the wall: the 4th pollen came in
     * about 0.7 s into the squaring in that run, so the stragglers now come in during the helper leg, which keeps the intake ON. True: the squaring as before.
     */
    public static boolean GARDEN_SQUARING = true;   // ON again 2026-11-20 (user: 'just square again', with a shorter limit, GARDEN_SQUARING_MAX_SEC); the push to the wall below is off then (GARDEN_DEEPER_PUSH)
    public static double GARDEN_SQUARING_MAX_SEC = 0.8;   // the side wall and the front wall together (1.0 to 1.35 s before)
    public static boolean GARDEN_DEEPER_PUSH = false;
    /**
     * FLOWER JOSTLE OFF, A TEST (2026-11-19, user): after the ram the robot only PAUSES for FLOWER_PAUSE_SEC (1.5 s), drive at rest, intake on, at both flowers (the audience flower and the wall flower share this).
     * True: the jostle as before (press 1.0 s, one back stroke, push, press). The pause ends early when the robot is full only if FLOWER_PAUSE_ENDS_WHEN_FULL (false: a fixed 1.5 s, so the timing of the test is clean).
     */
    public static boolean FLOWER_JOSTLE_ENABLED = true;   // back ON 2026-11-19 night: the 1.5 s pause test got 1 pollen at the audience flower and 2 at the wall flower (4 each with the jostle)
    public static double FLOWER_PAUSE_SEC = 1.5;
    public static boolean FLOWER_PAUSE_ENDS_WHEN_FULL = false;
    /**
     * KEEP DRIVING DEEPER AFTER THE PICKUP LEG (2026-11-19, user: 'the garden gather is close, we just need to keep driving at the wall 4 more inches deeper'). In the runs without the squaring the garden salvo launched
     * 4, then 3, then 2 pollen, against 4 every time with it; the squaring's front-wall push moved the robot 4.4 in on (y 56.2 to 60.6 in the 22:34 run) with the intake running, and the pickup leg itself ends about 1.7 in
     * short of its target (y 56.8 against 58.5). So after the leg the robot drives GARDEN_DEEPER_IN further along the same line (the target is that far past the end), at GARDEN_DEEPER_POWER, for at most GARDEN_DEEPER_SEC (0.8 s as set; it has been 0.35 s and 0.7 s).
     * At the 105 deg heading the front corner is 11.3 in ahead of the origin in y, so the Blue Wall (y 71) stops the robot at about y 59.7 whatever the target: the push ends against the wall or at the time limit. 0 = no push.
     */
    /**
     * 2026-11-19 night (user: expand the timeout so we make position): in the 23:52 run the push TIMED OUT at 0.40 s with 2.83 in of y left, but the robot was already AT THE BLUE WALL: its y reached 59.7 (red -59.7) at
     * 11.37 s and stayed, which is the front corner (11.3 in ahead of the origin at the 105 deg heading) touching the wall at y 71. No longer timeout could move it. The leg ended 2.6 in short of that, so the push gained
     * about 2.6 in, not 4. So the push now aims at the wall position GARDEN_DEEPER_END_Y (59.7) with a 1.5 in tolerance and a longer limit (GARDEN_DEEPER_SEC 0.8 s), and ends by reaching it (it settles against the wall).
     * GARDEN_DEEPER_IN is not used while GARDEN_DEEPER_END_Y is above 0.
     * 2026-11-20 00:00 run: the push reached the wall (y error 0.27 in) but TIMED OUT at 0.84 s anyway: its x error was 1.70 in (the robot at x -61.5, the target line at -59.8), over the 1.5 in tolerance, and the
     * drive stalls on a sideways error that small (P term 0.06 per in, below the strafe friction). The red run before it also sat at 61.5 to 62.0. So the push's x is GARDEN_DEEPER_X (-61.7, where the robot really is) and
     * only y is left to travel.
     */
    public static double GARDEN_DEEPER_IN = 4.0, GARDEN_DEEPER_END_Y = 59.7, GARDEN_DEEPER_X = -61.7, GARDEN_HEADING_DEEPER_DEG = 105.0, GARDEN_DEEPER_POWER = 0.4, GARDEN_DEEPER_SEC = 0.8;
    public static double GARDEN_SLOW_ZONE_IN = 12.5, GARDEN_SLOW_POWER = 0.5;
    /**
     * The one launch spot for the audience cell, used for BOTH the garden pollen and the flower pollen. Since 2026-11-03 it is on the flower's line (y = FLOWER_AT_Y), 50 in from
     * the audience wall side: 31.6 in from the cell (the launch map minimum is 28.6 in plus 3 in of leeway; x 47.8 would be 29.6), about 25 deg off the cell's axis. It was (63.6, 8.5) at the wall, 6 deg off-axis.
     * Its heading is the computed aim.
     */
    /**
     * ONE launch spot for all three audience-cell salvos (the garden, the flower and the wall flower's: 2026-11-19, user): blue (56, 36), red (-56, -36), the field point 8 in nearer the wall with the flower on it (the
     * audience wall for blue, the rear wall for red) than the grid's measured far-cell spot 18 at (48, 36). HISTORY: the user asked for 4 in nearer 'the rear wall in the -x direction'; that was applied in the BLUE frame
     * (48 -> 44), which for the red robot of the logs is the OTHER way (red -48 -> -44, toward the center, away from the rear wall and its flower), so the user's 'closer to the wall, 4 more inches' became (56, 36) = 8 in
     * the right way from (48, 36). From the grid: a shot works here with 2 to 4 in of margin on every side (speed 1371 on the table of 2026-11-19, 1415 on the table of 2026-12-07 which flags this corner seeded or estimated (tools/launchgrid/spot-audit.cmd), aim residual +3.9 deg; the grid is extrapolated from x 58 on, and the old NO SHOT edge, x 41 and below,
     * is 15 in west); 41.6 in from the cell, 34 deg off its axis (41 deg at x 48), 9.7 in from the robot's pose at the flower pickup (55.3, 26.3). The legs end within LAUNCH_POS_TOL_IN of it.
     */
    public static double LAUNCH_X = 56.0, LAUNCH_Y = 36.0;
    /** Deploy the ramp before the garden salvo (true: only if the launcher is known to work with the ramp down) or right after it, while the robot drives to the flower pre-position (false). */
    public static boolean RAMP_DEPLOY_DURING_LAUNCH = false;
    /**
     * Standing aim corrections for the two salvos from the launch spot, degrees, positive = counterclockwise (the launch lands further left of where it landed), negative = clockwise (further right);
     * the same for either alliance. If a salvo lands LEFT, make its trim negative. 2026-11-03: the garden salvo landed left (the aim step ended +2.2 to +2.3 deg, the robot already pointed to the
     * right of the aim) and the flower salvo went in (+0.9 deg). The AIM log line shows the trim.
     */
    // 2026-11-17 (user): ONE trim per launch. The far-cell extra (TargetLock.FAR_CELL_EXTRA_LEFT_IN) is no longer applied in the autos: at this spot it turned the robot about +5.5 deg,
    // against the -8.0 deg these trims then held. -2.5 is the net of the two, so the launches aim where they did (identical at the spot itself; up to about half a degree different when
    // the leg ends 2.5 in off it, because the extra's angle depended on the distance). The history after the values is of the -8.0.
    /**
     * THE PRELOAD'S FLYWHEEL SPEED FROM THE 2-D LAUNCH GRID (2026-11-19, user: only the speed; the preload's position and angle are not changed). At the start pose the grid said 1394 ticks/s on 2026-11-19 (1422 on the table of 2026-12-07) against the 1-D launch map's
     * 1350 then (the start wall is only EXTRAPOLATED in the grid: the measured spots are 4 in off the wall, and the nearby ones run 1390 to 1410). The aim is still the formula's and the robot does not move. False: the map's speed.
     */
    public static boolean PRELOAD_GRID_SPEED = true;
    /**
     * (2026-12-08, user; built, NOT run) The launch data is the TWO 1-D LAUNCH MAPS ({@link LaunchMaps1D}, as the TeleOp since d8e99f4) instead of the 2-D grid's spots: the launch spots' headings, the aim step
     * (AimAtCell.withMaps1D) and the flywheel speed (Mechanisms.setLaunchMaps1D, from the preload on, with PRELOAD_GRID_SPEED). At the launch spot (56, 36) for the audience cell the maps say 1392 ticks/s and a heading
     * 2.7 deg clockwise of the grid's (the grid's audience data there is the mirror of 2026-12-07, never run; the maps' audience arc point at 35 deg, 38 in, scored on 2026-12-08); at the start pose for the preload
     * (rear cell, 42 in) 1394 ticks/s instead of 1422. The trims stay 0. False: the 2-D grid as at the Novi Qualifier.
     */
    // FALSE since 2026-12-09 late (user: "Autos should be the 2 d map as well. Lets update solo"; built, not run): Solo and Solo Hat Trick aim and set the speed from the retuned 2-D grid
    // (spot-audit: every Solo launch spot is inside a GOOD zone, 0.2 to 10 in from a measured spot). Daryl too (DuoAutos.DARYL_LAUNCH_MAPS_1D); Blaser's Gambit stays on the 1-D maps (DuoAutos.LAUNCH_MAPS_1D).
    public static boolean LAUNCH_MAPS_1D = false;
    public static double GARDEN_AIM_TRIM_DEG = 0.0, FLOWER_AIM_TRIM_DEG = 0.0;   // 0 with the grid aim (the old -2.5 belonged to the formula aim at the old spot); a standing correction on top of the grid's residual, degrees, + = counterclockwise   // 2 deg clockwise from 2026-11-03, 1 more on 2026-11-04 (the launch was still a little left), 1.5 more on 2026-11-07 (the red run's rear-cell salvos landed left), and 1.5 more later that day, then 2 more (-8.0) together with the aim breakaway, which removes the stall that left the robot about 1 deg short of the trimmed aim (the blue runs still landed left; the aim step stops about 1 deg short of the trimmed aim, so the real shift is about 1 deg less than the trim)
    /**
     * After the jostle the robot first backs STRAIGHT out (heading held 0) to FLOWER_AT_X - FLOWER_BACKOFF_IN (x 46.3, ending within BACKOUT_TOL_IN) and only then does the turn move to the launch spot (false, the default).
     * True goes straight to the launch spot turning as it backs: it caught the edge of the ramp on the flower on 2026-11-03 (the turn started at x 53.4, 4 in from the launch spot).
     */
    public static boolean FLOWER_TURN_WHILE_BACKING = false;
    /**
     * The ramp stows during the turn from the flower to the launch spot, as soon as the robot has turned this many degrees from the flower heading (the intake mouth is then facing away
     * from the flower and the robot is already 5 in or more back). The old stow waited for the robot to be 24 in from the flower centre, which the launch spot (18.7 in) never is, so the
     * ramp stowed only after arrival and the auto waited 0.81 s for it (2026-11-03 21:59 run).
     */
    public static double STOW_TURN_DEG = 45.0;
    /** The flower poses are 3 in toward +Y of the marks (21.3 to 24.3, user 2026-11-03: the pollen did not come out), and the pre-position is 5 in farther back (43 to 38) for a run-up. */
    public static double FLOWER_PRE_X = 38.0, FLOWER_PRE_Y = 26.3, FLOWER_HEADING_DEG = 0.0;   // y 21.3 (the marks) +3 then +2 more (2026-11-03)
    public static double FLOWER_AT_X = 55.3, FLOWER_AT_Y = 26.3;
    /**
     * THE ANGLED FLOWER APPROACH (2026-12-09 late, user: "approach the flowers ... with a 5 degree angle so the robot squares on the wall. Our approach vector should still be perpendicular to the
     * wall"; built, NOT run): the flower pre-position and the ram target are turned FLOWER_APPROACH_DEG counterclockwise (blue; red is the same turned 180 deg, so the same corner leads) while
     * their positions stay on the flower's line, so the robot still drives straight in. The right front corner meets the wall first and the push turns the robot square: the ram's turn power
     * is capped at FLOWER_RAM_MAX_TURN so the drive does not hold the angle against the wall (the jostle after it holds its start heading as weakly). Both flowers (the audience flower and the
     * alliance-wall flower, Solo and the Hat Trick); the back-out is at the square heading as before. 0: the square approach as before.
     */
    // 2026-12-11 (user): back to the STRAIGHT-ON approach in all autos: FLOWER_APPROACH_DEG 0 (was 5; the turn cap is then unused). Built, not run.
    public static double FLOWER_APPROACH_DEG = 0.0, FLOWER_RAM_MAX_TURN = 0.15;
    /**
     * TELEOP LOAD CONTROL (2026-12-10, user: "We want the pusher and feed wheel to run like in current teleOp", Solo and the Hat Trick; built, NOT run): the auto sets
     * Mechanisms.setManualLoadControl as TeleOp - Competition does, so the feed wheel runs forward whenever the intake runs IN (the whole auto) and no longer stops for a full track; and it
     * no longer asks for the LAUNCH-READY position (requestLaunchReady at Start, before each launch spot), so the arm stays at HOLD until each salvo, which starts from HOLD as in the TeleOp
     * (LAUNCH_READY_IN_TELEOP false). The pusher checks and calibrations are unchanged. Cost: a salvo from HOLD took 1.0 to 1.17 s (about 400 deg, TeleOp 2026-12-10 00:19) against 0.83 to
     * 0.93 s from launch-ready (about 260 deg, Solo 2026-12-08), about 1 s over four salvos. False: the launch-ready requests and the count-driven wheel as before. Daryl and Blaser's Gambit unchanged.
     */
    public static boolean TELEOP_LOAD_CONTROL = true;
    /**
     * THE GARDEN JAM KICK (2026-12-10, user: a jam at the intake in the 00:46 run held from the garden to the first flower; "do it 0.5 s after the garden gather ... while moving", no trigger,
     * every run; built, NOT run): GARDEN_KICK_AFTER_SEC after the garden slide ends, while the robot already drives the helper leg, the intake runs OUT at full speed (GARDEN_KICK_POWER) for
     * GARDEN_KICK_SEC and then IN again; no time is added. The current before and GARDEN_KICK_CHECK_SEC after are logged (the 00:46 jam read about 1.2 A against about 0.8 A normal).
     * Test with a full load first: it must not lose a pollen. False: no kick. Solo's slide garden only.
     */
    public static boolean GARDEN_KICK = true;
    public static double GARDEN_KICK_AFTER_SEC = 0.5, GARDEN_KICK_SEC = 0.10, GARDEN_KICK_POWER = -1.0, GARDEN_KICK_CHECK_SEC = 0.5;
    /**
     * The flower is RAMMED: the drive's target is FLOWER_RAM_OVERSHOOT_IN past FLOWER_AT_X, so the error stays large and the power stays at FLOWER_RAM_POWER until the robot
     * meets the flower, and the leg ends after FLOWER_RAM_SEC (it never reaches the target: the log says TIMED OUT, which is expected). The normal drive uses 0.05 x the
     * error, so a 12 in leg never passed 0.6.
     */
    public static double FLOWER_RAM_POWER = 0.6, FLOWER_RAM_OVERSHOOT_IN = 12.0, FLOWER_RAM_SEC = 0.6;   // BACK TO 12 on 2026-11-20 (user), after the 00:12 run: with 4 the ram timed out 7.2 in short of its target, 1.9 in short of the usual contact, crooked (heading 172 deg), and the flower gave 0 pollen. The 4 in trial (2026-11-19, user; was 12): with the target only 4 in past the flower the drive's own P term (0.05 per in) eases the power below 0.6 inside the last 12 in and presses at about 0.25 to 0.3 at contact (the robot meets the flower about 1 in short of FLOWER_AT_X), so the approach is slower and the press softer; the same constant is the wall flower's ram   // 0.9 / 0.8 rammed hard on 2026-11-03 and was not enough; the jostle does the work
    /** After the ram the robot jostles (back FLOWER jostle BACK_IN, push, repeat: see Jostle) until it is full, for at most FLOWER_PAUSE_MAX_SEC; then it backs off this far before turning. */
    public static double FLOWER_BACKOFF_IN = 9.0;   // 10 from the old turn at the flower; now the straight back-out before the turn (x 46.3), which ends within BACKOUT_TOL_IN of it
    public static double BACKOUT_TOL_IN = 1.5;
    /**
     * The final gather's wall flower legs (2026-11-05, from the 23:50 and 23:59 logs): the pre-position stalled 1.9 in short of its 1 in tolerance and ran to its 3.07 s timeout both times, and the back-out
     * stalled 1.7 in short of 1.5 in (1.53 s timeout); the P term gives only about 0.1 power that close, which does not move the robot. The pre-position ends in a 12 in ram and the back-out only has to clear
     * the flower, so near is enough.
     */
    public static double WALL_PRE_POS_TOL_IN = 2.5, WALL_PRE_HEADING_TOL_DEG = 4.0, WALL_BACKOUT_TOL_IN = 2.5;
    public static double PARK_X = 51.1, PARK_Y = 54.0, PARK_HEADING_DEG = 180.0;
    /**
     * The park run uses full power and is driven at a target PARK_OVERSHOOT_IN past the park pose (in the +Y direction of travel, blue frame; red is turned 180 deg), because the drive stalls about
     * 1.9 in short of its target (no static friction term) and the 2026-11-03 runs ended 1.86 in short at the timeout. The leg ends when within PARK_POS_TOL_IN of that shifted target, so the robot
     * has pushed through to the park pose by then, or after PARK_TIMEOUT_SEC.
     */
    public static double PARK_MAX_POWER = 1.0, PARK_OVERSHOOT_IN = 2.0, PARK_POS_TOL_IN = 2.5, PARK_HEADING_TOL_DEG = 5.0, PARK_TIMEOUT_SEC = 3.0;
    /**
     * The helper point between the garden and the launch spot, to go around the OUTSIDE of the hive's two support rails (along the row borders 2|3 and 4|5, columns C to D,
     * so y = +-23.7 from x = -23.7 to +23.7; the 2026-11-03 run stopped with its back corner on the rail end at about (-23.7, 23.7)). (36, 40) keeps the robot's
     * footprint at least 8 in from the rail end (controller simulation) and the path 145 in long. Its heading is the launch spot's aim heading.
     */
    public static double HELPER_X = 36.0, HELPER_Y = 40.0;
    /** Drive to a point level with the launch spot (x = PARK_X, y = LAUNCH_Y) before the park run. Off since the launch spot moved onto the flower's line: the run to the park is straight up the field, 15 in clear of the flower. */
    public static boolean PARK_VIA_POINT = false;
    /**
     * FINAL GATHER (2026-11-05, user): after the flower salvo the robot gathers the flower on its OWN alliance wall (the Blue Wall flower for blue, the audience-wall flower's poses turned 90 deg
     * counterclockwise, as the Duo Garden Side did (deleted 2026-12-07); red is turned 180 deg), keeps what it gets for the TeleOp, and parks in the OTHER (hive-side) corner of the loading zone at (FINAL_PARK_X, FINAL_PARK_Y)
     * instead of the old park beside the audience flower. It always runs when enabled (the start-time guard was removed 2026-11-06, user: only the jostle deadline is needed), the jostle there ends at
     * FINAL_JOSTLE_DEADLINE_SEC so the park has its time (about 1.0 s back-out plus 1.5 s park), and the intake is held IN from the ram to the park. Nominal: about 29 s with a full one-cycle jostle.
     */
    public static boolean FINAL_FLOWER_ENABLED = true;
    public static double FINAL_JOSTLE_DEADLINE_SEC = 26.5;
    /** FINAL_PARK_Y 55.1 with FINAL_PARK_X 22 (2026-11-20, user): the front edge (9.88 in ahead of the origin) ends 6 in from the wall and 5.9 in inside the loading zone (it starts at y 59.1). It was 53.1 from 2026-11-07 (8 in from the wall, 3.9 in inside the zone) and 60 before that (1.1 in from the wall). */
    public static double FINAL_PARK_X = 22.0, FINAL_PARK_Y = 55.1, FINAL_PARK_HEADING_DEG = 90.0, FINAL_PARK_OVERSHOOT_IN = 0.0;
    /** The helper point outside the support rails for the trip back across, and the heading it is taken at (along the leg, toward -X). Nudge of the wall flower poses (blue frame, before the alliance turn). */
    public static double FINAL_HELPER_HEADING_DEG = 180.0;
    public static double FINAL_FLOWER_DX_IN = 2.9, FINAL_FLOWER_DY_IN = 0.0;   // 2.9 since 2026-12-11 later (user: straight-on approach; the flower centre -23.4, Daryl's line D2_WALL_FLOWER_X -23.4 now; built, not run). DX 0.0 until 2026-12-11 (user; built, not run): the line x -26.3 left the intake about 3 in off the flower's centre (-23.4; the 12-10 runs touched at -26.0 to -27.1); +3.8 puts it on Daryl's centred line -22.5 (D2_WALL_FLOWER_X)
    /**
     * The FULL GUARD on both flower gathers (user, 2026-12-11, from Daryl and Supremo; built, not run): every auto runs the intake IN the whole time (setIntakeAlwaysOn) and, with
     * TELEOP_LOAD_CONTROL, the feed wheel forward with it, so a full robot at a flower keeps pulling a fifth pollen against the stack (Supremo's 23:50 jam). DuoKit.FullGuard with
     * DuoAutos.S_GUARD_TRIP_SEC / S_GUARD_RELEASE_SEC: armed on a not-full reading, after 0.3 s of full the intake runs OUT and the feed wheel stands still, after 1.0 s of not full it
     * lets go. The audience flower: from the ram to the arrival at launch spot 2, released before the flower salvo. The final gather's wall flower: from the ram to the third launch
     * spot (released before the third salvo), or to the end of the park without the third salvo. The Hat Trick's own gathers do not have it.
     */
    public static boolean S2_FULL_GUARD = true;
    /*
     * THE DARYL LESSONS IN SOLO (user, 2026-12-11; specs/auto-harmonization.md items 1 to 19; built, not run). One switch per item; false (or NaN, or "") puts that piece back as it was.
     * The values follow Daryl's (DuoAutos.D2_* / D_*) unless named here. The shared helpers come from DuoKit (the ready move, the slide, the beam count); the kit's static options
     * (aim window, accept on arrival, early release, launch maps) are set by this auto at INIT every run.
     */
    /** Item 1: the pusher check after each salvo (false = off, as Daryl: the encoder re-home brings the arm back; the 02:41 Daryl checks parked the arm 33 to 170 deg off). */
    public static boolean S2_PUSHER_CHECK = false;
    /** Item 2: the flywheel starts before the CONFIG lines are written (they take 0.13 to 0.21 s). */
    public static boolean S2_SPIN_BEFORE_CONFIG = true;
    /** Item 3: the preload's arm to launch-ready 141 deg at Start with the fast move (the old approach if refused); with TELEOP_LOAD_CONTROL the preload otherwise turned the whole sweep from HOLD. */
    public static boolean S2_PRELOAD_ARM_AT_START = true;
    /** Item 4: the preload launches once the wheel is within this many ticks/s (NaN = the normal band). */
    public static double S2_PRELOAD_SPEED_WITHIN = 15.0;
    /** Item 15: the feed wheel still while the preload's arm waits at the ready angle (free again when the salvo begins). */
    public static boolean S2_PRELOAD_FEED_WHEEL_STILL = true;
    /** Item 16: the preload's load assumed, not counted ("" = the sensors' count). */
    public static String S2_PRELOAD_ASSUMED_LOAD = "PPPP";
    /** Item 5: the arm stays at HOLD while intaking and moves to the four-pollen ready (DuoAutos.D2_POLLEN_READY_DEG, 110) as late as the predicted arrival at each launch spot allows (DuoAutos.D2_READY_*). */
    public static boolean S2_LATE_READY = true;
    /** Items 6 and 17: each launch step ends once the last element is out, this many degrees past its predicted exit (a last nectar also waits until CS4 no longer sees it); NaN = the whole salvo. */
    public static double S2_RELEASE_MARGIN_DEG = 15.0;
    /** Item 7: the aim's aligned window (NaN = AimAtCell.ALIGNED_DEG) and accepting an aim already inside it on arrival. */
    public static double S2_AIM_ALIGNED_DEG = 1.3;
    public static boolean S2_AIM_ACCEPT_ON_ARRIVAL = true;
    /** Item 8: no ramp-stow wait before the flower, third and Hat Trick wall flower salvos (the ramp does not block a shot); the ramp-deploy waits and the final stow stay. */
    public static boolean S2_NO_STOW_WAIT = true;
    /** Item 9: the garden slide ends once the robot is still in the corner (DuoAutos.D2_SLIDE_*), not at its fixed GARDEN_SLIDE_SEC. */
    public static boolean S2_SLIDE_UNTIL_STILL = true;
    /** Item 10: the flower back-outs end the moment they are within DuoAutos.D2_BACKOUT_PASS_TOL_IN (2.5 in), no settle. */
    public static boolean S2_BACKOUT_PASS = true;
    /** Item 11: the helper and the final helper end the moment they are within DuoAutos.D2_PASS_TOL_IN (4.0 in), no settle. */
    public static boolean S2_HELPER_PASS = true;
    /** Item 12: the flower pre-positions at the wall tolerances (2.5 in / 4 deg) with this settle (NaN = the old legs): the ram that follows corrects the rest. */
    public static double S2_PRE_SETTLE_SEC = 0.0;
    /** Item 18: both flower jostles end once the beam has counted DuoAutos.D2_WALL_FOUR in with none for D2_WALL_FOUR_QUIET_SEC; short of that when the jostle is done, the robot presses on up to D2_WALL_EXTRA_PRESS_SEC (not past the flower's deadline). */
    public static boolean S2_LEAVE_ON_FOUR = true;
    /** Item 19: the ready move after each flower waits while a pollen the beam saw enter is not on the track yet (unless full), at most S2_READY_WAIT_MAX_SEC. */
    public static boolean S2_READY_WAITS = true;
    public static double S2_READY_WAIT_MAX_SEC = 0.5;
    /**
     * THIRD GARDEN SALVO (2026-11-19, user: one near salvo (the preload), then THREE garden salvos): after the wall flower the robot launches what it holds into the SAME cell as the garden and flower salvos
     * (blue: the audience cell), and THEN tries to park in the hive-side corner whether or not there is time left (the auto simply ends at 30 s). The launch spot is the 2-D launch grid's measured spot 2 of
     * BLUE_AUDIENCE, (since 2026-11-19, user: the same spot as the garden and flower salvos, LAUNCH_X / LAUNCH_Y; it was the grid's BLUE_AUDIENCE spot 2 at (36.3, 47.7), 62.6 in from the wall flower's back-out (-26.3, 46.3)); the run from there to (44, 36) is about 21 in. Earlier text: a straight run along y about 47, clear of the hive, and
     * 11.6 in from the park pose (spot 3, 11 in nearer the hive, is NO SHOT). Red is the same turned 180 deg. The jostle ends at THIRD_JOSTLE_DEADLINE_SEC so the back-out, the run (about 2 s), the aim and the
     * salvo (1.4 s) end near 29 s; the park after it is likely cut by the end of the auto. False: no third salvo, the park as before (and the jostle ends at FINAL_JOSTLE_DEADLINE_SEC).
     */
    public static boolean THIRD_SALVO_ENABLED = true;
    public static double THIRD_LAUNCH_X = LAUNCH_X, THIRD_LAUNCH_Y = LAUNCH_Y, THIRD_JOSTLE_DEADLINE_SEC = 24.0, THIRD_AIM_TRIM_DEG = 0.0;

    // ---- timing ----
    /** At the flower: pause until the robot holds 4 elements, but no longer than this. */
    public static double FLOWER_PAUSE_MAX_SEC = 9.0;   // the jostle's own time limit; it is really bounded by JOSTLE_DEADLINE_SEC. It no longer stops early at 3 held: all 4 matter more (2026-11-04)
    /**
     * The jostle ends at this many seconds into the auto at the latest, whether or not the robot is full, so the back-out, the launch spot, the salvo and the park (about 5 s in the 2026-11-03 runs) still fit in
     * the 30 s with 2 s to spare. The robot gathers from the flower until it is full or this time, then moves on to the launch.
     */
    public static double JOSTLE_DEADLINE_SEC = 23.0;
    /** Each drive leg's hard cap is max(TIMEOUT_MIN_SEC, TIMEOUT_BASE_SEC + distance / TIMEOUT_IN_PER_S) + TIMEOUT_TURN_EXTRA_SEC for a turn of over 120 deg, never more than TIMEOUT_MAX_SEC. */
    public static double TIMEOUT_BASE_SEC = 1.0, TIMEOUT_IN_PER_S = 22.0, TIMEOUT_MIN_SEC = 1.5, TIMEOUT_TURN_EXTRA_SEC = 0.5, TIMEOUT_MAX_SEC = 8.0;
    /** Pass-through points (the garden, the helper, the park via point) only need to get near: a leg ends within this position and heading. The launch spots and the flower keep the tight DriveToPose tolerance. */
    public static double COARSE_POS_IN = 3.0, COARSE_HEADING_DEG = 10.0;
    /**
     * The garden pickup leg (along the rear wall, intake on) is driven slowly so the pollen get in: this is the most power any axis may use (the normal limit is 0.6;
     * speed is about 60 in/s per unit of power, so 0.25 is about 15 in/s, a 23 in leg in about 2 s). Raise it if the pickup is fine slower than needed, lower it if pollen are missed.
     */
    /**
     * The cross-field legs (the helper leg and the one after it, 100 and 42 in) use this power limit instead of 0.6 (the leg's hard cap speed scales with it). 0.6 took 2.9 s for the
     * 101 in leg on 2026-11-03.
     */
    public static double CROSS_FIELD_MAX_POWER = 1.0;   // 0.85 until 2026-11-05 (3.01 s for the helper leg); the dashes run at 0.85 without trouble and this leg is outside the support rails
    /**
     * Every other leg (garden and flower pre-positions, the square approach, the back-outs, the launch spot after the flower) runs at this power limit instead of the drive's 0.6 (2026-11-05, to gain time;
     * the hard cap's speed scales with it). Only a leg longer than about 1/kP times this (17 in at 0.85) ever reaches it. 0.6 restores the old speed.
     */
    public static double LEG_MAX_POWER = 0.85;
    /** Pass-through legs (the garden pre-position, the square approach, the helper legs) end the moment they are within the coarse tolerance instead of waiting the drive's 0.20 s settle; the next leg takes over at speed. */
    public static double PASS_SETTLE_SEC = 0.0;
    /** The launch spots only need to be near (the aim step turns onto the cell): a leg ends within this position and heading; the tight 1 in / 2 deg tolerance ran two legs to their timeout each time. */
    public static double LAUNCH_POS_TOL_IN = 3.0, LAUNCH_HEADING_TOL_DEG = 12.0;   // 3 in and 12 deg (2026-11-19: 6 in and 12 deg for a while, user: the flywheel speed and the aim come from the grid at the pose the robot is really at, so the spot need not be exact; back to 3 in when the spot moved to (44, 36), 4 in from the red region on the west side, which every launch leg arrives from; the spot is now (56, 36), 15 in from that region; it was 2.5 in and 6 deg before, and the 22:34 run's leg to launch spot 1 timed out 2.7 in off)
    public static double GARDEN_PICKUP_MAX_POWER = 0.35;   // 0.25 moved only about 5.6 in/s on 2026-11-03 and missed the pollen
    /** The leg's hard cap is worked out with a speed of this many in/s per unit of power (a little under the real speed, so it only launches when the robot is stuck). */
    public static double SLOW_IN_PER_S_PER_POWER = 40.0;

    private static Pose2d pose(double x, double y, double headingDeg) {
        return new Pose2d(x, y, Math.toRadians(headingDeg));
    }

    /** The blue-frame pose as this alliance sees it: red is the blue pose turned 180 deg about the field center. */
    /** A blue-frame pose turned 90 deg counterclockwise about the field center (the audience-wall flower's poses become the Blue Wall flower's). */
    private static Pose2d rotate90(Pose2d p) {
        return new Pose2d(-p.position.y, p.position.x, p.heading.toDouble() + Math.PI / 2.0);
    }

    /** Adds the Dashboard nudge to a blue-frame wall flower pose. */
    private static Pose2d wallNudge(Pose2d p) {
        return new Pose2d(p.position.x + FINAL_FLOWER_DX_IN, p.position.y + FINAL_FLOWER_DY_IN, p.heading.toDouble());
    }

    private static Pose2d forAlliance(Pose2d p, boolean blue) {
        return blue ? p : new Pose2d(-p.position.x, -p.position.y, p.heading.toDouble() + Math.PI);
    }

    private Action note(String message) {
        return new InstantAction(() -> {
            telemetry.log().add(message);
            RunLog.event("AUTO " + message);
        });
    }

    /** Seconds since Start, and the finished steps as "label: seconds", for the timing lines and the summary in the log. */
    private final ElapsedTime autoClock = new ElapsedTime();
    private final List<String> timings = new ArrayList<>();

    /** Runs the action and logs how long it took, and when it ended, once it finishes (an "AUTO TIMING" line, one per step). */
    private Action timed(String label, Action inner) {
        return new Action() {
            private boolean started = false;
            private double begin;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    begin = autoClock.seconds();
                }
                boolean more = inner.run(packet);
                if (!more) {
                    double now = autoClock.seconds();
                    RunLog.event(String.format(Locale.US, "AUTO TIMING %-30s %5.2f s   (%5.2f to %5.2f s into the auto)", label, now - begin, begin, now));
                    timings.add(String.format(Locale.US, "%s %.2f", label, now - begin));
                }
                return more;
            }
        };
    }

    /** A drive leg that must settle (the launch spots, the flower): the tight DriveToPose tolerance. */
    private Action leg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, legDrive(drive, target));
    }

    /** A drive at LEG_MAX_POWER whose hard cap's speed scales with the power. */
    private DriveToPose legDrive(MecanumDrive drive, Pose2d target) {
        return new DriveToPose(drive, target).withMaxOutput(LEG_MAX_POWER)
                .withDistanceTimeout(TIMEOUT_BASE_SEC, TIMEOUT_IN_PER_S * LEG_MAX_POWER / 0.6, TIMEOUT_MIN_SEC, TIMEOUT_TURN_EXTRA_SEC, TIMEOUT_MAX_SEC);
    }

    /** A fast pass-through leg (the cross-field move): the power is capped at maxPower and the hard cap's speed scales with it. */
    private Action crossLeg(String label, MecanumDrive drive, Pose2d target, double maxPower, boolean pass) {
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(maxPower).withDistanceTimeout(TIMEOUT_BASE_SEC, TIMEOUT_IN_PER_S * maxPower / 0.6, TIMEOUT_MIN_SEC, TIMEOUT_TURN_EXTRA_SEC, TIMEOUT_MAX_SEC);
        d.withTolerance(pass ? COARSE_POS_IN : LAUNCH_POS_TOL_IN, pass ? COARSE_HEADING_DEG : LAUNCH_HEADING_TOL_DEG);
        if (pass) d.withSettle(PASS_SETTLE_SEC);
        return timed("drive: " + label, d);
    }

    /** A launch-spot leg: near is enough (LAUNCH_POS_TOL_IN, LAUNCH_HEADING_TOL_DEG). */
    private Action launchLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, legDrive(drive, target).withTolerance(LAUNCH_POS_TOL_IN, LAUNCH_HEADING_TOL_DEG));
    }

    /** A pass-through leg: ends as soon as the robot is near. */
    private Action passLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, legDrive(drive, target).withTolerance(COARSE_POS_IN, COARSE_HEADING_DEG).withSettle(PASS_SETTLE_SEC));
    }

    /** The shared kit of the duo autos (2026-12-11, the Daryl lessons): its ready move, slide and beam count. Its clock is reset with this auto's at Start. */
    private DuoKit kit;

    /** A helper point (S2_HELPER_PASS): done the moment it is within DuoAutos.D2_PASS_TOL_IN, no settle; else the old pass. */
    private Action helperLeg(String label, MecanumDrive drive, Pose2d target) {
        if (!S2_HELPER_PASS) return crossLeg(label, drive, target, CROSS_FIELD_MAX_POWER, true);
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(CROSS_FIELD_MAX_POWER).withDistanceTimeout(TIMEOUT_BASE_SEC, TIMEOUT_IN_PER_S * CROSS_FIELD_MAX_POWER / 0.6, TIMEOUT_MIN_SEC, TIMEOUT_TURN_EXTRA_SEC, TIMEOUT_MAX_SEC);
        d.withTolerance(DuoAutos.D2_PASS_TOL_IN, COARSE_HEADING_DEG).withSettle(0.0);
        return timed("drive: " + label + " (not stopping)", d);
    }

    /** A flower back-out (S2_BACKOUT_PASS): done the moment it is within DuoAutos.D2_BACKOUT_PASS_TOL_IN, no settle; else the old back-out at tolIn. */
    private Action flowerBackOut(String label, MecanumDrive drive, Pose2d target, double tolIn) {
        if (!S2_BACKOUT_PASS) return backOutLeg(label, drive, target, tolIn);
        return timed("drive: " + label + " (not stopping)", legDrive(drive, target).withTolerance(DuoAutos.D2_BACKOUT_PASS_TOL_IN, COARSE_HEADING_DEG).withSettle(0.0));
    }

    /** A flower pre-position (S2_PRE_SETTLE_SEC a number): the wall tolerances with that settle; else {@code old}. */
    private Action flowerPreLeg(String label, MecanumDrive drive, Pose2d target, Action old) {
        if (Double.isNaN(S2_PRE_SETTLE_SEC)) return old;
        return timed("drive: " + label, legDrive(drive, target).withTolerance(WALL_PRE_POS_TOL_IN, WALL_PRE_HEADING_TOL_DEG).withSettle(S2_PRE_SETTLE_SEC));
    }

    /** A launch-spot leg with the late ready move (S2_LATE_READY): the arm to the four-pollen ready as late as the predicted arrival allows; gather not null: the move waits for a pollen on its way in (S2_READY_WAITS). */
    private Action lateReady(Action leg, MecanumDrive drive, Mechanisms mechanisms, Pose2d spot, DuoKit.BeamGather gather) {
        if (!S2_LATE_READY) return leg;
        return kit.readyWhenClose(leg, drive, mechanisms, spot, DuoAutos.D2_READY_AIM_SEC, DuoAutos.D2_READY_MOVE_SEC, DuoAutos.D2_READY_BUFFER_SEC, DuoAutos.D2_POLLEN_READY_DEG,
                S2_READY_WAITS ? gather : null, S2_READY_WAIT_MAX_SEC);
    }

    /** The ramp-stow wait before a salvo: nothing with S2_NO_STOW_WAIT (it stows during the aim and the salvo). */
    private Action stowWaitBeforeSalvo(Mechanisms mechanisms) {
        return S2_NO_STOW_WAIT ? new InstantAction(() -> { }) : timed("ramp stow (wait)", rampTo(mechanisms, false));
    }

    /**
     * What the robot does at a flower after the ram: the JOSTLE (FLOWER_JOSTLE_ENABLED) or, for the test of 2026-11-19, just a PAUSE of FLOWER_PAUSE_SEC with the drive at rest and the intake on (no back strokes, no push).
     * The pause also ends at the auto's deadline for that flower, and when the robot is full if FLOWER_PAUSE_ENDS_WHEN_FULL.
     */
    private Action flowerHold(String label, MecanumDrive drive, Mechanisms mechanisms, double deadlineSec) {
        return flowerHold(label, drive, mechanisms, deadlineSec, null);
    }

    /** gather not null with S2_LEAVE_ON_FOUR: the jostle ends once the beam has counted four in, then presses on up to D2_WALL_EXTRA_PRESS_SEC if short (never past deadlineSec). */
    private Action flowerHold(String label, MecanumDrive drive, Mechanisms mechanisms, double deadlineSec, DuoKit.BeamGather gather) {
        if (FLOWER_JOSTLE_ENABLED && gather != null && S2_LEAVE_ON_FOUR) {
            Action press = kit.pressUntilFourIn("GATHER " + label + " extra press", drive, gather, DuoAutos.D2_WALL_FOUR, DuoAutos.D2_WALL_FOUR_QUIET_SEC, DuoAutos.D2_WALL_EXTRA_PRESS_SEC);
            return new SequentialAction(
                    timed(label, new Jostle(drive, kit.doneOrFourIn(jostleDone(mechanisms, deadlineSec), gather, DuoAutos.D2_WALL_FOUR, DuoAutos.D2_WALL_FOUR_QUIET_SEC),
                            () -> mechanisms.counter == null ? 0 : mechanisms.counter.count(), FLOWER_PAUSE_MAX_SEC)),
                    timed(label + " extra press", choose(() -> {
                        boolean late = autoClock.seconds() >= deadlineSec;
                        if (late) RunLog.event(String.format(Locale.US, "GATHER %s: no extra press, the deadline (%.1f s) has passed", label, deadlineSec));
                        return !late;
                    }, press, new InstantAction(() -> { }))));
        }
        if (FLOWER_JOSTLE_ENABLED) {
            return timed(label, new Jostle(drive, jostleDone(mechanisms, deadlineSec), () -> mechanisms.counter == null ? 0 : mechanisms.counter.count(), FLOWER_PAUSE_MAX_SEC));
        }
        return timed(label.replace("jostle", "pause (jostle OFF)"), new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                    RunLog.event(String.format(Locale.US, "AUTO FLOWER PAUSE (jostle OFF): %.2f s at the flower with the drive at rest, %d held, %.2f s into the auto", FLOWER_PAUSE_SEC, mechanisms.getHeldCount(), autoClock.seconds()));
                }
                String why = null;
                if (timer.seconds() >= FLOWER_PAUSE_SEC) why = "the pause time is over";
                else if (FLOWER_PAUSE_ENDS_WHEN_FULL && mechanisms.isFull()) why = "the robot is full";
                else if (autoClock.seconds() >= deadlineSec) why = "the auto's deadline for this flower";
                if (why != null) {
                    RunLog.event(String.format(Locale.US, "AUTO FLOWER PAUSE ended after %.2f s (%s), %d held", timer.seconds(), why, mechanisms.getHeldCount()));
                    return false;
                }
                return true;
            }
        });
    }

    /** The push deeper into the garden corner after the pickup leg (GARDEN_DEEPER_IN), intake still ON; nothing when it is 0. */
    private Action gardenDeeper(MecanumDrive drive, Pose2d target) {
        if (!GARDEN_DEEPER_PUSH || (GARDEN_DEEPER_IN <= 0.0 && GARDEN_DEEPER_END_Y <= 0.0)) return new InstantAction(() -> { });
        return timed("drive: garden deeper (to the wall, y " + GARDEN_DEEPER_END_Y + ")", new DriveToPose(drive, target).withMaxOutput(GARDEN_DEEPER_POWER).withTolerance(1.5, 10.0).withTimeout(GARDEN_DEEPER_SEC));
    }

    /** The squaring after the garden: the approach to the wall squaring pose, then the side wall and the front wall (SquareOnWall). Nothing when GARDEN_SQUARING is false. With quickGarden() (the Hat Trick): the push on into the corner instead, at most HT_GARDEN_PUSH_SEC. */
    private Action squaring(MecanumDrive drive, Pose2d squarePre, double headingRad, double flushX, double flushY, Pose2d deeper) {
        if (quickGarden()) {
            return timed("drive: quick garden push (to the wall, y " + GARDEN_DEEPER_END_Y + ")", new DriveToPose(drive, deeper).withMaxOutput(GARDEN_DEEPER_POWER).withTolerance(1.5, 10.0).withTimeout(HT_GARDEN_PUSH_SEC));
        }
        if (!GARDEN_SQUARING) return new InstantAction(() -> RunLog.event("AUTO garden squaring is OFF (GARDEN_SQUARING false): the helper leg starts from the end of the pickup"));
        return new SequentialAction(
                note("Square on the wall"),
                passLeg("square approach", drive, squarePre),
                timed("square on the wall", new SquareOnWall(drive, headingRad, flushX, flushY).withTotalLimit(GARDEN_SQUARING_MAX_SEC)));
    }

    /** The garden in one movement: one leg to the end of the pickup, the last GARDEN_SLOW_ZONE_IN inches at GARDEN_SLOW_POWER. */
    private Action gardenLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, legDrive(drive, target).withTolerance(COARSE_POS_IN, COARSE_HEADING_DEG).withSlowZone(GARDEN_SLOW_ZONE_IN, GARDEN_SLOW_POWER).withSettle(PASS_SETTLE_SEC));
    }

    /** A straight back-out: the leg ends within BACKOUT_TOL_IN of the target (a pass-through leg ended 3 in away, which is not far enough from the flower). */
    private Action backOutLeg(String label, MecanumDrive drive, Pose2d target) {
        return backOutLeg(label, drive, target, BACKOUT_TOL_IN);
    }

    private Action backOutLeg(String label, MecanumDrive drive, Pose2d target, double tolIn) {
        return timed("drive: " + label, legDrive(drive, target).withTolerance(tolIn, COARSE_HEADING_DEG));
    }

    /** Runs {@code inner} (a drive) and commands the ramp to stow as soon as the robot has turned STOW_TURN_DEG from flowerHeadingRad (once). */
    private Action stowWhenTurned(Action inner, MecanumDrive drive, Mechanisms mechanisms, double flowerHeadingRad) {
        return new Action() {
            private boolean stowed = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = inner.run(packet);
                if (!stowed) {
                    Pose2d p = drive.getPose();
                    double turnedDeg = Math.toDegrees(Math.abs(Rotation2d.normalize(p.heading.toDouble() - flowerHeadingRad)));
                    if (turnedDeg >= STOW_TURN_DEG) {
                        stowed = true;
                        mechanisms.requestStowNow();
                        RunLog.event(String.format(Locale.US, "AUTO ramp stow during the turn: %.0f deg from the flower heading, pose (%.1f, %.1f)", turnedDeg, p.position.x, p.position.y));
                    }
                }
                return running;
            }
        };
    }

    /** The park run: full power, a tolerance wide enough to end once through the stall, a generous time limit. */
    private Action parkLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(PARK_MAX_POWER).withTolerance(PARK_POS_TOL_IN, PARK_HEADING_TOL_DEG).withTimeout(PARK_TIMEOUT_SEC));
    }

    /** Drives hard at a target beyond an obstacle for a fixed time (the flower ram). */
    /** The launch-ready request before a salvo: nothing with TELEOP_LOAD_CONTROL (the arm stays at HOLD until the salvo, as in the TeleOp). */
    private Action launchReady(Mechanisms mechanisms) {
        return new InstantAction(() -> { if (!TELEOP_LOAD_CONTROL) mechanisms.requestLaunchReady(); });
    }

    /** The flower ram (both flowers): ramLeg at FLOWER_RAM_POWER for FLOWER_RAM_SEC with the turn capped at FLOWER_RAM_MAX_TURN while the approach is angled, so the wall can square the robot. */
    private Action flowerRamLeg(String label, MecanumDrive drive, Pose2d target) {
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(FLOWER_RAM_POWER).withTolerance(0.5, 5.0).withTimeout(FLOWER_RAM_SEC);
        if (FLOWER_APPROACH_DEG != 0.0) d.withMaxTurn(FLOWER_RAM_MAX_TURN);
        return timed("drive: " + label + (FLOWER_APPROACH_DEG != 0.0 ? String.format(Locale.US, " (angled %+.0f deg, turn capped %.2f)", FLOWER_APPROACH_DEG, FLOWER_RAM_MAX_TURN) : ""), d);
    }

    private Action ramLeg(String label, MecanumDrive drive, Pose2d target, double power, double seconds) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(power).withTolerance(0.5, 5.0).withTimeout(seconds));
    }

    /** A slow pass-through leg (the garden pickup): the power is capped, and the hard cap uses the slower speed. */
    private Action slowLeg(String label, MecanumDrive drive, Pose2d target, double maxPower) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(maxPower).withTolerance(COARSE_POS_IN, COARSE_HEADING_DEG)
                .withDistanceTimeout(TIMEOUT_BASE_SEC, SLOW_IN_PER_S_PER_POWER * maxPower, TIMEOUT_MIN_SEC, TIMEOUT_TURN_EXTRA_SEC, TIMEOUT_MAX_SEC));
    }

    /** Commands the ramp only if it is not already heading there (a repeated command restarts its travel timer), then waits until it has settled. */
    private Action rampTo(Mechanisms mechanisms, boolean deployed) {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (mechanisms.ramp == null || !mechanisms.ramp.isConfigured()) return false;
                if (!started) {
                    started = true;
                    if (mechanisms.ramp.isDeployedTarget() != deployed) {
                        if (deployed) mechanisms.requestDeploy();
                        else mechanisms.requestStowNow();
                    }
                }
                return !mechanisms.ramp.isSettled();
            }
        };
    }

    /** Decides once, when it first runs, which of two actions to run. */
    private Action choose(java.util.function.BooleanSupplier condition, Action ifTrue, Action ifFalse) {
        return new Action() {
            private Action chosen = null;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (chosen == null) chosen = condition.getAsBoolean() ? ifTrue : ifFalse;
                return chosen.run(packet);
            }
        };
    }

    /** Aim at the cell with the lock, launch one salvo, and finish when it is done. */
    private Action launch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label) {
        return launch(drive, mechanisms, cell, blue, label, 0.0);
    }

    /** The jostle is done when the robot is full or JOSTLE_DEADLINE_SEC into the auto has passed (logged once). */
    private java.util.function.BooleanSupplier jostleDone(Mechanisms mechanisms) {
        return jostleDone(mechanisms, JOSTLE_DEADLINE_SEC);
    }

    private java.util.function.BooleanSupplier jostleDone(Mechanisms mechanisms, double deadlineSec) {
        return new java.util.function.BooleanSupplier() {
            private boolean logged = false;

            @Override
            public boolean getAsBoolean() {
                if (mechanisms.isFull()) return true;
                if (autoClock.seconds() >= deadlineSec) {
                    if (!logged) {
                        logged = true;
                        RunLog.event(String.format(Locale.US, "AUTO jostle deadline (%.1f s) reached at %.2f s into the auto: moving on with %d held", deadlineSec, autoClock.seconds(),
                                mechanisms.getHeldCount()));
                    }
                    return true;
                }
                return false;
            }
        };
    }

    /** Aim at the cell and launch one salvo, ALWAYS (the user, 2026-11-06: whatever the element counter says; a counter that under-reads must never throw a salvo away). */
    private Action launch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg) {
        return launch(drive, mechanisms, cell, blue, label, trimDeg, false);
    }

    /** grid: aim as the TeleOp's lock does with the 2-D launch grid (the bearing plus the grid's residual at this pose), else the formula aim. */
    private Action launch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg, boolean grid) {
        AimAtCell aim = DuoKit.withAimOptions(new AimAtCell(drive, cell, blue, trimDeg, 0.0));   // S2_AIM_* (set into the kit at INIT; 2026-12-11)
        if (grid && LAUNCH_MAPS_1D) aim.withMaps1D();
        else if (grid) aim.withGrid();
        return new SequentialAction(
                note("Aim and launch: " + label),
                timed("aim: " + label, aim),   // 0.0: no far-cell extra in the autos (2026-11-17), the trim is the whole allowance
                timed("launch (wait + salvo): " + label, DuoKit.launchStep(mechanisms)));   // S2_RELEASE_MARGIN_DEG: ends once the last element is out (2026-12-11)
    }

    /** The launch data for a cell and a spot: the two 1-D maps while LAUNCH_MAPS_1D, else the 2-D grid. */
    private static LaunchGridMap.Result launchData(HiveTarget cell, double x, double y, boolean blue) {
        return LAUNCH_MAPS_1D ? LaunchMaps1D.lookup(cell, x, y, blue) : LaunchGridMap.lookup(cell, x, y);
    }

    /** Waits until the robot holds 4 elements, or maxSec passes. */
    private Action waitUntilFull(Mechanisms mechanisms, double maxSec) {
        return waitUntilFull("flower pause", mechanisms, maxSec);
    }

    private Action waitUntilFull(String label, Mechanisms mechanisms, double maxSec) {
        return timed(label, new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                }
                boolean done = mechanisms.isFull() || timer.seconds() >= maxSec;
                if (done) {
                    RunLog.event(String.format(Locale.US, "AUTO %s over after %.2f s, robot %s", label, timer.seconds(), mechanisms.isFull() ? "full" : "NOT full"));
                }
                return !done;
            }
        });
    }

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
        double startX = -(FieldGeometry.HALF_IN - profile.originFromBackIn);   // back against the rear wall (blue frame)

        boolean blue = true, seededBlue = true;
        Pose2d start = forAlliance(pose(startX, START_Y_IN, 0.0), blue);
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        PinpointLocalizer loc = (PinpointLocalizer) drive.localizer;
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);
        mechanisms.setLaunchMaps1D(LAUNCH_MAPS_1D, autoName() + ", LAUNCH_MAPS_1D");   // the grid's answers (switched on at Start) come from the 1-D maps
        floorMapper = FloorMapper.tryCreate(hardwareMap, profile);   // starts the camera on its own thread; null without one

        PinpointInitWatch initWatch = new PinpointInitWatch(loc, autoName());   // 2026-12-10: a move or a gyro creep in INIT recalibrates the Pinpoint (not run)
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_right) blue = true;
            if (gamepad1.dpad_left) blue = false;
            if (blue != seededBlue) {
                seededBlue = blue;
                start = forAlliance(pose(startX, START_Y_IN, 0.0), blue);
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
            telemetry.addLine(autoName() + ". Back against the " + (blue ? "REAR" : "AUDIENCE") + " wall at y " + (blue ? "+" : "-") + START_Y_IN + ". Keep still.");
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
            telemetry.addLine(poseOk ? "Pose OK." : "WARNING: Pinpoint pose does not match the start pose. Do NOT start; restart the opmode.");
            telemetry.addLine("Gamepad 1: D-pad right = BLUE, D-pad left = RED, then press Start on the Driver Station.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started(!S2_SPIN_BEFORE_CONFIG);   // S2_SPIN_BEFORE_CONFIG: the CONFIG lines after the flywheel's first loop (below)
        autoClock.reset();
        kit = new DuoKit(telemetry);
        kit.autoClock.reset();
        if (floorMapper != null) floorMapper.begin();
        RunLog.event(String.format(Locale.US, "PINPOINT START mode %s, seedConfirmed %s, bring-up %.0f ms: %s", loc.startMode, loc.seedConfirmed, loc.bringUpMs, loc.startNote));
        RunLog.event(initWatch.startLine());

        // the path for this alliance
        final boolean isBlue = blue;
        HiveTarget firstCell = isBlue ? HiveTarget.BLUE_REAR : HiveTarget.RED_AUDIENCE;    // as staged; the first tip flips it
        HiveTarget secondCell = firstCell.otherSide();                                     // blue: audience, red: rear
        Pose2d gardenPre = forAlliance(pose(GARDEN_PRE_X, GARDEN_PRE_Y, GARDEN_HEADING_DEG), isBlue);
        Pose2d gardenEnd = forAlliance(pose(GARDEN_END_X, GARDEN_END_Y, GARDEN_HEADING_DEG), isBlue);
        Pose2d gardenDeeper = forAlliance(pose(GARDEN_DEEPER_END_Y > 0.0 ? GARDEN_DEEPER_X : GARDEN_END_X, GARDEN_DEEPER_END_Y > 0.0 ? GARDEN_DEEPER_END_Y : GARDEN_END_Y + GARDEN_DEEPER_IN, GARDEN_HEADING_DEEPER_DEG), isBlue);   // the push on past the end of the pickup, into the corner
        double sideIn = profile.originFromSideIn();   // the origin to the robot's side, for the wall-flush x
        double squareX = -(FieldGeometry.HALF_IN - sideIn - SQUARE_GAP_IN);
        Pose2d squarePre = forAlliance(pose(squareX, GARDEN_END_Y, 90.0), isBlue);   // heading 90: the left side to the rear wall (red: the audience wall)
        double squareFlushX = (isBlue ? -1.0 : 1.0) * (FieldGeometry.HALF_IN - sideIn);
        double squareFlushY = (isBlue ? 1.0 : -1.0) * (FieldGeometry.HALF_IN - profile.originFromFrontIn());   // the front (intake) against the Blue Wall (red: the Red Wall)
        double squareHeadingRad = Math.toRadians(isBlue ? 90.0 : 270.0);
        // the garden slide (slideGarden()): along the rear wall at heading 90, the side on the wall, into the corner (blue frame, then turned for red)
        double slideFlushX = -(FieldGeometry.HALF_IN - sideIn);
        double slideFlushY = FieldGeometry.HALF_IN - profile.originFromFrontIn();
        Pose2d slidePre = forAlliance(pose(slideFlushX + GARDEN_SLIDE_PRE_GAP_IN, GARDEN_SLIDE_PRE_Y, 90.0), isBlue);
        Pose2d slidePress = forAlliance(pose(slideFlushX - GARDEN_SLIDE_INTO_WALL_IN, slideFlushY + GARDEN_SLIDE_OVERSHOOT_IN, 90.0), isBlue);
        if (slideGarden()) RunLog.event(String.format(Locale.US, "AUTO GARDEN SLIDE: pre-position (%.2f, %.1f) heading 90, press target (%.2f, %.2f) (blue frame; side flush at x %.2f, front flush at y %.2f), power %.2f, at most %.1f s, hold until full or %.1f s, no squaring",
                slideFlushX + GARDEN_SLIDE_PRE_GAP_IN, GARDEN_SLIDE_PRE_Y, slideFlushX - GARDEN_SLIDE_INTO_WALL_IN, slideFlushY + GARDEN_SLIDE_OVERSHOOT_IN, slideFlushX, slideFlushY, GARDEN_SLIDE_POWER, GARDEN_SLIDE_SEC, GARDEN_SLIDE_HOLD_MAX_SEC));
        Pose2d launchSpotBlueFrame = pose(LAUNCH_X, LAUNCH_Y, 0.0);
        Pose2d launchXY = forAlliance(launchSpotBlueFrame, isBlue);
        // the launch spots' headings include the salvo's standing aim trim (2026-11-07), so the leg arrives pointed at the trimmed aim and the aim step only fine-tunes (the trim is the same clockwise degrees for either alliance)
        // the grid's aim at the launch spot: the bearing to the cell plus the spot's residual (the formula aim where the grid has no data)
        LaunchGridMap.Result gridAtSpot = launchData(secondCell, launchXY.position.x, launchXY.position.y, isBlue);
        double launchHeading = gridAtSpot.hasValues()
                ? Math.atan2(secondCell.y - launchXY.position.y, secondCell.x - launchXY.position.x) + Math.toRadians(gridAtSpot.residualDeg)
                : TargetLock.aimHeadingRad(launchXY.position.x, launchXY.position.y, secondCell, 0.0);
        Pose2d launchSpot = new Pose2d(launchXY.position.x, launchXY.position.y, launchHeading + Math.toRadians(GARDEN_AIM_TRIM_DEG));
        Pose2d launchSpotFlower = new Pose2d(launchXY.position.x, launchXY.position.y, launchHeading + Math.toRadians(FLOWER_AIM_TRIM_DEG));
        LaunchGridMap.Result gridBlue = launchData(HiveTarget.BLUE_AUDIENCE, LAUNCH_X, LAUNCH_Y, true);
        double blueLaunchHeadingDeg = (gridBlue.hasValues()
                ? Math.toDegrees(Math.atan2(HiveTarget.BLUE_AUDIENCE.y - LAUNCH_Y, HiveTarget.BLUE_AUDIENCE.x - LAUNCH_X)) + gridBlue.residualDeg
                : Math.toDegrees(TargetLock.aimHeadingRad(LAUNCH_X, LAUNCH_Y, HiveTarget.BLUE_AUDIENCE, 0.0))) + GARDEN_AIM_TRIM_DEG;
        Pose2d helper = forAlliance(pose(HELPER_X, HELPER_Y, blueLaunchHeadingDeg), isBlue);   // outside the support rails, at the launch spot's heading
        Pose2d flowerPre = forAlliance(pose(FLOWER_PRE_X, FLOWER_PRE_Y, FLOWER_HEADING_DEG + FLOWER_APPROACH_DEG), isBlue);   // turned FLOWER_APPROACH_DEG (2026-12-09 late)
        Pose2d flowerBack = forAlliance(pose(FLOWER_AT_X - FLOWER_BACKOFF_IN, FLOWER_AT_Y, FLOWER_HEADING_DEG), isBlue);   // clear of the flower before the 180 deg turn
        Pose2d flowerRam = forAlliance(pose(FLOWER_AT_X + FLOWER_RAM_OVERSHOOT_IN, FLOWER_AT_Y, FLOWER_HEADING_DEG + FLOWER_APPROACH_DEG), isBlue);   // past the flower: the ram target
        Pose2d parkVia = forAlliance(pose(PARK_X, LAUNCH_Y, PARK_HEADING_DEG), isBlue);
        Pose2d park = forAlliance(pose(PARK_X, PARK_Y + PARK_OVERSHOOT_IN, PARK_HEADING_DEG), isBlue);   // pushed through the stall: see PARK_OVERSHOOT_IN
        // the final gather: the alliance-wall flower (the audience flower's poses turned 90 deg, plus the Dashboard nudge) and the hive-side corner of the loading zone
        Pose2d wallPre = forAlliance(wallNudge(rotate90(pose(FLOWER_PRE_X, FLOWER_PRE_Y, FLOWER_HEADING_DEG + FLOWER_APPROACH_DEG))), isBlue);
        Pose2d wallRam = forAlliance(wallNudge(rotate90(pose(FLOWER_AT_X + FLOWER_RAM_OVERSHOOT_IN, FLOWER_AT_Y, FLOWER_HEADING_DEG + FLOWER_APPROACH_DEG))), isBlue);
        Pose2d wallBack = forAlliance(wallNudge(rotate90(pose(FLOWER_AT_X - FLOWER_BACKOFF_IN, FLOWER_AT_Y, FLOWER_HEADING_DEG))), isBlue);
        Pose2d finalHelper = forAlliance(pose(HELPER_X, HELPER_Y, FINAL_HELPER_HEADING_DEG), isBlue);
        // the third salvo's spot (THIRD_LAUNCH_X / Y, the same spot as the garden and flower salvos since 2026-11-19; it was the grid's measured BLUE_AUDIENCE spot 2): the aim the bearing to the cell plus the spot's residual (the formula aim where the grid has no data)
        HiveTarget thirdCell = secondCell;   // the same cell as the garden and flower salvos (user, 2026-11-19)
        Pose2d thirdXY = forAlliance(pose(THIRD_LAUNCH_X, THIRD_LAUNCH_Y, 0.0), isBlue);
        LaunchGridMap.Result gridThird = launchData(thirdCell, thirdXY.position.x, thirdXY.position.y, isBlue);
        double thirdHeading = gridThird.hasValues()
                ? Math.atan2(thirdCell.y - thirdXY.position.y, thirdCell.x - thirdXY.position.x) + Math.toRadians(gridThird.residualDeg)
                : TargetLock.aimHeadingRad(thirdXY.position.x, thirdXY.position.y, thirdCell, 0.0);
        Pose2d thirdSpot = new Pose2d(thirdXY.position.x, thirdXY.position.y, thirdHeading + Math.toRadians(THIRD_AIM_TRIM_DEG));
        RunLog.event("AUTO third launch spot " + THIRD_LAUNCH_X + ", " + THIRD_LAUNCH_Y + " (blue frame) " + (THIRD_SALVO_ENABLED ? "ON" : "OFF (the park runs)") + " in the launch data (" + (LAUNCH_MAPS_1D ? "1-D maps" : "2-D grid") + "): " + gridThird.describe());
        Pose2d finalPark = forAlliance(pose(FINAL_PARK_X, FINAL_PARK_Y + FINAL_PARK_OVERSHOOT_IN, FINAL_PARK_HEADING_DEG), isBlue);
        // the Hat Trick finish (hatTrickFinish()): the seam on the alliance wall, the first cell's rear launch spot with the launch data's aim, and the park through its via point
        double seamFlushY = FieldGeometry.HALF_IN - profile.originFromFrontIn();   // the front edge on the alliance wall (blue frame)
        Pose2d seamPre = forAlliance(pose(HT_SEAM_X, HT_SEAM_PRE_Y, 90.0), isBlue);
        Pose2d seamPress = forAlliance(pose(HT_SEAM_X, seamFlushY + HT_SEAM_OVERSHOOT_IN, 90.0), isBlue);
        Pose2d htRearXY = forAlliance(pose(HT_REAR_LAUNCH_X, HT_REAR_LAUNCH_Y, 0.0), isBlue);
        LaunchGridMap.Result dataRear = launchData(firstCell, htRearXY.position.x, htRearXY.position.y, isBlue);
        double htRearHeading = (dataRear.hasValues()
                ? Math.atan2(firstCell.y - htRearXY.position.y, firstCell.x - htRearXY.position.x) + Math.toRadians(dataRear.residualDeg)
                : TargetLock.aimHeadingRad(htRearXY.position.x, htRearXY.position.y, firstCell, 0.0)) + Math.toRadians(HT_REAR_AIM_TRIM_DEG);
        Pose2d htRearSpot = new Pose2d(htRearXY.position.x, htRearXY.position.y, htRearHeading);
        Pose2d htParkVia = forAlliance(pose(HT_PARK_VIA_X, HT_PARK_VIA_Y, HT_PARK_HEADING_DEG), isBlue);
        Pose2d htPark = forAlliance(pose(FINAL_PARK_X, FINAL_PARK_Y + FINAL_PARK_OVERSHOOT_IN, HT_PARK_HEADING_DEG), isBlue);
        if (hatTrickFinish()) {
            RunLog.event(String.format(Locale.US, "AUTO HAT TRICK: seam pre-position (%.1f, %.1f), press target (%.1f, %.1f) (blue frame, front flush at y %.2f), quick garden %s; rear launch spot %.1f, %.1f (blue frame) for %s in the launch data (%s): %s",
                    HT_SEAM_X, HT_SEAM_PRE_Y, HT_SEAM_X, seamFlushY + HT_SEAM_OVERSHOOT_IN, seamFlushY, quickGarden() ? "ON" : "OFF", HT_REAR_LAUNCH_X, HT_REAR_LAUNCH_Y, firstCell,
                    LAUNCH_MAPS_1D ? "1-D maps" : "2-D grid", dataRear.describe()));
        }

        RunLog.event("AUTO launch spot " + LAUNCH_X + ", " + LAUNCH_Y + " (blue frame) in the launch data (" + (LAUNCH_MAPS_1D ? "1-D maps" : "2-D grid") + "): " + gridAtSpot.describe());
        RunLog.event(String.format(Locale.US, "SETUP profile %s, alliance %s, start pose (%.1f, %.1f, %.1f deg), cells %s then %s, launch spot (%.1f, %.1f, %.1f deg), %s",
                profile.name, isBlue ? "BLUE" : "RED", drive.getPose().position.x, drive.getPose().position.y, drive.getPose().heading.toDegrees(),
                firstCell, secondCell, launchSpot.position.x, launchSpot.position.y, launchSpot.heading.toDegrees(), mechanisms.describe()));
        drive.startPoseHealthLog(hardwareMap);   // 2026-12-10: the hub IMU beside the Pinpoint and the PINPOINT HEALTH lines, logging only
        RunLog.setSampler("x,y,hdg_deg,cmd_fwd,cmd_left,cmd_turn," + Mechanisms.SAMPLE_COLUMNS + ",a_lf,a_lb,a_rb,a_rf," + PinpointLocalizer.SAMPLE_COLUMNS + "," + HubImu.SAMPLE_COLUMNS, 100, () -> {
            Pose2d p = drive.getPose();
            PoseVelocity2d dc = drive.getLastCommand();   // the drive command in the sample rows (from 2026-11-07), as in the TeleOp: what the legs and the jostle sent
            return String.format(Locale.US, "%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%s", p.position.x, p.position.y, p.heading.toDegrees(), dc.linearVel.x, dc.linearVel.y, dc.angVel, mechanisms.sampleRow() + "," + drive.wheelAmpsRow() + "," + drive.pinpointRow() + "," + drive.poseHealthRow());
        });

        mechanisms.setBlueAlliance(isBlue);
        mechanisms.setManualLoadControl(TELEOP_LOAD_CONTROL);   // 2026-12-10 (user): the feed wheel as the TeleOp (forward with the intake, never stopped for full); see TELEOP_LOAD_CONTROL
        if (TELEOP_LOAD_CONTROL) RunLog.event("AUTO TeleOp load control (TELEOP_LOAD_CONTROL): feed wheel forward with the intake, the arm at HOLD until each salvo (no launch-ready requests)");
        mechanisms.setIntakeAlwaysOn(true);   // the intake runs IN for the whole auto (user, 2026-11-07), whatever the count says; only a reject or an outtake runs it OUT
        mechanisms.setOpenCell(firstCell);
        mechanisms.setJamRetries(Pusher.JAM_RETRIES_AUTO);   // one jam back-off per pusher move: the autos are tight on time
        PoseStorage.saveNectarCheck("", "no alliance check yet in this auto");   // a new auto: an earlier auto's alliance check is not this match's
        PoseStorage.saveAims(null);   // this auto reset and seeded the Pinpoint: the remembered aims an earlier TeleOp saved corrected the old pose's drift
        mechanisms.setHeldByEntries(Mechanisms.AUTO_PRELOAD_HELD, "the auto's preload");   // CS5 never saw the preload come in: the CS5 count starts at 4, not 0 (2026-11-17); does nothing while CS5 is switched off (EntryCounter.CS5_PRESENT false since 2026-12-06: no entry counter)
        mechanisms.setAutoStopAfterSalvo(false);   // the flywheel stays up between launches ...
        mechanisms.setSpinRequested(true);         // ... and spins from Start, so it is at speed on arrival at each launch spot
        if (S2_SPIN_BEFORE_CONFIG) {
            mechanisms.update(drive.getPose());   // the first loop now: the flywheel spins up while the CONFIG lines are written
            RunLog.dumpConfig();
            RunLog.event("AUTO the flywheel was started before the CONFIG lines (S2_SPIN_BEFORE_CONFIG)");
        }
        // the Daryl lessons (2026-12-11, built, not run): the kit's static options every run (they keep the last auto's values otherwise), and the pusher check
        DuoKit.maps1D = LAUNCH_MAPS_1D;
        DuoKit.aimAlignedDeg = S2_AIM_ALIGNED_DEG;
        DuoKit.aimAcceptOnArrival = S2_AIM_ACCEPT_ON_ARRIVAL;
        DuoKit.releaseMarginDeg = S2_RELEASE_MARGIN_DEG;
        mechanisms.setPusherCheckAfterSalvo(S2_PUSHER_CHECK);
        RunLog.event(String.format(Locale.US, "AUTO S2 (Daryl lessons): pusher check %s, late ready %s, launch steps end %s, aim window %s accept on arrival %s, no stow wait %s, slide until still %s, back-out pass %s, helper pass %s, pre settle %s, leave on four %s, ready waits %s; preload: arm at Start %s, within %s, wheel still %s, assumed '%s'",
                S2_PUSHER_CHECK ? "ON" : "off", S2_LATE_READY ? "ON" : "off", Double.isNaN(S2_RELEASE_MARGIN_DEG) ? "after the whole salvo" : String.format(Locale.US, "%.0f deg past the last exit", S2_RELEASE_MARGIN_DEG),
                Double.isNaN(S2_AIM_ALIGNED_DEG) ? "default" : String.format(Locale.US, "%.1f deg", S2_AIM_ALIGNED_DEG), S2_AIM_ACCEPT_ON_ARRIVAL ? "ON" : "off", S2_NO_STOW_WAIT ? "ON" : "off",
                S2_SLIDE_UNTIL_STILL ? "ON" : "off", S2_BACKOUT_PASS ? "ON" : "off", S2_HELPER_PASS ? "ON" : "off", Double.isNaN(S2_PRE_SETTLE_SEC) ? "old legs" : String.format(Locale.US, "%.2f s", S2_PRE_SETTLE_SEC),
                S2_LEAVE_ON_FOUR ? "ON" : "off", S2_READY_WAITS ? "ON" : "off", S2_PRELOAD_ARM_AT_START ? "ON" : "off", Double.isNaN(S2_PRELOAD_SPEED_WITHIN) ? "normal band" : String.format(Locale.US, "%.0f ticks/s", S2_PRELOAD_SPEED_WITHIN),
                S2_PRELOAD_FEED_WHEEL_STILL ? "ON" : "off", S2_PRELOAD_ASSUMED_LOAD));
        final DuoKit.BeamGather audGather = new DuoKit.BeamGather(mechanisms);    // the beam's count at the audience flower (S2_LEAVE_ON_FOUR, S2_READY_WAITS)
        final DuoKit.BeamGather wallGather = new DuoKit.BeamGather(mechanisms);   // and at the wall flower

        final DuoKit.FullGuard audGuard = new DuoKit.FullGuard(mechanisms, "audience flower", S2_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        final DuoKit.FullGuard wallGuard = new DuoKit.FullGuard(mechanisms, "wall flower", S2_FULL_GUARD, DuoAutos.S_GUARD_TRIP_SEC, DuoAutos.S_GUARD_RELEASE_SEC);
        Action auto = new SequentialAction(
                launchReady(mechanisms),
                new InstantAction(() -> {   // the preload as Daryl's (2026-12-11, S2_PRELOAD_*; built, not run)
                    if (!Double.isNaN(S2_PRELOAD_SPEED_WITHIN)) mechanisms.setNextLaunchWithin(S2_PRELOAD_SPEED_WITHIN);
                    if (S2_PRELOAD_FEED_WHEEL_STILL) mechanisms.holdFeedWheelUntilSalvo("the preload: the arm waits at the ready angle");
                    if (S2_PRELOAD_ASSUMED_LOAD != null && !S2_PRELOAD_ASSUMED_LOAD.isEmpty()) mechanisms.setNextSalvoLoad(S2_PRELOAD_ASSUMED_LOAD, "the preload, loaded by hand");
                    mechanisms.setNextSalvoPulseScale(DuoAutos.PRELOAD_PULSE_SCALE, "the preload (DuoAutos.PRELOAD_PULSE_SCALE)");   // 2026-12-12 (user): pulse 3 shorter, the 4th pollen flew long
                    if (S2_PRELOAD_ARM_AT_START && !mechanisms.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, "the preload, at Start")) mechanisms.setNextLaunchApproach();
                }),   // the pusher moves to the LAUNCH-READY position (Pusher.LAUNCH_READY_DEG, 141 deg; 156 on its first day) while the flywheel spins up (2026-11-19, user; it was the 90 deg lock): the preload salvo turns about 259 deg instead of 400
                new InstantAction(() -> { if (PRELOAD_GRID_SPEED) mechanisms.setLaunchGrid(true, autoName() + ", from Start (the preload: the grid's flywheel speed only; the position and the aim are the formula's)"); }),
                launch(drive, mechanisms, firstCell, isBlue, "preload"),   // the formula aim, no grid residual: the position and the angle of the preload are not changed (user, 2026-11-19)
                new InstantAction(() -> mechanisms.setLaunchGrid(true, autoName() + ", after the preload")),   // from here the flywheel speed follows the 2-D launch grid (the preload kept the launch map)

                slideGarden()
                        ? new SequentialAction(
                                note("Garden slide: to the pre-position at heading 90, the side to the rear wall"),
                                timed("drive: garden slide pre-position", legDrive(drive, slidePre).withTolerance(GARDEN_SLIDE_PRE_TOL_IN, GARDEN_SLIDE_PRE_HEADING_TOL_DEG).withSettle(PASS_SETTLE_SEC)),
                                note("Intake ON: garden slide along the rear wall into the corner"),
                                mechanisms.setIntake(true),
                                S2_SLIDE_UNTIL_STILL
                                        ? kit.slideLegUntilStill("garden slide (along the wall into the corner)", drive, slidePress, DuoAutos.D2_SLIDE_MIN_SEC, DuoAutos.D2_SLIDE_STILL_IN_PER_S, DuoAutos.D2_SLIDE_STILL_LOOPS)
                                        : ramLeg("garden slide (along the wall into the corner)", drive, slidePress, GARDEN_SLIDE_POWER, GARDEN_SLIDE_SEC),   // ends by its time limit pressed in the corner: TIMED OUT is expected
                                waitUntilFull("garden hold (in the corner)", mechanisms, GARDEN_SLIDE_HOLD_MAX_SEC),
                                new InstantAction(() -> { if (GARDEN_KICK) mechanisms.scheduleIntakeKick(GARDEN_KICK_AFTER_SEC, GARDEN_KICK_SEC, GARDEN_KICK_POWER, GARDEN_KICK_CHECK_SEC, "garden jam kick"); }))   // fires while the robot drives on (2026-12-10)
                : GARDEN_ONE_LEG
                        ? new SequentialAction(
                                note("Intake ON: garden in ONE leg from the start to the end of the pickup at the angled heading, the last " + GARDEN_SLOW_ZONE_IN + " in at limited power"),
                                mechanisms.setIntake(true),
                                gardenLeg("garden (start to the pickup end)", drive, gardenEnd),
                                gardenDeeper(drive, gardenDeeper),
                                squaring(drive, squarePre, squareHeadingRad, squareFlushX, squareFlushY, gardenDeeper))
                        : new SequentialAction(
                                note("Garden pre-position"),
                                passLeg("garden pre-position", drive, gardenPre),
                                note("Intake ON: garden, slow"),
                                mechanisms.setIntake(true),
                                slowLeg("garden pickup (slow)", drive, gardenEnd, GARDEN_PICKUP_MAX_POWER),
                                gardenDeeper(drive, gardenDeeper),
                                squaring(drive, squarePre, squareHeadingRad, squareFlushX, squareFlushY, gardenDeeper)),

                new InstantAction(() -> mechanisms.setOpenCell(secondCell)),   // the tip flipped the cell; the flywheel follows the new distance on the way
                note("Around the outside of the hive support rails, intake still ON so every element gets in"),
                helperLeg("helper (outside the support rails)", drive, helper),
                note("To the launch spot"),
                launchReady(mechanisms),   // the arm goes to the launch-ready position on this last leg (the intake is closed from here)
                lateReady(crossLeg("launch spot 1", drive, launchSpot, CROSS_FIELD_MAX_POWER, false), drive, mechanisms, launchSpot, null),
                RAMP_DEPLOY_DURING_LAUNCH ? new InstantAction(mechanisms::requestDeploy) : new InstantAction(() -> { }),   // deploys while it launches
                launch(drive, mechanisms, secondCell, isBlue, "garden pollen", GARDEN_AIM_TRIM_DEG, true),

                RAMP_DEPLOY_DURING_LAUNCH ? new InstantAction(() -> { }) : new InstantAction(mechanisms::requestDeploy),   // deploys on the way
                note("Back to the flower pre-position, turning to the flower"),
                flowerPreLeg("flower pre-position", drive, flowerPre, leg("flower pre-position", drive, flowerPre)),
                timed("ramp deploy (wait)", rampTo(mechanisms, true)),         // fully deployed before it goes on; no second command
                note("Intake ON: flower (held IN, whatever the count, until the flower salvo is done)"),
                mechanisms.setIntake(true),
                mechanisms.forceIntakeIn(true),
                new InstantAction(audGather::mark),   // the beam counts what the flower gives (S2_LEAVE_ON_FOUR, S2_READY_WAITS)
                new ParallelAction(audGuard, new SequentialAction(   // the full guard (S2_FULL_GUARD) from the ram to launch spot 2
                flowerRamLeg("ram the flower", drive, flowerRam),
                flowerHold("flower jostle", drive, mechanisms, JOSTLE_DEADLINE_SEC, audGather),
                note("Back off the flower to the launch spot (intake still ON)"),
                FLOWER_TURN_WHILE_BACKING ? new InstantAction(() -> { }) : flowerBackOut("flower back-out (straight)", drive, flowerBack, BACKOUT_TOL_IN),
                launchReady(mechanisms),   // the arm goes to the launch-ready position while the robot turns to the launch spot
                lateReady(stowWhenTurned(launchLeg("launch spot 2", drive, launchSpotFlower), drive, mechanisms, flowerPre.heading.toDouble()), drive, mechanisms, launchSpotFlower, audGather),   // the ramp stows during the turn
                new InstantAction(audGuard::finish))),
                new InstantAction(audGuard::release),   // the outtake stops before the flower salvo
                new SequentialAction(
                        stowWaitBeforeSalvo(mechanisms),
                        launch(drive, mechanisms, secondCell, isBlue, "flower pollen", FLOWER_AIM_TRIM_DEG, true),

                        hatTrickFinish()
                        ? new SequentialAction(
                                note("Hat Trick: the seam pollen and the alliance-wall flower into the first cell from the rear launch spot, then the park is tried"),
                                new InstantAction(() -> mechanisms.setOpenCell(firstCell)),   // tip 2 turned the first cell up again; the flywheel follows its distance from here
                                note("Seam: to the pre-position, front to the wall (ramp stowed, intake ON)"),
                                mechanisms.setIntake(true),
                                timed("drive: seam pre-position", legDrive(drive, seamPre).withTolerance(HT_SEAM_PRE_TOL_IN, HT_SEAM_PRE_HEADING_TOL_DEG).withSettle(PASS_SETTLE_SEC)),
                                ramLeg("seam pickup (into the wall)", drive, seamPress, HT_SEAM_PICKUP_POWER, HT_SEAM_PICKUP_SEC),   // ends by its time limit pressed on the wall: TIMED OUT is expected
                                waitUntilFull("seam hold (at the wall)", mechanisms, HT_SEAM_HOLD_MAX_SEC),
                                note("To the rear launch spot (intake still ON)"),
                                launchReady(mechanisms),   // the arm goes to the launch-ready position on the way
                                lateReady(crossLeg("rear launch spot 1", drive, htRearSpot, CROSS_FIELD_MAX_POWER, false), drive, mechanisms, htRearSpot, null),
                                launch(drive, mechanisms, firstCell, isBlue, "seam pollen (first cell)", HT_REAR_AIM_TRIM_DEG, true),

                                note("The alliance-wall flower"),
                                new InstantAction(mechanisms::requestDeploy),   // deploys on the way
                                flowerPreLeg("wall flower pre-position", drive, wallPre, timed("drive: wall flower pre-position", legDrive(drive, wallPre).withTolerance(WALL_PRE_POS_TOL_IN, WALL_PRE_HEADING_TOL_DEG))),
                                timed("ramp deploy (wait)", rampTo(mechanisms, true)),
                                note("Intake ON: wall flower (held IN)"),
                                mechanisms.setIntake(true),
                                mechanisms.forceIntakeIn(true),
                                new InstantAction(wallGather::mark),
                                flowerRamLeg("ram the wall flower", drive, wallRam),
                                flowerHold("wall flower jostle", drive, mechanisms, HT_WALL_JOSTLE_DEADLINE_SEC, wallGather),
                                flowerBackOut("wall flower back-out (straight)", drive, wallBack, WALL_BACKOUT_TOL_IN),
                                new InstantAction(mechanisms::requestStowNow),   // clear of the flower: the ramp stows on the way
                                launchReady(mechanisms),
                                lateReady(crossLeg("rear launch spot 2", drive, htRearSpot, CROSS_FIELD_MAX_POWER, false), drive, mechanisms, htRearSpot, wallGather),
                                stowWaitBeforeSalvo(mechanisms),
                                launch(drive, mechanisms, firstCell, isBlue, "wall flower pollen (first cell)", HT_REAR_AIM_TRIM_DEG, true),

                                note("Park through the via point (clear of the hive's foot bar), tried last"),
                                crossLeg("park via point", drive, htParkVia, CROSS_FIELD_MAX_POWER, true),
                                parkLeg("park (hive-side corner, full power)", drive, htPark))
                        : choose(() -> {
                                    boolean go = FINAL_FLOWER_ENABLED;
                                    RunLog.event(String.format(Locale.US, "AUTO %s at %.2f s into the auto",
                                            go ? "FINAL GATHER starts" : "FINAL GATHER disabled: the old park runs", autoClock.seconds()));
                                    return go;
                                },
                                new SequentialAction(
                                        note("Final gather: the alliance-wall flower, then the hive-side corner"),
                                        new InstantAction(mechanisms::requestDeploy),   // deploys on the way
                                        helperLeg("final helper (outside the support rails)", drive, finalHelper),
                                        flowerPreLeg("wall flower pre-position", drive, wallPre, timed("drive: wall flower pre-position", legDrive(drive, wallPre).withTolerance(WALL_PRE_POS_TOL_IN, WALL_PRE_HEADING_TOL_DEG))),
                                        timed("ramp deploy (wait)", rampTo(mechanisms, true)),
                                        note("Intake ON: wall flower (held IN until the park)"),
                                        mechanisms.setIntake(true),
                                        mechanisms.forceIntakeIn(true),
                                        new InstantAction(wallGather::mark),   // the beam counts what the wall flower gives (S2_LEAVE_ON_FOUR, S2_READY_WAITS)
                                        new ParallelAction(wallGuard, new SequentialAction(   // the full guard (S2_FULL_GUARD) from the ram to the third launch spot (or through the park)
                                        flowerRamLeg("ram the wall flower", drive, wallRam),
                                        flowerHold("wall flower jostle", drive, mechanisms, THIRD_SALVO_ENABLED ? THIRD_JOSTLE_DEADLINE_SEC : FINAL_JOSTLE_DEADLINE_SEC, wallGather),
                                        flowerBackOut("wall flower back-out (straight)", drive, wallBack, WALL_BACKOUT_TOL_IN),
                                        new InstantAction(mechanisms::requestStowNow),   // clear of the flower: the ramp stows on the way to the corner (or to the third launch spot)
                                        THIRD_SALVO_ENABLED
                                                ? new SequentialAction(
                                                        note("Third garden salvo: the wall flower's pollen into the same cell, then the park is tried"),
                                                        launchReady(mechanisms),   // the arm goes to the launch-ready position on the way
                                                        lateReady(crossLeg("third launch spot", drive, thirdSpot, CROSS_FIELD_MAX_POWER, false), drive, mechanisms, thirdSpot, wallGather))
                                                : parkLeg("park (hive-side corner, full power)", drive, finalPark),   // without the third salvo the guard runs through the park; the park is tried even when little time is left
                                        new InstantAction(wallGuard::finish))),
                                        new InstantAction(wallGuard::release),   // the outtake stops before the third salvo (or at the end of the park)
                                        THIRD_SALVO_ENABLED
                                                ? new SequentialAction(
                                                        stowWaitBeforeSalvo(mechanisms),
                                                        launch(drive, mechanisms, thirdCell, isBlue, "wall flower pollen", THIRD_AIM_TRIM_DEG, true),
                                                        parkLeg("park (hive-side corner, full power)", drive, finalPark))   // the park is tried even when little time is left: the auto ends at 30 s
                                                : new InstantAction(() -> { }),
                                        timed("ramp stow (wait)", rampTo(mechanisms, false))
                                        ),
                                new SequentialAction(
                                        note("Park"),
                                        PARK_VIA_POINT ? passLeg("park via point", drive, parkVia) : new InstantAction(() -> { }),
                                        parkLeg("park (full power)", drive, park)))),
                new InstantAction(mechanisms::stopFlywheel)
        );

        Actions.runBlocking(this, auto, () -> {
            mechanisms.update(drive.getPose());
            if (floorMapper != null) floorMapper.update(drive.getPose());   // the camera's newest picture into the floor map and the log; it waits for nothing
            PoseStorage.saveHeld(mechanisms.getHeldForHandOver(), mechanisms.getLoadOrder());   // every loop, so a stopped or crashed auto still hands its CS5 count to the TeleOp (no count to hand over, -1, while CS5 is switched off since 2026-12-06)
        });
        RunLog.event(isStopRequested() ? "AUTO stopped before it finished" : "AUTO actions finished");
        if (floorMapper != null) floorMapper.report("actions finished");
        RunLog.event(String.format(Locale.US, "AUTO TIMING total %.2f s into the auto; steps (s): %s%s", autoClock.seconds(), String.join("; ", timings),
                kit.timings.isEmpty() ? "" : "; kit steps (s): " + String.join("; ", kit.timings)));
        drive.logPoseHealthEnd();

        // hand the final pose (and the alliance) to the TeleOp, whether the auto finished or was stopped
        drive.updatePoseEstimate();
        PoseStorage.save(drive.getPose(), isBlue);
        RunLog.event(String.format(Locale.US, "PINPOINT handed to the TeleOP: pose (%.2f, %.2f, %.1f deg), alliance %s, device %s (the TeleOp adopts the device's own pose if it starts within the age limit)",
                drive.getPose().position.x, drive.getPose().position.y, drive.getPose().heading.toDegrees(), isBlue ? "BLUE" : "RED", loc.getDeviceStatus()));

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
}
