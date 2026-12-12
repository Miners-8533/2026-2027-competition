package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.HiveDash;
import org.firstinspires.ftc.teamcode.drive.HiveRoute;
import org.firstinspires.ftc.teamcode.drive.LaunchGrid;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.subsystems.EntryCounter;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchLaw;
import org.firstinspires.ftc.teamcode.subsystems.LaunchMap;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * FREE MODE, THE RETUNE OF 2026-12-08 late (user: back to the 2-D map, retuned, with the add-a-point method; built, NOT run): FREE_MODE true (the default) visits NO planned spots. After Start drive the
 * robot BY HAND to a place, HOLD THE LEFT BUMPER and press A (MARK A POINT HERE, below): the robot turns to the start aim, then load, Y fires, D-pad trims, A takes it (B: no shot from here). Then drive to
 * the next place and mark again. Every point is one the operator chose. The START values of a marked point are today's TeleOp answer there (the 1-D maps: the bearing plus LaunchMaps1D's residual, and
 * LaunchMaps1D.speedFor), only as a start: the result is the heading and speed that scored, and the table stores heading minus bearing (no launcher offset, no far-cell extra). One cell per run (INIT D-pad
 * left NEAR = rear, right FAR = audience); the audience cell is measured on its own now (make_table.py AUDIENCE_MIRROR False), and make_table.py RETUNE_FROM keeps only the runs of the retune.
 * FREE_MODE false: the planned sweep below, as before.
 *
 * Launch Grid Tuner (2026-11-10, replaces the one-dimensional Launch Map Tuner): builds a TWO-dimensional grid of launch aim and speed. The robot drives to
 * each point of a grid of launching spots for ONE hive cell (the NEAR cell, the blue REAR cell on the start side, or the FAR cell, the blue AUDIENCE cell, picked at INIT; the
 * assumed alliance is BLUE for now, the usual start against the rear wall), already pointed at the cell with today's aim (TargetLock's aim heading with the launcher offset and the far-cell
 * extra) and the flywheel at today's launch map speed. At the spot the operator loads elements, fires, and trims the ANGLE and the SPEED until the salvo scores;
 * A moves to the next spot (the trims it was left with are taken as good), B says no shot is possible from here and moves on, X goes back one spot.
 *
 * The spots ({@link LaunchGrid}, 12 in pitch): only on the cell's OPEN side, at least TargetLock.MIN_DISTANCE_IN from the cell, within ANGLE_LIMIT_DEG of the
 * opening's normal, with the robot at its aim heading clear of the hive supports, the flower stands and the walls (the CAD keep-outs of HiveRoute). There is no
 * maximum distance: the field bounds it. They are visited in a serpentine sweep, the column nearest the start first.
 *
 * Driving: HOLD THE RIGHT TRIGGER to drive to the spot (letting go stops at once; hold it again to continue, the route is planned again from where the robot
 * is). The route is HiveRoute's (round the hive supports and the flower stands); when the router refuses a spot beside a flower stand it drives a short
 * straight hop when that is clear, and when it is not it drives straight there ANYWAY (FORCE_DRIVE, default on, no collision check: let go of the trigger to stop and steer round; with FORCE_DRIVE off it says BLOCKED and you drive by hand). A trim of the angle turns the robot in place by itself (slowly);
 * touching the sticks cancels that. The sticks always drive the robot by hand when the trigger is not held.
 *
 * Each accepted spot is logged as one GRID POINT line (the speed, the angle trim, the heading flown, the distance, how many salvos were fired, the pose) and the
 * whole table is logged again when the opmode ends (GRID TABLE), ready to paste. A spot where no salvo was fired is marked unverified.
 *
 * THE NECTAR PASS (2026-12-04, the user: also test a NECTAR at every spot, trimming only its speed; pollen is always done first at each spot): LEFT BUMPER switches the spot to NECTAR (again: back to pollen).
 * In nectar mode the flywheel position servo goes to its NECTAR position (FlywheelPosition.NECTAR_POSITION), the speed is the spot's pollen speed + a NECTAR DELTA (D-pad up / down trims the delta, which starts at
 * 0), the AIM IS LOCKED to the pollen aim (D-pad left / right is refused: only the speed is trimmed), and Y fires a nectar salvo (load a nectar, red or blue: they fly the same). A takes both the pollen and the nectar
 * results (the nectar's only when a nectar salvo was fired here) and goes to the next spot; the servo goes back to POLLEN. The GRID POINT line gets a NECTAR segment and a GRID TABLE NECTAR line carries the speeds.
 * Since 2026-12-09 (built, not run): a left bumper tap right after A (before anything is done at the next spot) REOPENS the spot just taken for its nectar pass (a REOPEN line); A takes it again
 * with the nectar result. A Y that cannot fire says why on the screen and in a `Y ignored` line (it was silent: the 22:58 run of 2026-12-09 lost its nectar pass that way).
 *
 * MARK A POINT HERE (2026-12-07, the user: pick points that are very specific, near the flower or at the edge of the launchable range): drive the robot BY HAND to the place, then HOLD THE LEFT BUMPER
 * and press A. That position becomes a spot of its own, put in front of the spot the screen showed (so the sweep goes on with that one after it): the robot turns in place to the aim at the cell
 * (the same aim, the launch map's speed and the trims as at every grid spot), and then the usual work follows: load, Y fires, D-pad trims, A takes it, B says no shot. Nothing is refused: the grid's
 * rules (open side, 12 in out, the angle limit, the supports, the flower stands, the walls) are only checked and reported, because the marked place is a place the robot is really standing. A marked
 * spot is numbered 201, 202, ... in this run; tools/launchgrid/log_to_csv.py gives it a number from its position, so a marked spot of one run never replaces another run's. LEFT BUMPER + X removes
 * the marked spot on the screen when nothing is recorded for it (a mark by mistake). A TAP of the left bumper is still the pollen / nectar pass (it acts when the bumper is let go, unless A or X was used with it).
 *
 * Gamepad 1:
 *   Right trigger (HOLD)   drive to the spot          Left stick / right stick X   drive / turn by hand (robot oriented)    Right bumper (hold): precision (30%)
 *   Y                      fire a salvo (the flywheel is already spinning)
 *   D-pad up / down        speed +/- SPEED_STEP ticks/s            D-pad left / right   aim left / right by ANGLE_STEP_DEG (turns the robot)
 *   A                      this spot is done: take its trims as good and go to the next      B   no shot is possible from here: next      X   back one spot
 *   Left bumper (tap)      POLLEN / NECTAR pass at this spot (nectar: servo to the nectar position, D-pad up / down trim the nectar's speed delta, the aim is locked)
 *   Left bumper (hold) + A MARK A POINT HERE (the robot's position becomes a spot, it turns to the aim)        Left bumper (hold) + X   remove the marked spot on the screen (nothing recorded yet)
 *   (the intake is ALWAYS IN, as in the TeleOp)                    Left trigger (hold)   outtake
 *   Back                   clear a pusher fault; HOLD it 1 s to reseed the pose to the start pose (square the robot on the wall first)
 *
 * INIT (gamepad 1): D-pad left = NEAR cell, D-pad right = FAR cell. Start pose: START_X_IN, START_Y_IN, START_HEADING_DEG (the usual blue start: against the rear
 * wall facing the audience wall, the pose the TeleOp starts blue from); keep still while the Pinpoint calibrates. START_INDEX starts the sweep at a later spot (to continue an earlier session). RETEST (2026-11-13): RETEST_SPOTS (for example "8-10,22-30") makes it visit only those spots of the full grid, keeping their numbers, and EXTRA_SPOTS ("x,y;x,y") adds field positions of your own after them (numbered 101, 102, ...), checked against the grid's rules; both are set in the Dashboard during INIT and the INIT screen lists what will be visited. tools/launchgrid/log_to_csv.py turns the run's GRID POINT lines into a CSV that make_table.py lets REPLACE the first run's rows for the same spot numbers.
 * The pusher is assumed to be where the last opmode left it (the saved zero).
 *
 * DATA (2026-11-18; NO LONGER SO: the CS2 launch sensor was deleted on 2026-12-05, when CS2 went back into the track, and CS5 is switched off since 2026-12-06, so there is no cs2f stream and no CS2 LAUNCH SENSOR line,
 * the cs5 columns are empty, the FIRE line gives the slot counter's count and says that CS5 is switched off, and cs5_vs_cs2.py only reads the logs from before): the log carried the CS5 entry count and the CS2 launch sensor for every salvo, as in the TeleOp: the sample rows have the cs5_* columns, the 25 ms CS5 stream (cs5f) and the 12.5 ms CS2 stream
 * (cs2f) around each salvo, and each FIRE line says how many elements the CS5 entry count and the slot counter hold. The CS5 and CS2 threads start with the first update after Start (CS5 takes its empty level from the
 * first second: keep the intake empty then). Score a run with `python tools/logs/cs5_vs_cs2.py <log>`: CS2's count of the elements that LEFT is the label for what CS5 counted going in, and each salvo is listed with its spot.
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Launch Grid Tuner", group = "Bring-up")
public class LaunchGridTuner extends LinearOpMode {

    public static double START_X_IN = -63.4;
    public static double START_Y_IN = 16.0;   // 2026-11-18: the same y as the TeleOp and the autos at the rear wall (it was 16.5, so the earlier grid data sits 0.5 in off in their frame)
    public static double START_HEADING_DEG = 0.0;
    /** Grid spacing, inches (12: 30 spots for the near cell, 29 for the far, in the FULL grid; the default sweep visits only the spots with no measurement at the present launch angle, NEAR_SPOTS / FAR_SPOTS). */
    public static double PITCH_IN = 12.0;
    /** A shot more than this many degrees off the opening's normal is not tried (a shot nearly parallel to the face cannot enter the cell). */
    public static double ANGLE_LIMIT_DEG = 75.0;
    /**
     * How far inside the walls the robot's rectangle must stay at a spot, inches (3.0 since 2026-11-12; 2.0 moved the most rotated spots only 1.2 in): the robot turned to face the cell has a back corner that
     * reached about 1 in from the wall at the rear-wall column, and the 2026-11-12 run stopped 3 to 14 in short of four spots there (spots 7 to 10), so those spots were
     * 2 in too close to the wall. A spot that fails only on this is slid in toward the field center (at most 8 in).
     */
    public static double WALL_MARGIN_IN = 3.0;
    /** Start the sweep at this spot (0 = the first). */
    public static int START_INDEX = 0;
    /** The cell INIT starts on (true = FAR, the blue audience cell, as set 2026-11-18 when it was the one to measure next); the D-pad at INIT still chooses (left = NEAR, right = FAR), and the session checklist says D-pad left. Since 2026-12-07 the default sweep is mostly the NEAR cell (NEAR_SPOTS has six spots, FAR_SPOTS one: 23). */
    public static boolean START_WITH_FAR = false;   // false from 2026-12-10 late (map check: the rear cell first, then D-pad right for the audience cell); before that true from 2026-12-10: the audience cell for Solo's launch spot (REVISIT_SPOTS); D-pad left in INIT for the rear cell
    /**
     * RETEST (2026-11-13), an INIT setting: visit only these spots of the FULL grid, by their number in the full visiting order (the numbers in the GRID POINT log lines and on the
     * screen), as a comma list with ranges, for example "8-10,22-30" (the spots that need a second look). Empty: the cell's default sweep (NEAR_SPOTS / FAR_SPOTS). The spots keep their numbers and their sweep order.
     * Set it in the Dashboard before Start; the INIT screen shows what will be visited.
     */
    public static String RETEST_SPOTS = "";   // empty: the cell's default sweep (NEAR_SPOTS / FAR_SPOTS and its own extra spots)
    /**
     * EXTRA spots (an INIT setting) visited after the others: field positions "x,y;x,y" in inches, for example "-30,0;-33,-27". Each must pass the grid's rules (the cell's open side, at
     * least 12 in out, within the angle limit, clear of the supports, the flower stands and the walls less WALL_MARGIN_IN) or the INIT screen says why it is left out. They are numbered 101, 102, ...
     */
    public static String EXTRA_SPOTS = "";
    /**
     * THE DEFAULT SWEEP: 20 SPOTS A CELL (2026-12-04, the user, for the retune after the launch angle was changed; it was all 30 and 29). The spots visited while RETEST_SPOTS is empty, by their number in
     * the FULL grid, so the numbers, the log lines and the data tools stay as they were ("" = every spot of the full grid); and each cell's own extra spots (field positions like EXTRA_SPOTS, numbered 101 ...).
     * The user's rule (2026-12-04): keep the important spots and spread the rest so the EXTREMES of the full grid are still explored. The important spots are where the 217 match salvos of the Novi
     * Qualifier (2026-11-21) were launched (blue frame; a red launch turned 180 deg) and the spots beside the autos' launch spots.
     *  - NEAR (rear) cell: the wall column 1-6 (y 58 to 0, where nearly every salvo went from), then 8 and 10 (y -36 and -58, the far corner); the middle column every other spot, 11, 13, 15, 17,
     *    19, 21 (y -58 to 58), with 18 beside the autos' rear launch spot; the column nearest the cell every other spot, 22, 24, 26, 28, 30 (y 58 to -36; 26 is straight in front of the cell).
     *    Left out: 7, 9, 12, 14, 16, 20, 23, 25, 27, 29: each lies between two spots that are visited.
     *  - FAR (audience) cell: the wall column 21-25 (y 58 to -12), then 27 and 29 (y -36 and -58, the far corner); the middle column every other spot, 10, 12, 14, 16, 18, 20 (y -58 to 58); the
     *    column nearest the cell every other spot, 1, 3, 5, 7, 9 (y 59 to -36; 5 is straight in front of the cell). Left out: 2, 4, 6, 8, 11, 13, 15, 17, 19, 26, 28. TWO EXTRA spots, (58, 10) and
     *    (56, 20): half of the salvos into this cell went from x 55 to 62, y 5 to 25, where the full grid has NO spot (the lattice points there fail on the flower stand), so the grid only
     *    interpolated across that gap, and beside it are the no-shot spots that blocked launches in the playoffs.
     * (The 20-spot rule above was the plan of 2026-12-04; the lists in use now are the ones under it, 2026-12-07.)
     * A spot that is not visited gets an ESTIMATE from its measured neighbours when the table is made (tools/launchgrid/make_table.py), marked as estimated.
     */
    /**
     * THE DEFAULT SWEEP NOW (2026-12-07, user: do not rerun the spots we already gathered data on; the audience cell is the mirror of the rear cell, so no far-cell sweep is run). The lists hold only
     * the spots that have NO measurement at the present launch angle (data files from 2026-12-04 on; tools/launchgrid/data):
     *  - NEAR (rear) cell: 20 and 23 (measured only at the old angle, now seeded in the table) and 16, 25, 27 and 29 (old-angle no-shot rows; a quick B each unless the angle changed the answer).
     *    Everything else was measured on 2026-12-05 (spots 1-15, 17-19, 21, 22, 24, 26, 28, 30; 9, 10, 11 and 26 are no shots). The full default sweep before that was "1-6,8,10,11,13,15,17-19,21,22,24,26,28,30",
     *    then "7,9,12,14" on 2026-12-05.
     *  - FAR (audience) cell: only spot 23, (57.2, 35.9), 1.2 in from Solo's launch spot (56, 36): ONE check of the mirror where Solo's three salvos are launched from (tools/launchgrid/make_table.py prints
     *    "MIRROR CHECK" with the difference; it replaces the mirrored spots near it). Skip it by setting RETEST_SPOTS to a spot of the near cell or by not choosing the far cell. The other far spots (1-22, 24-29) were
     *    last measured on 2026-11-18 at the old angle and are not used any more (make_table.py AUDIENCE_MIRROR).
     * Selecting the far cell at INIT still gives the same start (the rear wall) and then the side of the field that is open for that cell.
     * Marked points ([left bumper hold] + A, see MARK_* below) are for places that are in no list: Solo's start pose, a place beside a flower, the edge of the launchable range.
     * Run order and the settings for each run: tools/logs/session-checklist.md.
     */
    public static String NEAR_SPOTS = "16,20,23,25,27,29", FAR_SPOTS = "23";
    /** true (2026-12-08 late, user): no planned spots, every point is marked by hand (LB hold + A); NEAR_SPOTS, FAR_SPOTS, RETEST_SPOTS and the extra spots are not used. false: the planned sweep. */
    public static boolean FREE_MODE = true;
    /**
     * REVISIT (2026-12-08 late, user: revisit the points of the long run of 22:49 at the new launch angle, seeded with the new data): in FREE_MODE these places are the plan, visited in this order and numbered
     * 201, 202, ... (hold the right trigger to drive to each; nothing is refused, as for a marked point), then points marked by hand follow. "x,y;x,y" in inches; "" = none (pure free mode). The default is the 13
     * places where the 22:49 run (robot-logs/2026-12-08/224942_bringup.log) launched from, by its pose: 9 GOOD and 4 NO SHOT at the old angle (the no shots at (-29.7, 49.1), (-41.5, 15.2), (-44.3, 15.4) and
     * (-59.6, -37.0); the last scored at the new angle 4.8 in away). DROPPED 2026-12-09 (user: "drop the location points we have in the grid tuner, I want to pick new points"): "" = pure free mode,
     * every point is marked by hand. The 13 places were: "-59.6,58.3;-41.0,50.9;-35.4,50.1;-29.7,49.1;-44.9,34.7;-59.8,35.8;-63.1,16.0;-41.5,15.2;-44.3,15.4;-45.9,15.5;-59.2,-16.0;-41.2,-14.0;-59.6,-37.0".
     * START_FROM_GRID stays on (the user: keep the seeded grid so a marked point starts from a good estimate).
     * 2026-12-09 late (user: "start with that 1 spot we had loaded up, I want to shoot nectar from there"): spot 201 of the 22:58 run (robot-logs/2026-12-09/225827_bringup.log), GOOD at
     * +6.5 deg and +20 ticks/s; its pollen pass was taken and the nectar pass was lost (Y was ignored on the taken point). Format "x,y[,angle trim deg[,speed trim ticks/s]];..." (the trims are optional
     * and start the spot where the earlier run left it). DONE in the 23:08 run (nectar +100 there); back to "" (pure free mode) for the audience cell's calibration, 2026-12-09 late.
     */
    // 2026-12-10 (user: "add this launch point to the grid tuner by itself for the far side and I will tune it in"): Solo's audience launch spot (56, 36), where the 01:27 Solo run made only 6 of
    // about 10 pollen; it starts from the grid (seeded there: 1440 ticks/s, residual +1.5 deg); the 1-D maps of 12-08 aimed about 3.5 deg clockwise and 45 ticks/s slower there
    // (2026-12-10 late, user: "go to 5 points around the field to test our map now on both side of the field") REPLACED by the two lists below; "56,36" (Solo's spot) was the last value.
    /**
     * MAP CHECK (2026-12-10 late, user): five places per cell, spread over that cell's side of the field (both halves in y), mostly BETWEEN measured spots so the check covers the grid's
     * interpolation as well as its points; none on a known no-shot spot. Run the tuner twice: INIT D-pad left = the rear cell (blue x < 0), D-pad right = the audience cell (x > 0).
     * Each spot starts from today's comp answer (the grid with SEEDED_V2 and the -5 speed offset); a salvo that scores with no trim confirms the map, a trim says where it is off.
     */
    public static String REVISIT_SPOTS_NEAR = "-58,46;-52,26;-58,4;-50,-26;-58,-46";
    public static String REVISIT_SPOTS_FAR = "50,46;56,20;55,-4;52,-24;50,-36";
    /**
     * true (2026-12-08 late): a spot's START aim and speed come from the 2-D launch grid (LaunchGridMap, the table made from the 22:49 run seeded with the new-angle runs of 23:23 and 23:29, and the estimates
     * around them) where it has values, else from the 1-D maps. false: the 1-D maps everywhere. Only a start: the result is what scored.
     */
    public static boolean START_FROM_GRID = true;
    public static String NEAR_EXTRA_SPOTS = "", FAR_EXTRA_SPOTS = "";
    public static double ANGLE_STEP_DEG = 0.5;
    public static double SPEED_STEP = 20.0;
    /**
     * The nectar pass STARTS from an estimated nectar delta (2026-12-09 late, user: the nectar should be close when the pass starts, so less trimming): NECTAR_DELTA_A + NECTAR_DELTA_PER_IN x the
     * spot's distance to the cell, rounded to SPEED_STEP. Fitted on the 10 nectar results of the 23:08 run of 2026-12-09 (robot-logs/2026-12-09/230841_bringup.log; rms 10 ticks/s), leaving out
     * spot 203 at (-58.5, 36) by the wall (+180, stepped up over 5 salvos). About +80 at 28 in, +100 at 40 in, +140 at 55 in, +160 at 62 in. false: the delta starts at 0 as before.
     */
    public static boolean NECTAR_DELTA_FROM_FIT = true;
    public static double NECTAR_DELTA_A = 18.5, NECTAR_DELTA_PER_IN = 2.21;
    public static double MAX_ANGLE_TRIM_DEG = 20.0;
    /** The power cap of the drive to a spot. */
    public static double HOP_POWER = 0.5;
    /** (2026-12-05, user) true: when the router refuses a spot and the straight hop is not clear, the trigger still drives straight to the spot (no collision check; the operator lets go of the trigger and steers round). false: BLOCKED, drive by hand. */
    public static boolean FORCE_DRIVE = true;
    /** The power cap of the turn in place after an angle trim. */
    public static double REAIM_POWER = 0.3;
    /** The power cap of the turn to the aim after a point was marked (a bigger turn than a trim), and its time limit, seconds (2026-12-07). */
    public static double MARK_TURN_POWER = 0.5, MARK_TURN_TIMEOUT_SEC = 4.0;
    /** The re-aim's heading tolerance, degrees: under ANGLE_STEP_DEG (the first 0.5 deg press was inside the old 0.7 deg and never moved), with the stiction term in DriveToPose (2026-11-13). */
    public static double REAIM_TOL_DEG = 0.25;
    /** Start a spot with the previous spot's trims instead of none. */
    public static boolean CARRY_TRIMS = false;
    /** Speed used when the saved launch map is empty. */
    public static double FALLBACK_SETPOINT = 1350.0;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double STICK_CANCEL = 0.15;
    /** Within this many inches of a spot the robot counts as at it (A, Y and the angle trim work), whether it drove there itself or was driven by hand. */
    public static double HERE_IN = 4.0;
    public static double RESEED_HOLD_SEC = 1.0;
    private static final double TURN_SCALE = 0.5;
    private static final double PRECISION_SCALE = 0.30;

    private enum State { DRIVING, AT_POINT }

    /** The marked spots of a run are numbered MARK_NUMBER_BASE + 1, + 2, ... (the extra spots of EXTRA_SPOTS are 101 and up, the grid's own 1 to 30). */
    private static final int MARK_NUMBER_BASE = 200;

    // what the log's sample rows show
    private double logX, logY, logHeadingDeg, logTargetHeadingDeg, logAngleTrim, logSpeedTrim, logSetpoint;
    private int logPoint;
    private String logState = "";

    private static HiveRoute.Params routeParams() {
        HiveRoute.Params p = new HiveRoute.Params();
        p.robotHeightIn = HiveDash.ROBOT_HEIGHT_IN;
        p.marginIn = HiveDash.MARGIN_IN;
        p.alignMinLegIn = HiveDash.ALIGN_MIN_LEG_IN;
        p.turnPenaltyInPerDeg = HiveDash.TURN_PENALTY_IN_PER_DEG;
        p.unalignedSpeedRatio = HiveDash.UNALIGNED_SPEED_RATIO;
        p.underHive = HiveDash.UNDER_HIVE_ROUTES;
        p.laneHalfWidthIn = HiveDash.LANE_HALF_WIDTH_IN;
        p.flowerClearanceIn = HiveDash.FLOWER_CLEARANCE_IN;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) p.points.add(new double[]{sx * HiveDash.HELPER_X, sy * HiveDash.HELPER_Y});
            p.points.add(new double[]{sx * HiveDash.GATE_X, 0.0});
        }
        return p;
    }

    private static Pose2d startPose() {
        return new Pose2d(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));
    }

    /** The blue hive's cell: NEAR = the rear cell (the start is against the rear wall), FAR = the audience cell. */
    private static HiveTarget cellFor(boolean far) {
        return far ? HiveTarget.BLUE_AUDIENCE : HiveTarget.BLUE_REAR;
    }

    /** The START aim of a spot (2026-12-08 late): the bearing to the cell's center plus the 2-D grid's residual there (START_FROM_GRID, where it has values), else the 1-D maps'. Only a start: the heading that scored is the result. */
    private static LaunchGrid.Aim aimFor(HiveTarget cell) {
        return (x, y) -> {
            LaunchGridMap.Result g = START_FROM_GRID ? LaunchGridMap.lookup(cell, x, y) : null;
            double res = g != null && g.hasValues() ? g.residualDeg : LaunchMaps1D.residualFromBearingDeg(cell, x, y);
            return Math.atan2(cell.y - y, cell.x - x) + Math.toRadians(res);
        };
    }

    private static List<LaunchGrid.Point> buildGrid(HiveTarget cell, HiveRoute.Params p) {
        List<LaunchGrid.Point> pts = LaunchGrid.generate(cell, PITCH_IN, ANGLE_LIMIT_DEG, TargetLock.MIN_DISTANCE_IN, FieldGeometry.HALF_IN - WALL_MARGIN_IN, aimFor(cell), p);
        LaunchGrid.order(pts, START_X_IN, START_Y_IN);
        return pts;
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Launch Grid Tuner", hardwareMap);
        try {
            runTuner();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    // ---- per-spot results ----
    private List<LaunchGrid.Point> pts = new ArrayList<>();
    private char[] status = new char[0];          // ' ' not done, 'G' good, 'N' no shot
    private double[] angleTrim = new double[0];   // degrees, positive = aim left (counterclockwise)
    private double[] speedTrim = new double[0];   // ticks/s added to the launch map's speed
    private int[] salvos = new int[0];
    private double[] flownHeadingDeg = new double[0];
    private double[] donePoseX = new double[0], donePoseY = new double[0];
    private double[] doneSpeed = new double[0];
    // the nectar pass (2026-12-04)
    private double[] nectarDelta = new double[0];       // ticks/s added to the spot's pollen speed for a nectar
    private int[] nectarSalvos = new int[0];
    private double[] doneNectarSpeed = new double[0];   // NaN: no nectar salvo was fired at the spot
    private boolean nectarMode = false;
    private int logNectar = 0;
    private double logNectarDelta = 0.0;

    // ---- the retest plan: which spots of the full grid are visited (RETEST_SPOTS) and the extra ones (EXTRA_SPOTS) ----
    private List<LaunchGrid.Point> fullPts = new ArrayList<>();
    private int[] spotNo = new int[0];          // the number of each visited spot in the full grid (101, 102, ... for the extras)
    private String planNote = "";
    private String planSig = "";

    private int no(int i) {
        return i >= 0 && i < spotNo.length ? spotNo[i] : i + 1;
    }

    /** RETEST_SPOTS when it is set; otherwise the cell's default sweep (NEAR_SPOTS / FAR_SPOTS). */
    private static String spotList(HiveTarget cell) {
        if (RETEST_SPOTS != null && !RETEST_SPOTS.trim().isEmpty()) return RETEST_SPOTS;
        String list = cell == HiveTarget.BLUE_AUDIENCE ? FAR_SPOTS : NEAR_SPOTS;
        return list == null ? "" : list;
    }

    /** The extra spots: the cell's own with the default sweep (not with a RETEST_SPOTS list), then EXTRA_SPOTS. */
    private static String extraList(HiveTarget cell) {
        boolean retest = RETEST_SPOTS != null && !RETEST_SPOTS.trim().isEmpty();
        String own = retest ? "" : cell == HiveTarget.BLUE_AUDIENCE ? FAR_EXTRA_SPOTS : NEAR_EXTRA_SPOTS;
        String more = EXTRA_SPOTS == null ? "" : EXTRA_SPOTS.trim();
        own = own == null ? "" : own.trim();
        return own.isEmpty() ? more : more.isEmpty() ? own : own + ";" + more;
    }

    /** Applies the spot list (RETEST_SPOTS, or the cell's default sweep) and the extra spots to the full grid: sets pts, spotNo and planNote (and the results when the plan changed). */
    private void applyPlan(HiveTarget cell, HiveRoute.Params p) {
        if (FREE_MODE) {
            runCell = cell;
            pts = new ArrayList<>();
            List<Integer> rn = new ArrayList<>();
            StringBuilder rnote = new StringBuilder();
            List<double[]> rtrim = new ArrayList<>();   // the optional angle and speed trims of each revisit spot (2026-12-09)
            String revisit = cell == HiveTarget.BLUE_AUDIENCE ? REVISIT_SPOTS_FAR : REVISIT_SPOTS_NEAR;
            if (revisit != null) for (String tok : revisit.split(";")) {
                String t = tok.trim();
                if (t.isEmpty()) continue;
                try {
                    String[] xy = t.split(",");
                    pts.add(LaunchGrid.spotAt(Double.parseDouble(xy[0].trim()), Double.parseDouble(xy[1].trim()), cell, aimFor(cell)));
                    rtrim.add(new double[] {xy.length > 2 ? Double.parseDouble(xy[2].trim()) : 0.0, xy.length > 3 ? Double.parseDouble(xy[3].trim()) : 0.0});
                    rn.add(MARK_NUMBER_BASE + rn.size() + 1);
                } catch (RuntimeException e) {
                    rnote.append("cannot read the revisit spot \"").append(t).append("\"; ");
                }
            }
            spotNo = new int[rn.size()];
            for (int i = 0; i < spotNo.length; i++) spotNo[i] = rn.get(i);
            planNote = (pts.isEmpty() ? "FREE MODE: no planned spots" : "FREE MODE: " + pts.size() + " REVISIT spots (REVISIT_SPOTS_" + (cell == HiveTarget.BLUE_AUDIENCE ? "FAR" : "NEAR") + "), then marked points") + (rnote.length() > 0 ? " | " + rnote : "");
            String sig = cell + "|FREE|" + revisit;
            if (!sig.equals(planSig)) {
                planSig = sig;
                resetResults();
                for (int i = 0; i < rtrim.size() && i < pts.size(); i++) {
                    angleTrim[i] = rtrim.get(i)[0];
                    speedTrim[i] = rtrim.get(i)[1];
                }
            }
            return;
        }
        StringBuilder note = new StringBuilder();
        final String list = spotList(cell), extras = extraList(cell);
        java.util.Set<Integer> want = LaunchGrid.parseSpotList(list, fullPts.size(), note);
        List<LaunchGrid.Point> out = new ArrayList<>();
        List<Integer> nums = new ArrayList<>();
        for (int i = 0; i < fullPts.size(); i++) {
            if (want == null || want.contains(i + 1)) {
                out.add(fullPts.get(i));
                nums.add(i + 1);
            }
        }
        if (!extras.isEmpty()) {
            int k = 0;
            for (String tok : extras.split(";")) {
                String t = tok.trim();
                if (t.isEmpty()) continue;
                k++;
                try {
                    String[] xy = t.split(",");
                    double x = Double.parseDouble(xy[0].trim()), y = Double.parseDouble(xy[1].trim());
                    LaunchGrid.Verdict v = LaunchGrid.check(x, y, cell, ANGLE_LIMIT_DEG, TargetLock.MIN_DISTANCE_IN, FieldGeometry.HALF_IN - WALL_MARGIN_IN, aimFor(cell), p);
                    if (v == LaunchGrid.Verdict.VALID) {
                        out.add(LaunchGrid.spotAt(x, y, cell, aimFor(cell)));
                        nums.add(100 + k);
                    } else {
                        note.append(String.format(Locale.US, "extra (%.1f, %.1f) left out: %s; ", x, y, v));
                    }
                } catch (RuntimeException e) {
                    note.append("cannot read the extra spot \"").append(t).append("\"; ");
                }
            }
        }
        pts = out;
        spotNo = new int[nums.size()];
        for (int i = 0; i < spotNo.length; i++) spotNo[i] = nums.get(i);
        planNote = note.toString();
        String sig = cell + "|" + list + "|" + extras + "|" + out.size() + "|" + fullPts.size();
        if (!sig.equals(planSig)) {
            planSig = sig;
            resetResults();
        }
    }

    private void resetResults() {
        int n = pts.size();
        status = new char[n];
        java.util.Arrays.fill(status, ' ');
        angleTrim = new double[n];
        speedTrim = new double[n];
        salvos = new int[n];
        flownHeadingDeg = new double[n];
        donePoseX = new double[n];
        donePoseY = new double[n];
        doneSpeed = new double[n];
        nectarDelta = new double[n];
        nectarSalvos = new int[n];
        doneNectarSpeed = new double[n];
        java.util.Arrays.fill(doneNectarSpeed, Double.NaN);
    }

    /** Moves the flywheel position servo for the pass (nectar = true: the nectar position) and says so in the log. A launch waits until the servo has settled. */
    private void setNectarMode(Mechanisms mechanisms, boolean nectar, String why) {
        nectarMode = nectar;
        if (mechanisms.flywheelPosition != null && mechanisms.flywheelPosition.isConfigured()) {
            mechanisms.flywheelPosition.set(nectar ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);
        } else {
            RunLog.event("NECTAR PASS: the flywheel position servo is not configured here: the position is NOT commanded");
        }
        RunLog.event("PASS " + (nectar ? "NECTAR" : "POLLEN") + " (" + why + ")");
    }

    /** The cell of this run, for the start speed (set at INIT and at Start). */
    private static HiveTarget runCell = HiveTarget.BLUE_REAR;

    /** The START speed of a spot (2026-12-08 late): the 2-D grid's there (START_FROM_GRID, where it has values), else the 1-D speed map's. Only a start: the speed that scored is the result. */
    private static double mapSpeed(LaunchGrid.Point p) {
        LaunchGridMap.Result g = START_FROM_GRID ? LaunchGridMap.lookup(runCell, p.x, p.y) : null;
        return g != null && g.hasValues() && g.speed > 0.0 ? g.speed : LaunchMaps1D.speedFor(p.distanceIn) + LaunchLaw.SPEED_OFFSET;   // both include the offset, as the competition opmodes
    }

    private void runTuner() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        FtcDashboard dashboard = FtcDashboard.getInstance();
        HiveRoute.Params params = routeParams();

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose());
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE);
        mechanisms.setUseLaunchMap(false);          // this opmode sets the speed itself
        mechanisms.setAutoStopAfterSalvo(false);    // the flywheel stays on between launches
        mechanisms.setBlueAlliance(true);           // the assumed alliance (2026-11-12): blue; its usual start is against the rear wall
        mechanisms.setIntakeAlwaysOn(true);         // IN whatever the count, as in the TeleOp (the 2026-11-12 run had it OFF: nothing turned it on)

        boolean far = START_WITH_FAR;
        HiveTarget cell = cellFor(far);
        fullPts = buildGrid(cell, params);
        planSig = "";
        applyPlan(cell, params);

        while (!isStarted() && !isStopRequested()) {
            boolean changed = false;
            if (gamepad1.dpad_left && far) {
                far = false;
                changed = true;
            }
            if (gamepad1.dpad_right && !far) {
                far = true;
                changed = true;
            }
            if (changed) {
                cell = cellFor(far);
                fullPts = buildGrid(cell, params);
                planSig = "";
            }
            applyPlan(cell, params);   // RETEST_SPOTS and EXTRA_SPOTS can be edited in the Dashboard during INIT
            drive.updatePoseEstimate();
            if (mechanisms.counter != null) mechanisms.counter.update();   // reads only; nothing moves in INIT
            Pose2d p = drive.getPose();
            Pose2d want = startPose();
            boolean poseOk = Math.hypot(p.position.x - want.position.x, p.position.y - want.position.y) < 1.5;
            telemetry.addData("Cell (D-pad left = NEAR, right = FAR)", "%s: %s, %d spots (pitch %.0f in, angle limit %.0f deg)", far ? "FAR" : "NEAR", cell, pts.size(), PITCH_IN, ANGLE_LIMIT_DEG);
            telemetry.addData("Start pose to use", "X %.1f, Y %.2f in, heading %.0f deg", want.position.x, want.position.y, Math.toDegrees(want.heading.toDouble()));
            telemetry.addData("Pinpoint pose", "%.1f, %.1f, %.0f deg   %s", p.position.x, p.position.y, p.heading.toDegrees(), poseOk ? "OK" : "WARNING: not at the start pose");
            telemetry.addData("Mechanisms present", mechanisms.describe());
            StringBuilder visit = new StringBuilder();
            for (int i = 0; i < spotNo.length; i++) visit.append(i == 0 ? "" : ",").append(spotNo[i]);
            telemetry.addData("Will visit (NEAR_SPOTS / FAR_SPOTS, or RETEST_SPOTS; and the extras, in the Dashboard)", "%d spots, of the full grid's %d: %s", pts.size(), fullPts.size(), visit);
            if (!planNote.isEmpty()) telemetry.addData("Plan notes", planNote);
            telemetry.addData("Starts at", "number %d (START_INDEX %d in the list above)", no(Math.min(START_INDEX, Math.max(0, pts.size() - 1))), START_INDEX);
            telemetry.addLine(EntryCounter.CS5_PRESENT
                    ? "Data: each FIRE line logs the slot counter's count and the CS5 entry count; CS5 starts at Start (keep the intake EMPTY for the first second: CS5 takes its empty level then)."
                    : "Data: each FIRE line logs the slot counter's count (CS5 is switched off, so there is no entry count).");
            if (FREE_MODE) telemetry.addLine("FREE MODE (FREE_MODE true): no planned spots. After Start drive by hand, HOLD LB + press A to add a point where the robot is, Y fire, D-pad trim, A take it (B no shot). Then the next place.");
            telemetry.addLine("Place the robot at the start pose and keep still while the Pinpoint calibrates. Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        mechanisms.setOpenCell(cell);
        runCell = cell;
        RunLog.started();
        if (mechanisms.flywheelPosition != null && mechanisms.flywheelPosition.isConfigured()) mechanisms.flywheelPosition.set(FlywheelPosition.Element.POLLEN);
        RunLog.event(String.format(Locale.US, "SETUP launch grid for %s (%s), %d spots, pitch %.0f in, angle limit %.0f deg, min distance %.0f in, start pose (%.1f, %.1f, %.0f deg), %s",
                cell, far ? "FAR" : "NEAR", pts.size(), PITCH_IN, ANGLE_LIMIT_DEG, TargetLock.MIN_DISTANCE_IN, START_X_IN, START_Y_IN, START_HEADING_DEG, mechanisms.describe())
                + String.format(Locale.US, " | SWEEP: visiting %d spots, of the full grid's %d (spots \"%s\"%s, extra spots \"%s\") %s", pts.size(), fullPts.size(), spotList(cell),
                RETEST_SPOTS != null && !RETEST_SPOTS.trim().isEmpty() ? " from RETEST_SPOTS" : " the default sweep", extraList(cell), planNote));
        StringBuilder list = new StringBuilder("GRID SPOTS in visiting order:");
        for (int i = 0; i < pts.size(); i++) {
            LaunchGrid.Point q = pts.get(i);
            list.append(String.format(Locale.US, " %d(%.1f,%.1f,%.1fdeg,%.1fin%s)", no(i), q.x, q.y, Math.toDegrees(q.headingRad), q.distanceIn, q.slid ? ",slid" : ""));
        }
        RunLog.event(list.toString());
        RunLog.setSampler("x,y,hdg_deg,target_hdg_deg,spot,state,angle_trim_deg,speed_trim,grid_setpoint,nectar_pass,nectar_delta," + Mechanisms.SAMPLE_COLUMNS, 200,
                () -> String.format(Locale.US, "%.1f,%.1f,%.1f,%.1f,%d,%s,%.1f,%.0f,%.0f,%d,%.0f,%s", logX, logY, logHeadingDeg, logTargetHeadingDeg, logPoint, logState, logAngleTrim,
                        logSpeedTrim, logSetpoint, logNectar, logNectarDelta, mechanisms.sampleRow()));

        int idx = Math.max(0, Math.min(START_INDEX, pts.size() - 1));
        State state = State.DRIVING;
        boolean finished = pts.isEmpty();
        boolean spinning = true;
        List<Pose2d> legs = new ArrayList<>();
        List<Boolean> legIsVia = new ArrayList<>();
        int legIdx = 0;
        String routeNote = "no route yet";
        boolean blocked = false;
        DriveToPose current = null;
        DriveToPose reaim = null;
        double reaimTarget = 0.0, reaimFrom = 0.0;
        ElapsedTime reaimClock = new ElapsedTime();
        boolean planned = false;
        String notice = "";
        long noticeUntilNs = 0L;
        boolean backDown = false, reseeded = false;
        ElapsedTime backHold = new ElapsedTime();
        boolean lbWas = false, lbChord = false;   // the left bumper: a tap is the nectar pass, held with A or X it marks or removes a point (2026-12-07)
        int markCount = FREE_MODE ? pts.size() : 0;   // marked points are numbered after the revisit spots
        int lastTaken = -1;   // the spot A took last: a left bumper tap right after reopens it for its nectar pass (2026-12-09)

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPose();
            TelemetryPacket packet = new TelemetryPacket();
            LaunchGrid.Point pt = pts.isEmpty() ? null : pts.get(idx);
            boolean deadMan = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL;

            // ---- MARK A POINT HERE (left bumper held + A) and remove it again (left bumper held + X) ----
            boolean aEdge = gamepad1.aWasPressed(), xEdge = gamepad1.xWasPressed();
            boolean lb = gamepad1.left_bumper;
            if (lb && !lbWas) lbChord = false;
            if (lb && aEdge) {
                aEdge = false;
                lbChord = true;
                if (nectarMode) setNectarMode(mechanisms, false, "a point was marked");
                double mx = pose.position.x, my = pose.position.y;
                LaunchGrid.Verdict verdict = LaunchGrid.check(mx, my, cell, ANGLE_LIMIT_DEG, TargetLock.MIN_DISTANCE_IN, FieldGeometry.HALF_IN - WALL_MARGIN_IN, aimFor(cell), params);
                LaunchGrid.Point np = LaunchGrid.spotAt(mx, my, cell, aimFor(cell));
                int at = finished || pts.isEmpty() ? pts.size() : idx;
                markCount++;
                lastTaken = -1;   // the spot numbers moved or the operator went back: no reopen
                insertSpot(at, np, MARK_NUMBER_BASE + markCount);
                idx = at;
                finished = false;
                pt = np;
                state = State.AT_POINT;
                planned = false;
                current = null;
                legs.clear();
                legIsVia.clear();
                legIdx = 0;
                blocked = false;
                routeNote = "marked by hand";
                reaim = new DriveToPose(drive, new Pose2d(mx, my, np.headingRad)).withTolerance(1.0, REAIM_TOL_DEG).withMaxOutput(MARK_TURN_POWER).withTimeout(MARK_TURN_TIMEOUT_SEC).withStiction(true);
                reaimTarget = np.headingRad;
                reaimFrom = pose.heading.toDouble();
                reaimClock.reset();
                String rules = verdict == LaunchGrid.Verdict.VALID ? "inside the grid's rules" : "OUTSIDE the grid's rules (" + verdict + "), kept anyway";
                notice = String.format(Locale.US, "MARKED spot %d at (%.1f, %.1f), %.1f in from %s, %s: turning to the aim %.1f deg (LB + X removes it)", no(idx), mx, my, np.distanceIn, cell, rules, Math.toDegrees(np.headingRad));
                noticeUntilNs = System.nanoTime() + 8_000_000_000L;
                RunLog.event(String.format(Locale.US, "MARK spot %d at (%.1f, %.1f, %.1f deg): %.1f in from %s, aim heading %.1f deg, launch map speed %.0f ticks/s, %s; put in front of position %d of %d",
                        no(idx), mx, my, pose.heading.toDegrees(), np.distanceIn, cell, Math.toDegrees(np.headingRad), mapSpeed(np), rules, idx + 1, pts.size()));
            }
            if (lb && xEdge) {
                xEdge = false;
                lbChord = true;
                if (pt != null && !finished && spotNo[idx] > MARK_NUMBER_BASE && status[idx] == ' ' && salvos[idx] == 0 && nectarSalvos[idx] == 0) {
                    if (nectarMode) setNectarMode(mechanisms, false, "a marked point was removed");
                    RunLog.event("MARK removed: spot " + no(idx));
                    lastTaken = -1;   // the spot numbers moved or the operator went back: no reopen
                    removeSpot(idx);
                    current = null;
                    reaim = null;
                    planned = false;
                    if (pts.isEmpty()) {
                        idx = 0;
                        finished = true;
                        pt = null;
                        drive.stop();
                    } else {
                        idx = Math.min(idx, pts.size() - 1);
                        pt = pts.get(idx);
                        state = State.DRIVING;
                    }
                    notice = "The marked point was removed";
                } else {
                    notice = "LB + X removes only a marked spot that has no salvo or result yet";
                }
                noticeUntilNs = System.nanoTime() + 5_000_000_000L;
            }
            boolean lbTap = !lb && lbWas && !lbChord;
            lbWas = lb;

            // at the spot: arrived by the auto drive, or by hand to within HERE_IN of it
            boolean here = pt != null && !finished && (state == State.AT_POINT || Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < HERE_IN);

            // ---- controls that change the spot ----
            if (pt != null && !finished) {
                boolean aPressed = aEdge, bPressed = gamepad1.bWasPressed();
                if (aPressed && !here) {
                    aPressed = false;
                    notice = "A ignored: the robot is not at spot " + no(idx) + " yet: HOLD the RIGHT TRIGGER to drive there (B = no shot from here, X = back)";
                    noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                    RunLog.event("A ignored: the robot is not at spot " + no(idx) + " (B says no shot from here, X goes back)");
                }
                if (aPressed || bPressed) {
                    boolean noShot = bPressed && !aPressed;
                    status[idx] = noShot ? 'N' : 'G';
                    flownHeadingDeg[idx] = Math.toDegrees(pt.headingRad) + angleTrim[idx];
                    donePoseX[idx] = pose.position.x;
                    donePoseY[idx] = pose.position.y;
                    doneSpeed[idx] = mapSpeed(pt) + speedTrim[idx];
                    doneNectarSpeed[idx] = !noShot && nectarSalvos[idx] > 0 ? doneSpeed[idx] + nectarDelta[idx] : Double.NaN;
                    RunLog.event(resultLine(idx, pose));
                    lastTaken = noShot ? -1 : idx;
                    if (nectarMode) setNectarMode(mechanisms, false, "the spot is done");
                    int next = idx + 1;
                    if (next >= pts.size()) {
                        finished = true;
                        current = null;
                        reaim = null;
                        drive.stop();
                        RunLog.event(FREE_MODE ? "POINT DONE: drive to the next place and mark it (LB hold + A)" : "GRID COMPLETE: every spot visited");
                    } else {
                        if (CARRY_TRIMS && status[next] == ' ') {
                            angleTrim[next] = angleTrim[idx];
                            speedTrim[next] = speedTrim[idx];
                        }
                        idx = next;
                        state = State.DRIVING;
                        planned = false;
                        current = null;
                        reaim = null;
                        pt = pts.get(idx);
                    }
                } else if (xEdge && idx > 0) {
                    if (nectarMode) setNectarMode(mechanisms, false, "back one spot");
                    idx--;
                    state = State.DRIVING;
                    planned = false;
                    current = null;
                    reaim = null;
                    pt = pts.get(idx);
                    RunLog.event("BACK to spot " + no(idx));
                    lastTaken = -1;   // the spot numbers moved or the operator went back: no reopen
                }
            }
            if (pt != null) {
                // speed trim (always) and angle trim (turns the robot when it is at the spot)
                if (lbTap && !nectarMode && lastTaken >= 0 && status[lastTaken] == 'G'
                        && (finished || (idx == lastTaken + 1 && status[idx] == ' ' && salvos[idx] == 0 && nectarSalvos[idx] == 0))) {
                    // 2026-12-09 (the 22:58 run: A took spot 201, then the nectar pass was started on the taken point and Y did nothing):
                    // a tap right after A reopens the point just taken for its nectar pass; A takes it again with the nectar result.
                    idx = lastTaken;
                    pt = pts.get(idx);
                    finished = false;
                    current = null;
                    reaim = null;
                    planned = false;
                    drive.stop();
                    state = Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < HERE_IN ? State.AT_POINT : State.DRIVING;
                    lastTaken = -1;
                    RunLog.event(String.format(Locale.US, "REOPEN spot %d for its nectar pass (A had taken it; A takes it again with the nectar result)%s",
                            no(idx), state == State.AT_POINT ? "" : ": the robot is away from it, hold the right trigger to drive back"));
                }
                if (lbTap) {
                    setNectarMode(mechanisms, !nectarMode, nectarMode ? "left bumper" : "left bumper, spot " + no(idx));
                    if (nectarMode && NECTAR_DELTA_FROM_FIT && nectarSalvos[idx] == 0 && nectarDelta[idx] == 0.0) {
                        nectarDelta[idx] = Math.max(0.0, Math.round((NECTAR_DELTA_A + NECTAR_DELTA_PER_IN * pt.distanceIn) / SPEED_STEP) * SPEED_STEP);
                        RunLog.event(String.format(Locale.US, "NECTAR DELTA start %+.0f ticks/s from the fit at %.1f in (nectar speed %.0f)", nectarDelta[idx], pt.distanceIn,
                                mapSpeed(pt) + speedTrim[idx] + nectarDelta[idx]));
                    }
                    notice = nectarMode ? "NECTAR pass: load a nectar; D-pad up / down trim its speed, the aim is locked to the pollen aim; Y fires; left bumper = back to pollen" : "POLLEN pass";
                    noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                }
                if (gamepad1.dpadUpWasPressed()) {
                    if (nectarMode) nectarDelta[idx] += SPEED_STEP;
                    else speedTrim[idx] += SPEED_STEP;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    if (nectarMode) nectarDelta[idx] -= SPEED_STEP;
                    else speedTrim[idx] -= SPEED_STEP;
                }
                boolean trimmed = false;
                boolean leftPressed = gamepad1.dpadLeftWasPressed(), rightPressed = gamepad1.dpadRightWasPressed();
                if ((leftPressed || rightPressed) && nectarMode) {
                    notice = "AIM LOCKED in the nectar pass (only its speed is trimmed): left bumper goes back to the pollen pass";
                    noticeUntilNs = System.nanoTime() + 4_000_000_000L;
                } else {
                    if (leftPressed) {
                        angleTrim[idx] = Math.min(MAX_ANGLE_TRIM_DEG, angleTrim[idx] + ANGLE_STEP_DEG);
                        trimmed = true;
                    }
                    if (rightPressed) {
                        angleTrim[idx] = Math.max(-MAX_ANGLE_TRIM_DEG, angleTrim[idx] - ANGLE_STEP_DEG);
                        trimmed = true;
                    }
                }
                if (trimmed && here && !deadMan) {
                    double target = pt.headingRad + Math.toRadians(angleTrim[idx]);
                    reaim = new DriveToPose(drive, new Pose2d(pose.position.x, pose.position.y, target)).withTolerance(1.0, REAIM_TOL_DEG).withMaxOutput(REAIM_POWER).withTimeout(2.5).withStiction(true);
                    reaimTarget = target;
                    reaimFrom = pose.heading.toDouble();
                    reaimClock.reset();
                    RunLog.event(String.format(Locale.US, "TRIM spot %d: angle %+.1f deg, speed %+.0f ticks/s (aim heading %.1f deg)", no(idx), angleTrim[idx], speedTrim[idx], Math.toDegrees(target)));
                }
            }

            // ---- the mechanisms ----
            mechanisms.setManualOuttake(gamepad1.left_trigger > TRIGGER_THRESHOLD);
            if (gamepad1.backWasPressed()) mechanisms.clearPusherStall();
            if (gamepad1.back) {
                if (!backDown) {
                    backDown = true;
                    reseeded = false;
                    backHold.reset();
                }
                if (!reseeded && backHold.seconds() >= RESEED_HOLD_SEC) {
                    drive.setPose(startPose());
                    reseeded = true;
                    RunLog.event("POSE reseeded to the start pose");
                }
            } else {
                backDown = false;
            }
            boolean yEdge = gamepad1.yWasPressed();
            if (yEdge && !(pt != null && here)) {
                // 2026-12-09: Y used to be ignored without a word (the 22:58 run's nectar pass on a taken point)
                String why = pt == null || finished ? "no spot is open (the last one was taken with A): mark a point (LB hold + A), or tap the left bumper right after A for that spot's nectar pass"
                        : "the robot is not at spot " + no(idx) + ": hold the right trigger to drive there";
                notice = "Y ignored: " + why;
                noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                RunLog.event("Y ignored: " + why + (nectarMode ? " (nectar pass)" : ""));
            }
            if (pt != null && yEdge && here) {
                if (nectarMode) nectarSalvos[idx]++;
                else salvos[idx]++;
                int salvoNo = salvos[idx] + nectarSalvos[idx];
                RunLog.event(String.format(Locale.US, "FIRE spot %d salvo %d%s: pose (%.1f, %.1f, %.1f deg), aim heading %.1f deg (trim %+.1f), %.1f in from %s, setpoint %.0f (map %.0f, trim %+.0f)",
                        no(idx), salvoNo, nectarMode ? " NECTAR (nectar salvo " + nectarSalvos[idx] + ", delta " + String.format(Locale.US, "%+.0f", nectarDelta[idx]) + ")" : "", pose.position.x, pose.position.y, pose.heading.toDegrees(),
                        Math.toDegrees(pt.headingRad) + angleTrim[idx], angleTrim[idx],
                        cell.distanceFrom(pose), cell, mapSpeed(pt) + speedTrim[idx] + (nectarMode ? nectarDelta[idx] : 0.0), mapSpeed(pt), speedTrim[idx])
                        + String.format(Locale.US, " | the slot counter holds %d", mechanisms.getHeldCount())
                        + (EntryCounter.CS5_PRESENT ? String.format(Locale.US, ", the CS5 entry count %d", mechanisms.getHeldByEntries()) : ", CS5 is switched off (no entry count)"));   // the CS2 launch sensor, whose line used to follow, was deleted 2026-12-05
                mechanisms.requestLaunch();
            }

            // ---- the drive ----
            String driveMode = "idle";
            boolean auto = deadMan && !finished && pt != null;
            if (auto) {
                reaim = null;
                double targetH = pt.headingRad + Math.toRadians(angleTrim[idx]);
                double headingErrDeg = Math.abs(Math.toDegrees(Rotation2d.normalize(targetH - pose.heading.toDouble())));
                boolean atSpot = Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < 1.5 && headingErrDeg < 3.0;
                if (state == State.AT_POINT && atSpot && !planned) {
                    drive.stop();
                    driveMode = "at the spot";
                } else {
                    if (!planned) {
                        // plan from where the robot is
                        legs.clear();
                        legIsVia.clear();
                        legIdx = 0;
                        blocked = false;
                        current = null;
                        double h0 = pose.heading.toDouble();
                        if (Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < 1.0) {
                            legs.add(new Pose2d(pt.x, pt.y, targetH));
                            legIsVia.add(false);
                            routeNote = "at the spot: settling the heading";
                        } else {
                            HiveRoute.Plan plan = HiveRoute.plan(pose.position.x, pose.position.y, h0, pt.x, pt.y, params);
                            if (plan.ok) {
                                double[][] w = plan.waypoints;
                                for (int k = 1; k < w.length; k++) {
                                    boolean last = k == w.length - 1;
                                    double h = last ? targetH : Math.atan2(w[k + 1][1] - w[k][1], w[k + 1][0] - w[k][0]);
                                    legs.add(new Pose2d(w[k][0], w[k][1], h));
                                    legIsVia.add(!last);
                                }
                                routeNote = "route: " + plan.description;
                            } else if (LaunchGrid.straightHopClear(pose.position.x, pose.position.y, h0, pt.x, pt.y, targetH, FieldGeometry.HALF_IN - WALL_MARGIN_IN, params)) {
                                legs.add(new Pose2d(pt.x, pt.y, targetH));
                                legIsVia.add(false);
                                routeNote = "DIRECT hop (the router refused: " + plan.refusal + ")";
                            } else if (FORCE_DRIVE) {
                                legs.add(new Pose2d(pt.x, pt.y, targetH));
                                legIsVia.add(false);
                                routeNote = "FORCED straight drive, NOT checked against the supports or flower stands (the router refused: " + plan.refusal + "): watch it, let go of the trigger to stop";
                            } else {
                                blocked = true;
                                routeNote = "BLOCKED: " + plan.refusal + " and a straight hop is not clear: drive by hand";
                            }
                        }
                        planned = true;
                        state = State.DRIVING;
                        RunLog.event(String.format(Locale.US, "DRIVE to spot %d (%.1f, %.1f) from (%.1f, %.1f, %.0f deg): %s", no(idx), pt.x, pt.y, pose.position.x, pose.position.y,
                                pose.heading.toDegrees(), routeNote));
                    }
                    if (blocked) {
                        drive.stop();
                        driveMode = "blocked";
                    } else if (legIdx < legs.size()) {
                        if (current == null) {
                            current = new DriveToPose(drive, legs.get(legIdx)).withMaxOutput(HOP_POWER).withDistanceTimeout(1.0, 22.0, 1.5, 0.5, 8.0).withStiction(true);
                            if (legIsVia.get(legIdx)) current.withTolerance(3.0, 12.0).withSettle(0.0);
                        }
                        if (!current.run(packet)) {
                            current = null;
                            legIdx++;
                        }
                        driveMode = "auto leg " + Math.min(legIdx + 1, legs.size()) + "/" + legs.size();
                    }
                    if (!blocked && legIdx >= legs.size()) {
                        state = State.AT_POINT;
                        drive.stop();
                        RunLog.event(String.format(Locale.US, "ARRIVED at spot %d: pose (%.1f, %.1f, %.1f deg) for (%.1f, %.1f, %.1f deg)", no(idx), pose.position.x, pose.position.y,
                                pose.heading.toDegrees(), pt.x, pt.y, Math.toDegrees(pt.headingRad) + angleTrim[idx]));
                        legs.clear();
                        legIsVia.clear();
                        legIdx = 0;
                        planned = false;
                    }
                }
            } else {
                // the trigger is up (or there is nothing to drive to): an auto leg stops and is planned again from wherever the robot is on the next press
                if (planned) RunLog.event("DRIVE paused: the trigger was released");
                current = null;
                legs.clear();
                legIsVia.clear();
                legIdx = 0;
                planned = false;
                blocked = false;
                if (reaim != null && sticksMoved) reaim = null;
                if (reaim != null) {
                    if (!reaim.run(packet)) {
                        reaim = null;
                        double endErr = Math.toDegrees(Rotation2d.normalize(reaimTarget - pose.heading.toDouble()));
                        double turned = Math.toDegrees(Rotation2d.normalize(pose.heading.toDouble() - reaimFrom));
                        double asked = Math.toDegrees(Rotation2d.normalize(reaimTarget - reaimFrom));
                        boolean ok = Math.abs(endErr) <= Math.max(REAIM_TOL_DEG, 0.25) + 0.15;
                        notice = String.format(Locale.US, "RE-AIM %s: asked %+.2f deg, turned %+.2f deg, %.2f deg left, %.1f s", ok ? "OK" : "STUCK", asked, turned, endErr, reaimClock.seconds());
                        noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                        RunLog.event(notice);
                    }
                    driveMode = "turning to the trimmed aim";
                } else {
                    double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                    drive.setDrivePowers(new PoseVelocity2d(
                            new Vector2d(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale),
                            -gamepad1.right_stick_x * TURN_SCALE * scale));
                    driveMode = sticksMoved ? "by hand" : "idle";
                }
            }

            // ---- the speed and the mechanisms update ----
            double setpoint = 0.0;
            double targetHeadingDeg = Double.NaN;
            if (pt != null) {
                setpoint = Math.max(0.0, mapSpeed(pt) + speedTrim[idx] + (nectarMode ? nectarDelta[idx] : 0.0));
                targetHeadingDeg = Math.toDegrees(pt.headingRad) + angleTrim[idx];
                mechanisms.setManualSetpoint(setpoint);
            }
            mechanisms.setSpinRequested(spinning);
            mechanisms.update(pose);
            RunLog.tick();

            logX = pose.position.x;
            logY = pose.position.y;
            logHeadingDeg = pose.heading.toDegrees();
            logTargetHeadingDeg = targetHeadingDeg;
            logPoint = pt == null ? 0 : no(idx);
            logState = finished ? "finished" : state.name();
            logAngleTrim = pt == null ? 0.0 : angleTrim[idx];
            logSpeedTrim = pt == null ? 0.0 : speedTrim[idx];
            logSetpoint = setpoint;
            logNectar = nectarMode ? 1 : 0;
            logNectarDelta = pt == null ? 0.0 : nectarDelta[idx];

            // ---- the screen ----
            if (pt != null && !finished && state != State.AT_POINT && !here) telemetry.addLine("*** HOLD THE RIGHT TRIGGER to drive to spot " + no(idx) + " (nothing moves by itself) ***");
            if (System.nanoTime() < noticeUntilNs) telemetry.addLine("*** " + notice + " ***");
            if (FREE_MODE && (pt == null || finished)) telemetry.addLine("FREE MODE: drive by hand to a place, HOLD LB + press A to add a point there (it turns to the start aim)");
            if (pt != null) {
                telemetry.addData("Spot", "%d%s (%d of %d to visit) at (%.1f, %.1f)%s   %.1f in from %s   %s", no(idx), no(idx) > MARK_NUMBER_BASE ? " MARKED" : "", idx + 1, pts.size(), pt.x, pt.y, pt.slid ? " (slid off a wall)" : "", pt.distanceIn, cell,
                        finished ? (FREE_MODE ? "DONE: mark the next point" : "GRID COMPLETE") : state == State.AT_POINT ? "AT THE SPOT" : "hold RIGHT TRIGGER to drive here");
                telemetry.addData("Route", routeNote);
                telemetry.addData("Aim", "heading %.1f deg = geometric aim %.1f %+.1f trim; robot is at %.1f (error %.1f)", targetHeadingDeg, Math.toDegrees(pt.headingRad), angleTrim[idx],
                        pose.heading.toDegrees(), Math.toDegrees(Rotation2d.normalize(Math.toRadians(targetHeadingDeg) - pose.heading.toDouble())));
                telemetry.addData("Pass (left bumper)", nectarMode ? "NECTAR: servo at the nectar position, aim LOCKED, D-pad up / down trim the nectar delta" : "POLLEN (left bumper = the nectar pass at this spot)");
                telemetry.addData("Speed", "%.0f ticks/s = map %.0f %+.0f trim%s   (fly_vel %.0f)", setpoint, mapSpeed(pt), speedTrim[idx], nectarMode || nectarSalvos[idx] > 0 ? String.format(Locale.US, " %+.0f nectar delta", nectarDelta[idx]) : "", mechanisms.flywheel == null ? 0.0 : mechanisms.flywheel.getVelocity());
                telemetry.addData("Salvos here", "pollen %d%s, nectar %d   status %s", salvos[idx], salvos[idx] == 0 ? " (none yet)" : "", nectarSalvos[idx], status[idx] == 'G' ? "GOOD" : status[idx] == 'N' ? "NO SHOT" : "not done");
            }
            StringBuilder row = new StringBuilder();
            for (int i = 0; i < pts.size(); i++) {
                char c = status[i] == ' ' ? '.' : status[i];
                row.append(i == idx ? "[" + c + "]" : String.valueOf(c));
            }
            telemetry.addData("Progress (G good, N no shot)", row.toString());
            telemetry.addData("Drive", driveMode);
            telemetry.addData("Pose x / y (in), heading (deg)", "%.1f / %.1f / %.1f", pose.position.x, pose.position.y, pose.heading.toDegrees());
            mechanisms.log(telemetry);
            telemetry.addLine("RT hold drive, Y fire, A next, B no shot, X back, D-pad up/down speed, left/right aim, LB tap pollen / nectar pass, LB hold + A mark a point here, LB hold + X remove it, LT outtake, Back clear fault (hold = reseed pose)");
            telemetry.update();
            dashboard.sendTelemetryPacket(packet);
        }
        RunLog.event(tableText());
        RunLog.event(nectarTableText());
        if (nectarMode) setNectarMode(mechanisms, false, "the opmode is ending");
        drive.stop();
        mechanisms.setIntakeAlwaysOn(false);
        mechanisms.setIntakeRequested(false);
        mechanisms.setManualOuttake(false);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }

    // ---- marked spots (2026-12-07): the per-spot arrays grow and shrink with the list ----
    private static double[] insD(double[] a, int at, double v) {
        double[] b = new double[a.length + 1];
        System.arraycopy(a, 0, b, 0, at);
        b[at] = v;
        System.arraycopy(a, at, b, at + 1, a.length - at);
        return b;
    }

    private static int[] insI(int[] a, int at, int v) {
        int[] b = new int[a.length + 1];
        System.arraycopy(a, 0, b, 0, at);
        b[at] = v;
        System.arraycopy(a, at, b, at + 1, a.length - at);
        return b;
    }

    private static char[] insC(char[] a, int at, char v) {
        char[] b = new char[a.length + 1];
        System.arraycopy(a, 0, b, 0, at);
        b[at] = v;
        System.arraycopy(a, at, b, at + 1, a.length - at);
        return b;
    }

    private static double[] delD(double[] a, int at) {
        double[] b = new double[a.length - 1];
        System.arraycopy(a, 0, b, 0, at);
        System.arraycopy(a, at + 1, b, at, a.length - at - 1);
        return b;
    }

    private static int[] delI(int[] a, int at) {
        int[] b = new int[a.length - 1];
        System.arraycopy(a, 0, b, 0, at);
        System.arraycopy(a, at + 1, b, at, a.length - at - 1);
        return b;
    }

    private static char[] delC(char[] a, int at) {
        char[] b = new char[a.length - 1];
        System.arraycopy(a, 0, b, 0, at);
        System.arraycopy(a, at + 1, b, at, a.length - at - 1);
        return b;
    }

    /** Puts a spot with no results into the list at a position. */
    private void insertSpot(int at, LaunchGrid.Point p, int number) {
        pts.add(at, p);
        spotNo = insI(spotNo, at, number);
        status = insC(status, at, ' ');
        angleTrim = insD(angleTrim, at, 0.0);
        speedTrim = insD(speedTrim, at, 0.0);
        salvos = insI(salvos, at, 0);
        flownHeadingDeg = insD(flownHeadingDeg, at, 0.0);
        donePoseX = insD(donePoseX, at, 0.0);
        donePoseY = insD(donePoseY, at, 0.0);
        doneSpeed = insD(doneSpeed, at, 0.0);
        nectarDelta = insD(nectarDelta, at, 0.0);
        nectarSalvos = insI(nectarSalvos, at, 0);
        doneNectarSpeed = insD(doneNectarSpeed, at, Double.NaN);
    }

    /** Takes a spot out of the list again. */
    private void removeSpot(int at) {
        pts.remove(at);
        spotNo = delI(spotNo, at);
        status = delC(status, at);
        angleTrim = delD(angleTrim, at);
        speedTrim = delD(speedTrim, at);
        salvos = delI(salvos, at);
        flownHeadingDeg = delD(flownHeadingDeg, at);
        donePoseX = delD(donePoseX, at);
        donePoseY = delD(donePoseY, at);
        doneSpeed = delD(doneSpeed, at);
        nectarDelta = delD(nectarDelta, at);
        nectarSalvos = delI(nectarSalvos, at);
        doneNectarSpeed = delD(doneNectarSpeed, at);
    }

    private String resultLine(int i, Pose2d pose) {
        LaunchGrid.Point q = pts.get(i);
        return String.format(Locale.US, "GRID POINT %d of %d: spot (%.1f, %.1f)%s, %.1f in, %s%s", no(i), pts.size(), q.x, q.y, q.slid ? " slid" : "", q.distanceIn,
                status[i] == 'N' ? "NO SHOT possible" : String.format(Locale.US, "GOOD: speed %.0f ticks/s (map %.0f %+.0f trim), aim heading %.1f deg (geometric %.1f %+.1f trim)",
                        mapSpeed(q) + speedTrim[i], mapSpeed(q), speedTrim[i], Math.toDegrees(q.headingRad) + angleTrim[i], Math.toDegrees(q.headingRad), angleTrim[i]),
                String.format(Locale.US, ", %d salvo(s) fired%s%s, pose (%.1f, %.1f, %.1f deg)", salvos[i], salvos[i] == 0 && status[i] == 'G' ? " (UNVERIFIED)" : "", nectarText(i), pose.position.x, pose.position.y, pose.heading.toDegrees()));
    }

    /** The NECTAR segment of a GRID POINT line (after "salvo(s) fired", before ", pose"): the nectar speed, the delta to the pollen speed and the nectar salvos fired, or that it was not tested. */
    private String nectarText(int i) {
        if (status[i] == 'N') return "";
        if (nectarSalvos[i] == 0) return " | NECTAR not tested";
        return String.format(Locale.US, " | NECTAR speed %.0f ticks/s (pollen %.0f %+.0f delta), %d nectar salvo(s) fired", doneNectarSpeed[i], doneSpeed[i], nectarDelta[i], nectarSalvos[i]);
    }

    /** A shot speed as a table value: without LaunchLaw.SPEED_OFFSET, which every opmode adds when it reads the table (2026-12-10 late). */
    private static double tableValue(double shotSpeed) {
        return Double.isNaN(shotSpeed) ? shotSpeed : shotSpeed - LaunchLaw.SPEED_OFFSET;
    }

    /** The whole table, one spot after another, for pasting: {x, y, distance, speed, angle trim, status}. Speeds are table values (without LaunchLaw.SPEED_OFFSET). */
    private String tableText() {
        StringBuilder sb = new StringBuilder("GRID TABLE (x, y, distance in, speed ticks/s, angle trim deg, status G good / N no shot / - not done, salvos fired):");
        for (int i = 0; i < pts.size(); i++) {
            LaunchGrid.Point q = pts.get(i);
            char s = status[i] == ' ' ? '-' : status[i];
            sb.append(String.format(Locale.US, " {%.1f, %.1f, %.1f, %.0f, %.1f, '%c', %d},", q.x, q.y, q.distanceIn, status[i] == 'G' ? tableValue(doneSpeed[i]) : Double.NaN, angleTrim[i], s, salvos[i]));
        }
        return sb.toString();
    }

    /** The nectar pass of the whole table, for pasting: {x, y, distance, pollen speed, nectar speed, nectar delta, nectar salvos}; NaN where no nectar salvo was fired. */
    private String nectarTableText() {
        StringBuilder sb = new StringBuilder("GRID TABLE NECTAR (x, y, distance in, pollen speed, nectar speed, nectar delta, nectar salvos; NaN = not tested):");
        for (int i = 0; i < pts.size(); i++) {
            LaunchGrid.Point q = pts.get(i);
            sb.append(String.format(Locale.US, " {%.1f, %.1f, %.1f, %.0f, %.0f, %+.0f, %d},", q.x, q.y, q.distanceIn, status[i] == 'G' ? tableValue(doneSpeed[i]) : Double.NaN, tableValue(doneNectarSpeed[i]), nectarDelta[i], nectarSalvos[i]));
        }
        return sb.toString();
    }
}
