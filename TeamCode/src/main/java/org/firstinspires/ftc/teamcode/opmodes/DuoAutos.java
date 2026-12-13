package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;

/**
 * The Dashboard values of the duo autos built on {@link AutonDuoBase}: the Duo Daryl (D_*) and Blaser's Gambit (B_*) (specs/autos.md), plus the values they share: the Solo's flower, garden and park numbers
 * copied here so tuning one auto does not move the other, and, under the P_ names the Duo Primary left behind, the path speeds and the east helper. The Flower Side and Garden Side (the matched pair this class was
 * written for, F_* and G_*), the Primary and the Cybugs were deleted 2026-12-07 (tag autos-before-delete-2026-12-07, specs/auto-pieces.md section 6). All poses are in the BLUE frame (x, y inches, heading
 * degrees; origin at the field center, +X toward the audience wall, +Y toward the Blue Wall); red is the same path turned 180 degrees about the center. A robot cannot see its partner, so the waits are
 * absolute times from Start.
 */
@Config
public final class DuoAutos {

    private DuoAutos() {}

    // ---- the rear-wall start (Daryl) ----
    public static double G_START_Y_IN = 16.0;

    // ---- the audience-wall flower (Daryl and Blaser's Gambit), the solo auto's numbers, blue frame ----
    public static double FLOWER_PRE_X = 38.0, FLOWER_PRE_Y = 26.3, FLOWER_HEADING_DEG = 0.0;
    public static double FLOWER_AT_X = 55.3, FLOWER_AT_Y = 26.3;
    public static double FLOWER_RAM_POWER = 0.6, FLOWER_RAM_OVERSHOOT_IN = 12.0, FLOWER_RAM_SEC = 0.6;
    public static double FLOWER_BACKOFF_IN = 9.0, BACKOUT_TOL_IN = 1.5;
    /** The ramp stows once the robot has turned this far from the flower heading on the way to the launch spot. */
    public static double STOW_TURN_DEG = 45.0;
    public static double FLOWER_PAUSE_MAX_SEC = 12.0;

    // ---- the Blue Wall flower (Daryl and Blaser's Gambit): the audience-wall flower turned 90 degrees about the field center, plus a nudge to refine on the field ----
    public static double WALL_FLOWER_DX_IN = 0.0, WALL_FLOWER_DY_IN = 0.0;

    // ---- the garden (Daryl and Blaser's Gambit), the solo auto's numbers ----
    public static double GARDEN_PRE_X = -59.8, GARDEN_PRE_Y = 46.0, GARDEN_HEADING_DEG = 105.0;
    public static double GARDEN_END_X = -59.8, GARDEN_END_Y = 58.5;
    public static double SQUARE_GAP_IN = 3.0;
    public static double GARDEN_PICKUP_MAX_POWER = 0.35;

    // ---- the parks: both in the blue loading zone (x 23.9 to 46.6, y 59.1 to 70.1), facing the Blue Wall ----
    /** The park run uses full power; a target PARK_OVERSHOOT_IN past the pose pushes through the stall (0 here: with the front toward the wall a target 1 in further would press the wall). */
    public static double PARK_MAX_POWER = 1.0, PARK_OVERSHOOT_IN = 0.0, PARK_POS_TOL_IN = 2.5, PARK_HEADING_TOL_DEG = 5.0, PARK_TIMEOUT_SEC = 3.0;
    /** UNUSED since 2026-12-07 (no reader since the Garden Side was deleted; the field stays): the west helper, outside the hive supports on the rear side (blue frame; the solo auto's helper, mirrored). */
    public static double HELPER_X = -36.0, HELPER_Y = 40.0;

    // ---- the P_ names (from the Duo Primary of 2026-11-06, deleted 2026-12-07, specs/auto-pieces.md section 6.2): still the shared leg powers and the east helper ----
    /** The helper point outside the hive's support rails on the audience side, for the trips between the Blue Wall side and the audience side (the west one is HELPER_X / HELPER_Y). */
    public static double P_EAST_HELPER_X = 36.0, P_EAST_HELPER_Y = 40.0, P_HELPER_HEADING_DEG = 180.0;
    /**
     * The duo autos' path speeds (Daryl and Blaser's Gambit), the solo auto's (2026-11-05): every ordinary leg at P_LEG_MAX_POWER (the drive's default is 0.6), the helper and cross-field legs at P_CROSS_MAX_POWER, and the
     * pass-through legs end the moment they are near (P_PASS_SETTLE_SEC instead of the drive's 0.20 s).
     */
    public static double P_LEG_MAX_POWER = 0.85, P_CROSS_MAX_POWER = 1.0, P_PASS_SETTLE_SEC = 0.0;
    /** The Blue Wall flower's pre-position and back-out stalled 1.7 to 1.9 in short of the solo auto's tolerances (2026-11-05 logs): the same near-enough tolerances here. */
    public static double WALL_PRE_POS_TOL_IN = 2.5, WALL_PRE_HEADING_TOL_DEG = 4.0, WALL_BACKOUT_TOL_IN = 2.5;
    /**
     * 2026-12-12 (user; built, not run): the Blue Wall flower pre-position in Daryl and Supremo only: the robot stops about 2.45 in short in x every run (15:19 2.47 settled, Q13 2.47 settled,
     * Q25 2.52 and Q31 2.59 timed out at 2.1 s, about +0.7 s with no better position); 3.0 in lets it go on. The other pre-positions (Daryl's audience flower, Flower Side) keep WALL_PRE_POS_TOL_IN.
     */
    public static double WALL_FLOWER_PRE_POS_TOL_IN = 3.0;

    // ---- Auton - Duo Daryl (2026-11-06, specs/autos.md): the rear-wall start, garden first ----
    /**
     * The partner's window (the user, 2026-11-06): our preload ends at about 3 s, the hive tip takes 4 s, plus a 2 s buffer: the partner shoots at about 9 s and must be parked by about 18 s. The second audience
     * shot (the Blue Wall flower's pollen) is therefore not before D_SECOND_SHOT_NOT_BEFORE_SEC (an ABSOLUTE time from Start, not a relative pause): the robot does not leave the flower before that time minus
     * D_RETURN_TRAVEL_SEC (the drive back, about 2.4 s) so it does not arrive early, and waits at the spot if it still did. The nominal arrival is about 20 s, so this normally does not wait at all.
     */
    public static double D_SECOND_SHOT_NOT_BEFORE_SEC = 18.0, D_RETURN_TRAVEL_SEC = 2.4;
    /** The garden leg runs from the start straight to the wall squaring pose; the last D_GARDEN_SLOW_ZONE_IN inches (4 pollen of about 2.8 in end to end is 11.2 in, plus margin) are limited to D_GARDEN_SLOW_POWER (0.35 in the solo auto, relaxed to 0.5 by the user). */
    public static double D_GARDEN_SLOW_ZONE_IN = 12.5, D_GARDEN_SLOW_POWER = 0.5;
    /**
     * The DARYL auto's audience-cell launch spot from 2026-11-20 (user: the Solo launch spot), the same for both of its audience-cell salvos: blue (56, 36), red (-56, -36), in the 2-D launch grid's good zone (it was
     * (50, 26.3), a NO SHOT zone). The speed and the aim come from the grid at the pose the robot is really at (AimAtCell.withGrid, Mechanisms.setLaunchGrid), so D_GRID_TRIM_DEG is 0.
     */
    public static double D_LAUNCH_X = 56.0, D_LAUNCH_Y = 36.0, D_GRID_TRIM_DEG = 0.0;
    /**
     * (2026-12-08, user: all autos switch; built, NOT run) The duo autos (Daryl, Blaser's Gambit) take the launch spots' headings, the aim step and the flywheel speed from the TWO 1-D LAUNCH MAPS
     * (LaunchMaps1D, as the TeleOp and the Solo auto) instead of the 2-D grid's spots. False: the 2-D grid as at the Novi Qualifier.
     */
    public static boolean LAUNCH_MAPS_1D = true;
    /**
     * (2026-12-09 late, user: "Update Daryl with the map as well"; built, not run) Daryl's own switch: false = the retuned 2-D grid (spot-audit: Daryl's spots (56, 36) and (-55.6, 26.2) are inside GOOD
     * zones, 6.2 and 10.2 in from measured spots). Blaser's Gambit keeps LAUNCH_MAPS_1D above.
     */
    public static boolean DARYL_LAUNCH_MAPS_1D = false;
    /**
     * DARYL AT PARITY WITH SOLO (2026-12-10, user: "update Daryl with all our new auto considerations so it is at parity with Solo"; built, NOT run). Each takes Solo's values (AutonSolo), so the two stay in step:
     * D_GARDEN_SLIDE: the garden slide along the rear wall into the corner (AutonSolo.GARDEN_SLIDE_*: pre-position at heading 90, 1.3 s slide, no hold) instead of the angled pickup and the squaring;
     * D_GARDEN_KICK: the jam kick 0.5 s after the slide, while driving on (AutonSolo.GARDEN_KICK_*; only with the slide);
     * D_FLOWER_APPROACH_DEG: the Blue Wall flower approached turned this far counterclockwise on the straight-in path, the ram's turn capped at AutonSolo.FLOWER_RAM_MAX_TURN so the wall squares the robot;
     * D_TELEOP_LOAD_CONTROL: the pusher and the feed wheel as the competition TeleOp (Mechanisms.setManualLoadControl, no launch-ready requests: the arm at HOLD until each salvo).
     * Blaser's Gambit is unchanged. False / 0: Daryl as before.
     */
    public static boolean D_GARDEN_SLIDE = true, D_GARDEN_KICK = true, D_TELEOP_LOAD_CONTROL = true;
    /** 2026-12-11 (user): back to the STRAIGHT-ON approach in all autos: 0 (was 5, Solo's angled approach; the ram's turn cap is unused at 0). Daryl and Supremo, both flowers. Built, not run. */
    public static double D_FLOWER_APPROACH_DEG = 0.0;
    /**
     * DARYL'S 2026-12-10 PLAN (user; built, NOT run; the old steps 3 to 6 are in git before this change): preload; Solo's garden and its salvo into the audience cell from (56, 36); the AUDIENCE flower as Solo
     * (angled ram, jostle to D2_FLOWER_JOSTLE_DEADLINE_SEC); a PARTIAL salvo of D2_PARTIAL_COUNT pollen into the audience cell (Mechanisms.requestPartialLaunch: the arm stops past the 2nd exit and goes back,
     * the other 2 stay at the front); the NECTAR SWOOP: 2 nectar placed side by side along x at the loading zone's inner corner nearest the garden (blue x 23.9, y 59.1), driven over heading 180 with the intake
     * leading at D2_SWOOP_POWER from D2_SWOOP_START_X to D2_SWOOP_END_X along D2_SWOOP_Y (GUESSES: set them from where the nectar really sit), never stopping; straight to the rear launch spot (no via, 2026-12-10);
     * a MIXED salvo of the ASSUMED load D2_ASSUMED_LOAD (first out first) into the rear cell (no partner wait, user); the Blue Wall flower (jostle to D2_WALL_JOSTLE_DEADLINE_SEC) and its salvo into the rear
     * cell; then the park through (-20, 44) without stopping (added back later on 2026-12-10, no time guard; the first runs had none: "I am already cutting the park and I want to run it as is to see the time").
     */
    /**
     * The audience flower's approach line for Daryl only (blue y; DuoAutos.FLOWER_AT_Y 26.3 stays for the others and for the wall flower): 2 in toward the centre line (user, 2026-12-10 after the 02:19 run:
     * on contact the robot turned +13 deg instead of squaring, the jostle walked it to y 31.0 and the ramp missed the flower; Solo picked up on 26.3). Built, not run.
     */
    public static double D2_FLOWER_Y = 24.3;
    /**
     * The Blue Wall flower's approach line for Daryl and Supremo (blue x; user, 2026-12-10 late, after the Supremo run at 23:26: "we keep almost missing the blue flower"): the flower's opening centre is
     * at x -23.4 (specs/field.md section 3), but the line was the audience line turned, x -26.3, 2.9 in toward the rear wall, and the 5 deg approach moves the intake's centre a further 0.86 in that way
     * (9.88 in ahead x sin 5 deg); the 23:26 ram ended at x -28.2. -22.5 puts the intake's centre on the flower's centre at contact. Built, not run.
     */
     // 2026-12-11 (user: straight-on approach in all autos): -23.4, the flower's centre (was -22.5, which added 0.86 in for the 5 deg angle now gone). Built, not run.
    public static double D2_WALL_FLOWER_X = -23.4;
    /** Daryl's preload waits until the flywheel is within this many ticks/s below its setpoint (2026-12-10: released at 1352 of 1396 while still spinning up, 2 of 4 missed). Built, not run. */
    public static double D_PRELOAD_SPEED_WITHIN = 15.0;
    /** Daryl's preload (user, 2026-12-10, after the 19:36-19:39 runs: the feed wheel ran at 0.90 against the arm at 141 deg for 1.5 s and the sensors lost 1 or 2 of the 4): the feed wheel stands still
     *  from Start until the preload salvo begins. Built, not run. */
    public static boolean D_PRELOAD_FEED_WHEEL_STILL = true;
    /** Daryl's preload salvo assumes this load (user, 2026-12-10: "it was loaded with 4, we should not count but assume") for its count and predicted exits, whatever the track sensors read;
     *  "" = the sensors decide (as before). Pollen only. Built, not run. */
    public static String D_PRELOAD_ASSUMED_LOAD = "PPPP";
    /** The one long leg from the swoop end to the rear spot (it replaced the via leg at 1.0 and the spot leg at 0.85, 2026-12-10). */
    public static double D2_LONG_LEG_POWER = 1.0;
    /**
     * The early launch-ready move during the long leg to the rear spot (user, 2026-12-10: as late as possible, from the predicted salvo start, with a buffer): it starts once the predicted time to the
     * salvo start (time to the spot + D2_READY_AIM_SEC, the aim took 0.20 to 0.21 s) is no more than D2_READY_MOVE_SEC (the fast move took 0.51 s for 49 deg in the 02:41 run) + D2_READY_BUFFER_SEC. Built, not run.
     */
    /**
     * Daryl's garden and wall flower salvos: the arm stays at the HOLD while intaking and goes to this angle as late as the predicted launch allows (user, 2026-12-10): about 15 deg short of where the arm
     * first touched a four-pollen stack (125 to 138 in the 12-07 ready moves); the TeleOp's four-pollen ready is 85 (READY_MAX_DEG, CS1 covered past about 100). Built, not run.
     */
    public static double D2_POLLEN_READY_DEG = 110.0;
    /**
     * Pass-through legs that do not stop (user, 2026-12-10; the 02:41 run settled at each): both flower back-outs end the moment they are within D2_BACKOUT_PASS_TOL_IN of the back-out point (0.81 and
     * 0.70 s, settled at 1.5 / 2.5 in), the east helper within D2_PASS_TOL_IN (1.98 s, settled within 3 in). No settle time on any of them. Built, not run.
     */
    /** Daryl's launch steps end once the last element is out: the arm this far past the rearmost element's predicted exit (338 pollen, 320 nectar); the arm finishes its sweep while the robot moves on (user, 2026-12-10). NaN = wait for the whole salvo. Built, not run. */
    public static double D2_RELEASE_MARGIN_DEG = 15.0;
    /** Daryl: the pusher check after a salvo (false: the encoder re-home instead, from INIT; the code review of 2026-12-10, after the 02:41 checks parked the arm 33 deg behind the HOLD while intaking and left it 170 deg off once). Built, not run. */
    public static boolean D2_PUSHER_CHECK = false;
    // time review 2026-12-10 (built, not run):
    /** Daryl: one Mechanisms update (the flywheel spinning up) before the CONFIG lines (0.13 to 0.21 s). */
    public static boolean D2_SPIN_BEFORE_CONFIG = true;
    /** Daryl: the settle of the two flower pre-positions (0: the ram follows at once; they sat about 0.2 s inside tolerance at 02:41). */
    public static double D2_PRE_SETTLE_SEC = 0.0;
    /** Daryl's partial salvo ends this far past the 2nd element's predicted exit (the arm stops at exit + MixedSalvo.MARGIN_DEG 15 and goes back while the robot drives). NaN: at the stop. */
    public static double D2_PARTIAL_RELEASE_MARGIN_DEG = 8.0;
    /** Daryl's garden slide ends once still in the corner: after this time, below this speed for this many loops (else AutonSolo.GARDEN_SLIDE_SEC 1.3). */
    public static double D2_SLIDE_MIN_SEC = 0.6, D2_SLIDE_STILL_IN_PER_S = 3.0;
    public static int D2_SLIDE_STILL_LOOPS = 2;
    /** Daryl: the via point (D_PARK_VIA_X, D_PARK_VIA_Y) = (-20, 44) back between the swoop and the rear spot, passed without stopping at D2_LONG_LEG_POWER (the 02:41 straight leg rode the hive's foot bar). */
    public static boolean D2_REAR_VIA = true;
    public static double D2_REAR_VIA_TOL_IN = 6.0, D2_REAR_VIA_HEADING_DEG = 180.0;
    public static double D2_BACKOUT_PASS_TOL_IN = 2.5, D2_PASS_TOL_IN = 4.0;
    public static double D2_READY_AIM_SEC = 0.2, D2_READY_MOVE_SEC = 0.5, D2_READY_BUFFER_SEC = 0.2;
    /**
     * Daryl's aims (user, 2026-12-10, after the 02:41 run: the aim at the audience spot arrived 0.4 deg off, the breakaway nudges rocked it across the 1.0 deg edge and it timed out after 0.6 s; 0.48 s on 02:24):
     * the aligned window 1.3 deg (AimAtCell.ALIGNED_DEG 1.0 for the rest), and an aim already inside it, not turning, on its first loop ends at once. Built, not run.
     */
    public static double D2_AIM_ALIGNED_DEG = 1.3;
    public static boolean D2_AIM_ACCEPT_ON_ARRIVAL = true;
    public static int D2_PARTIAL_COUNT = 2;
    public static String D2_ASSUMED_LOAD = "PPNN";
    /** Check the assumed load against the track sensors just before the arm leaves the HOLD, and use their clear reading instead (user, 2026-12-10: trust the sensors; 2 of 2 runs read PPNN). Built, not run. */
    public static boolean D2_CHECK_LOAD = true;
    /** D2_SWOOP_POWER 0.5 -> 0.65 (user, 2026-12-10: the pickup worked at 0.5 in the 02:24 run; faster to save about 0.2 s). Built, not run. */
    // D2_SWOOP_END_X 14 -> 10 (user, 2026-12-13, after Q57): the leg ends within COARSE_POS_IN of its target, so it stopped at |x| 15-20 (18 Supremo runs); 10 reaches about 4 in further (Daryl, Supremo, Clover)
    public static double D2_SWOOP_Y = 61.0, D2_SWOOP_START_X = 44.0, D2_SWOOP_END_X = 10.0, D2_SWOOP_POWER = 0.65, D2_SWOOP_MAX_SEC = 2.5;
    /** D2_WALL_JOSTLE_DEADLINE_SEC 99 = no deadline (user, 2026-12-10 after the 02:24 run: the robot reached the wall flower at 29.6 s, past the old 27.5, and the jostle ended at once with 0 held); the one jostle cycle runs in full. */
    public static double D2_FLOWER_JOSTLE_DEADLINE_SEC = 16.0, D2_WALL_JOSTLE_DEADLINE_SEC = 99.0;
    /**
     * THE WALL FLOWER GATHER (user, 2026-12-10 "build 1 and 2"; built, not run). The beam break counts what enters from the Intake ON at the wall flower (6 of 6 wall gathers matched the track
     * that evening; it never counted one too many).
     * 1. D2_WALL_LEAVE_ON_FOUR: the jostle ends as soon as D2_WALL_FOUR have entered and none for D2_WALL_FOUR_QUIET_SEC; if fewer have entered when its one cycle is done, the robot keeps
     *    pressing up to D2_WALL_EXTRA_PRESS_SEC more (the 20:07 and 20:24 wall gathers got 2 and 0; at the end of the jostle 0 to 1 were on the track).
     * 2. D2_WALL_READY_WAITS: the arm's ready move (to D2_POLLEN_READY_DEG) waits while a pollen the beam saw enter is not yet on the track (entered more than the track sensors read), unless
     *    the load is full, at most D2_WALL_READY_WAIT_MAX_SEC (the 20:26 run: the arm left the HOLD with 3 on the track and the 4th, past the beam, landed behind the arm and was not launched).
     * No auto-clock guard (user picked 1 and 2): together at most 0.6 + 0.5 s more; the runs of 2026-12-10 finished 28.9 to 29.6 s.
     */
    public static boolean D2_WALL_LEAVE_ON_FOUR = true, D2_WALL_READY_WAITS = true;
    public static int D2_WALL_FOUR = 4;
    public static double D2_WALL_FOUR_QUIET_SEC = 0.2, D2_WALL_EXTRA_PRESS_SEC = 0.6, D2_WALL_READY_WAIT_MAX_SEC = 0.5;
    /** The DARYL auto's park from 2026-11-20 (user, as the Solo auto's): blue (22, 55.1), 4 in nearer the field center in x and 2 in farther from it in y than the hive-side park (26, 53.1) the deleted duo autos kept; red the same turned 180 deg. */
    public static double D_PARK_X = 22.0, D_PARK_Y = 55.1;
    /**
     * The DARYL auto's finish from 2026-11-21 (user): the Blue Wall flower's pollen go into the ORIGINAL cell (the preload's: blue the rear cell, red the audience cell) from the deleted Triple Tip auto's rear launch spot,
     * blue (-55.6, 26.2) / red (55.6, -26.2) (the 2-D grid's good zone for that cell: speed 1403, aim residual +5.4 deg on the table of 2026-12-07, it read 1386 and +9.8 deg when this was written; 35 in from the flower back-out), then the park through the via point (-20, 44) (a straight
     * run from the launch spot to the park passes within an inch of the hive's foot bar) at D_PARK_HEADING_DEG (30 deg, nearer the way the robot comes in than 90). (AutonSolo had REAR_* values of the same numbers for the Boomerang and the Triple Tip; they went with those autos on 2026-12-07.)
     * D_SECOND_SHOT_NOT_BEFORE_SEC, D_RETURN_TRAVEL_SEC, D_AUD_JOSTLE_DEADLINE_SEC and D_AUD_FLOWER_LATEST_START_SEC are UNUSED since 2026-11-21 (the second audience-cell salvo, its wait and the audience flower are gone); the fields stay.
     */
    public static double D_REAR_LAUNCH_X = -55.6, D_REAR_LAUNCH_Y = 26.2, D_REAR_TRIM_DEG = 0.0;
    /**
     * The DARYL auto's last salvo starts as LATE as the park allows (user, 2026-11-21: make the park with a 2 s buffer): the robot aims at the rear launch spot at once and rests aimed, and the salvo is not before
     * this many seconds into the auto. 23.8 = 30 s - 2.0 s buffer - 3.2 s of park (the via point about 1.5 s for 40 in, the park leg about 1.7 s for 43 in) - 1.0 s of salvo from launch-ready. The 3.2 s and the
     * 1.0 s are ESTIMATES (written before the legs had run; they ran three times on 2026-11-21 outside a match and the value has not been set from those runs): read the AUTO TIMING lines of the first run ("park via point", "park (full power)", "launch (wait + salvo)") and set this to 28.0 less their sum.
     * MEASURED in the one run that finished (2026-11-21 17:05): park via point 1.07 s, park 1.22 s, salvo 0.87 s, which sum to 3.16 s, so the formula would give 24.8 s; the value stays 23.8 s.
     * A robot that reaches the spot later than this launches at once.
     */
    public static double D_LAST_SALVO_NOT_BEFORE_SEC = 23.8;
    public static double D_PARK_VIA_X = -20.0, D_PARK_VIA_Y = 44.0, D_PARK_HEADING_DEG = 30.0;
    public static double D_PRELOAD_TRIM_DEG = 0.0, D_GARDEN_TRIM_DEG = -2.5, D_WALL_TRIM_DEG = -2.5;   // D_PRELOAD_TRIM_DEG is read (0). D_GARDEN_TRIM_DEG and D_WALL_TRIM_DEG are UNUSED since 2026-12-07 (the Cybugs read them until it was deleted; Daryl aims on the grid with trim 0, D_GRID_TRIM_DEG and D_REAR_TRIM_DEG, since 2026-11-20); the fields stay. History of the -2.5: from 2026-11-17 (user) the net of the old -8.0 and the far-cell extra (about +5.5 deg at that spot), which the autos no longer apply; the -8.0 was the solo auto's total trim at (50, 26.3) (user, 2026-11-07: the solo's landed left; -4.5 still landed left)
    /** The Blue Wall flower's jostle ends by this many seconds into the auto at the latest; the audience flower's likewise, and the audience flower is skipped when it would start later than the latest start (so the park keeps its time). */
    public static double D_WALL_JOSTLE_DEADLINE_SEC = 19.0, D_AUD_JOSTLE_DEADLINE_SEC = 26.0, D_AUD_FLOWER_LATEST_START_SEC = 22.5;

    // ---- Auton - Blaser's Gambit (2026-11-21, the user's design; specs/autos.md): the audience-wall start, a triple tip; run three times on 2026-11-21, none finished its actions ----
    /** The start, as the Flower Side's (deleted 2026-12-07): back flush to the audience wall at this y (blue frame), heading 180. */
    public static double B_START_Y_IN = 7.5;
    /** The preload is not before this (the user, 2026-11-21: 7 s; the partner's preload salvo and the tip). The robot aims before the wait (DuoKit.aimWaitLaunch), so the salvo starts when it passes. Every second here comes off the end of the auto. */
    public static double B_FIRST_LAUNCH_NOT_BEFORE_SEC = 7.0;
    /** The launch spots, blue frame, each with the 2-D grid's speed and aim: the Solo's for the audience cell (the audience flower's pollen) and the deleted Triple Tip's (now also Daryl's) for the rear cell (the Blue Wall flower's and the garden's). */
    public static double B_AUD_LAUNCH_X = 56.0, B_AUD_LAUNCH_Y = 36.0;
    public static double B_REAR_LAUNCH_X = -55.6, B_REAR_LAUNCH_Y = 26.2;
    public static double B_PRELOAD_TRIM_DEG = 0.0, B_AUD_TRIM_DEG = 0.0, B_REAR_TRIM_DEG = 0.0;
    /** Each flower's jostle (one cycle, about 1.4 s) is cut short at this many seconds into the auto; the estimate has them end at about 11.9 s and 20.1 s. */
    public static double B_AUD_JOSTLE_DEADLINE_SEC = 16.0, B_WALL_JOSTLE_DEADLINE_SEC = 24.0;
    /** The squaring after the garden ends after this long at the latest, as the Solo auto's. */
    public static double B_GARDEN_SQUARING_MAX_SEC = 0.8;
    /**
     * The power limit of the three long legs that would otherwise run at the leg power 0.85 (the user, 2026-11-21: faster on the longest stretches): the east helper to the Blue Wall flower pre-position (62 in) and
     * the two legs to the rear launch spot (35 and 33 in). About 0.6 s in all by the Solo run of 2026-11-20 (full-power legs 32 to 35 in/s, the 0.85 leg to the wall flower 29 in/s). If the robot overshoots the
     * flower pre-position, lower this (0.85 is what the other autos use).
     */
    public static double B_LONG_LEG_POWER = 1.0;
    /** The park is TRIED last (the salvos come first in this auto), through the via point clear of the hive's foot bar, as the deleted Triple Tip's and the Daryl's. */
    public static double B_PARK_X = 22.0, B_PARK_Y = 55.1, B_PARK_VIA_X = -20.0, B_PARK_VIA_Y = 44.0, B_PARK_HEADING_DEG = 30.0;

    // ---- legs, as in the solo auto ----
    public static double TIMEOUT_BASE_SEC = 1.0, TIMEOUT_IN_PER_S = 22.0, TIMEOUT_MIN_SEC = 1.5, TIMEOUT_TURN_EXTRA_SEC = 0.5, TIMEOUT_MAX_SEC = 8.0;
    public static double COARSE_POS_IN = 3.0, COARSE_HEADING_DEG = 10.0;
    public static double LAUNCH_POS_TOL_IN = 3.0, LAUNCH_HEADING_TOL_DEG = 12.0;   // 3 in and 12 deg from 2026-11-20 (were 2.5 and 6): the Daryl auto's speed and aim are looked up on the 2-D grid at the real pose, as the Solo auto's
    public static double CROSS_FIELD_MAX_POWER = 0.85;
    public static double SLOW_IN_PER_S_PER_POWER = 40.0;

    // ---- SUPREMO (2026-12-10 late, the user's design; built, NOT run): Daryl without the audience flower, with a blind gather along the rear wall (AutonDuoSupremo) ----
    /**
     * The garden pollen: a PARTIAL salvo of this many into the audience cell from (56, 36) (the rest kept for the mixed salvo), as Daryl's after its audience flower. The partner takes the audience flower.
     */
    public static int S_GARDEN_PARTIAL_COUNT = 2;
    /** The assumed load for the mixed salvo (user, 2026-12-10 late: assume only 1 nectar from the swoop): the 2 kept pollen, then the nectar; checked against the track sensors as Daryl's. */
    public static String S_ASSUMED_LOAD = "PPN";
    /** No park (user, 2026-12-10 late): the time goes to the blind gather. The swarm RP then needs both robots to park at the end of the TeleOp. */
    public static boolean S_PARK = false;
    /**
     * The BLIND GATHER after the wall flower's salvo (user, 2026-12-10 late): a RAM along the middle seam on our side (heading 180, the intake leading, the centre at y S_SEAM_Y_IN so the whole robot
     * stays in our half: half width 6.85 in) from x S_SEAM_START_X into the rear wall, ended once still; back off S_TURN_BACKOFF_IN and turn to heading 90 in place (the front corner is 12.0 in from the
     * centre, the front face 9.88: turning at the wall would dig the corner in); then a FAST SLIDE along the rear wall all the way into the corner (the side pressed S_SLIDE_INTO_WALL_IN into the wall,
     * herding what it does not swallow), ended once still; then to the shooting spot (S_SHOOT_X, S_SHOOT_Y), between the measured grid spots at the start (-63.2, 16.0) and (-49.1, 15.3), nearly
     * straight at the rear cell, and a salvo into the rear cell. The study of 28 auto tips: the rear-wall strip held 1.4 pollen per tip, densest at y 0 to 11 (the seam ram's band).
     * Estimate (2026-12-10): about 30.8 s to the end of the salvo: the user will speed it up (S_SLIDE_POWER and the others).
     */
    public static boolean S_OPEN_GATHER = true;
    public static double S_SEAM_Y_IN = 7.5, S_SEAM_START_X = -46.0, S_RAM_POWER = 0.7, S_RAM_INTO_WALL_IN = 1.5, S_RAM_MAX_SEC = 1.2;
    public static double S_TURN_BACKOFF_IN = 3.0;
    /**
     * THE REVERSED GATHER (user, 2026-12-12: "a faster third blind pick" after the 2 s wait before the mixed salvo; option A; built, NOT run). Replaces the seam ram, the turn, the press, the slide
     * into the corner and the long leg back (7.4 to 7.8 s in the 11 runs to 12-12; the beam counted the pickups almost only on the rear wall: the slide 1 to 2, the leg back 0 to 2, the seam ram
     * usually 0). Now: one leg from the rear launch spot to the corner end of the rear wall at heading -90 (S_RG_START_Y, S_RG_START_GAP_IN off the wall, the intake facing back along the wall), then a
     * FAST SLIDE back along the wall (the side S_RG_INTO_WALL_IN into it) to y S_RG_END_Y, the front reaching about y 4 (the strip's densest band, y 0 to 11), next to the measured start spot
     * (-63.2, 16.0), and the salvo after an aim turn there. Estimate 4.4 s (leg 1.4, slide 1.5, aim 0.5, salvo 1.0). false: the seam ram path below.
     */
    public static boolean S_REVERSE_GATHER = true;
    public static double S_RG_START_Y = 62.0, S_RG_START_GAP_IN = 3.0, S_RG_END_Y = 12.0, S_RG_INTO_WALL_IN = 5.0, S_RG_SLIDE_POWER = 0.40, S_RG_SLIDE_MAX_SEC = 3.4;
    /** The blind gather starts only this many seconds into the auto or sooner (user, 2026-12-12): later, it is skipped and the robot stays at the rear launch spot (the salvo must finish before 30 s). */
    public static double S_GATHER_LATEST_START_SEC = 99.0;
    /**
     * 2026-12-12 after the 15:19 run (user; built, not run): the slide ended about 1 in off the wall (2 in past it asked; now S_RG_INTO_WALL_IN 5), about 1 new pollen at full power over 38 in in 1.12 s
     * (now S_RG_SLIDE_POWER 0.75), the 92 deg aim turn timed out at 0.65 s with +3.5 deg (now S_RG_AIM_TIMEOUT_SEC 1.0); the skip time 25.3 -> 25.8 (the gather took 3.5 s, not 4.4). About +0.8 s.
     */
    public static double S_RG_AIM_TIMEOUT_SEC = 1.0;
    /** 2026-12-12 after Q25 (user; built, not run): the slide also ends within S_RG_END_TOL_IN of S_RG_END_Y (Q13 and Q25 stopped pressed at y 14.4, 0.7 to 1.1 s standing still), or once still after S_RG_STILL_MIN_SEC (S_STILL_IN_PER_S, S_STILL_LOOPS). */
    public static double S_RG_END_TOL_IN = 1.5, S_RG_STILL_MIN_SEC = 0.5;
    /**
     * 2026-12-12 (user; built, not run): the slide power is chosen when the slide starts so the auto ends near S_RG_FINISH_SEC: the slide gets S_RG_FINISH_SEC - now - S_RG_AFTER_SLIDE_SEC
     * (aim + salvo), power = S_RG_SLIDE_POWER x S_RG_SLIDE_SEC_AT_POWER / that, between S_RG_SLIDE_POWER (0.55, about 2.75 s) and S_RG_SLIDE_POWER_MAX (1.0, about 1.5 s; 0.75 took about 1.9 s in Q13 and Q25);
     * log SLIDE POWER. The skip time 99 s = never (user: we cannot skip the grab and salvo; a late start slides at full power).
     */
    // 2026-12-12 after Q41 (user; built, not run): the slowest slide 0.55 -> 0.40 (0.55 took 1.81 s, not 2.75; the auto ended 28.78 s); the time at the slowest power 2.5 s (from 1.81 x 0.55 / 0.40);
    // the aim + salvo after the slide 1.65 -> 2.5 s (Q41's mixed blind salvo: aim 0.92 + salvo 1.60)
    public static double S_RG_FINISH_SEC = 29.25, S_RG_AFTER_SLIDE_SEC = 2.5, S_RG_SLIDE_SEC_AT_POWER = 2.5, S_RG_SLIDE_POWER_MAX = 1.0;
    // 2026-12-12 after Q25 (user; built, not run): the slide starts at y 62 (was 54) to sweep the rear wall up to the corner (the garden slide stopped at y 50.8 in Q13), about +0.4 s; the skip time 25.8 -> 25.4; the slide limit 2.2 -> 2.6 s (a backstop now: 48 in takes about 1.9 s); the end y 14 -> 12 (the front about 2 in short of the centerline y 0, user: closer without going over); the slide slowed to power 0.55 (was 0.75, user: finish near 29.25 s, about 2.75 s for the slide), limit 3.4 s, the skip time 24.5.
    // 2026-12-12 after Q13 (user; built, not run): the slide ends when the robot reaches y S_RG_END_Y (DuoKit.slideUntilY), not by the position tolerance: with the target 5 in into the wall it never closed
    // and the slide ran its whole 2.2 s limit (Q13: on the wall, at y 14, nothing picked up, an empty sweep at 27.9 s). Saves about 1.1 s.
    /**
     * The MIXED salvo from the rear launch spot is not asked for before this many seconds into the auto (user, 2026-12-12: "delay 2 second before our mixed salvo from the loading zone to give the
     * 2nd tip enough time"; the robot arrived at 12.34 and 12.41 s in the 14:33 and 14:50 runs). A time floor, not a fixed wait: a late robot waits less. The robot waits at the spot, the arm at the
     * load's ready angle and the flywheel at speed; the aim runs after the wait. 0 = no wait.
     */
    public static double S_MIXED_NOT_BEFORE_SEC = 15.4;   // 14.4 until 2026-12-12 15:19 (that run: arrived 11.54 s, waited 2.88 s, finished 26.91 s); +1 s (user, 2026-12-12)
    /** THE QUICK BLIND PICK (2026-12-13, user; built, NOT run; ON by default): after the swoop and the via, the seam ram at y S_SEAM_Y_IN from S_SEAM_START_X into the rear wall, the back-off, then the
     *  rear spot and the wait (estimated arrival 14.3-14.5 s against 15.4; today 12.18). Skipped if it would start after S_QP_LATEST_START_SEC. The mixed salvo then assumes S_QP_ASSUMED_LOAD (sensor-checked). */
    public static boolean S_QUICK_PICK = true;   // ON (user, 2026-12-13: "default it to on, we want to try it")
    public static double S_QP_LATEST_START_SEC = 11.0;
    public static String S_QP_ASSUMED_LOAD = "PPNP";
    /** The arm this many degrees past HOLD during the quick pick (user, 2026-12-13: 30 forward opens the track, the -25 rest spot shrinks it); it stays there until the early ready move on the last leg. 0: no move. */
    public static double S_QP_ARM_DEG = 0.0;   // 0 = NO MOVE for now (user, 2026-12-13: measure the track on the robot first, too open can jam); 30 was the proposal
    /**
     * The turn hands over to the press S_TURN_TOL_DEG short of heading 90 (2026-12-10 late, after the 23:38 run; 10 before): the press finishes the turn while it closes on the wall. At 20 deg short the
     * robot reaches 9.8 in toward the wall from its centre (12.0 at most, at 35 deg), against 12.9 of room at the turn point (x -58.1). Built, not run.
     */
    public static double S_TURN_TOL_DEG = 20.0;
    /**
     * After the turn, a PRESS sideways onto the rear wall before the slide (user, 2026-12-10 late: the 23:26 run turned 6 in off the wall and slid diagonally, never on the wall; it ended at x -59.9,
     * 4 in off): the target S_PRESS_INTO_WALL_IN past the side-flush x at S_PRESS_POWER, ended once still (at most S_PRESS_MAX_SEC). The slide then pushes S_SLIDE_INTO_WALL_IN into the wall
     * (3.0, as the garden slide, which starts on the wall and stays on it; was 1.0).
     */
    public static double S_PRESS_POWER = 0.8, S_PRESS_INTO_WALL_IN = 3.0, S_PRESS_MAX_SEC = 0.6;   // 0.8 in the 23:38 run (on the wall at its limit); 0.4 at 23:50 and 00:01 (both ended 3 in short); 0.6 since 2026-12-11 (user, not run)
    public static double S_SLIDE_POWER = 1.0, S_SLIDE_INTO_WALL_IN = 3.0, S_SLIDE_MAX_SEC = 2.5;
    public static double S_STILL_MIN_SEC = 0.3, S_STILL_IN_PER_S = 3.0;
    public static int S_STILL_LOOPS = 2;
    public static double S_SHOOT_X = -56.0, S_SHOOT_Y = 15.5, S_SHOOT_TRIM_DEG = 0.0;
    /**
     * After the 23:38 run (2026-12-10 late, user: build them; not run): the slide at full power (S_SLIDE_POWER 1.0, was 0.85), the leg back to the shooting spot at full power (S_SHOOT_LEG_POWER, was
     * 0.85), and the blind gather's salvo allowed to be MIXED (S_GATHER_MIXED: both runs gathered a pollen and a nectar and launched them in one sweep at the nectar speed and the nectar servo position;
     * a mixed salvo launches each at its own speed, about 0.5 s longer). The 23:38 run's last element left at 30.76 s.
     */
    public static double S_SHOOT_LEG_POWER = 1.0;
    /**
     * The blind gather's FULL GUARD (user, 2026-12-10 late, after the 23:50 run; built, not run). The 23:50 run jammed its last salvo: the wall flower's forced intake (forceIntakeIn) was never let go, so
     * the intake and the feed wheel ran on at full power after the track was full during the slide, squeezing a fifth pollen against the stack; the arm's ready move stalled at 89 to 91 deg and the salvo
     * stuck there (2.7 to 2.8 A) and gave up. Now: the forced intake is let go when the gather begins (the normal stop at full applies), and with S_GATHER_FULL_GUARD, from the gather's start to the
     * end of the leg back, once the robot reads full (Mechanisms.isFullNow, the fast full by fit) the intake runs OUT (a fifth is pushed out) and the feed wheel stands still (the four on the track kept)
     * until the gather's salvo; latched once tripped. It trips only on a NEW full: armed once the robot reads not full (the 2026-12-11 00:01 run: the wall flower load's full was still set as the
     * gather began, the guard tripped at once and the intake ran OUT the whole gather; nothing came in).
     */
    public static boolean S_GATHER_FULL_GUARD = true;
    /**
     * The guard's timing (user, 2026-12-11; built, not run): it trips once the robot has read full without a break for S_GUARD_TRIP_SEC (151 fast-full episodes in the logs of 2026-12-10 and 11: one
     * shorter than 0.3 s, half 2.3 s or longer); once tripped it lets go (intake IN again, the feed wheel free) only after the robot has read NOT full without a break for S_GUARD_RELEASE_SEC
     * (the 8 episodes under 1 s were all PPPP read as PPP for a moment: the fourth pollen on the feed wheel out of CS1's sight), and it can trip again on the next full.
     */
    public static double S_GUARD_TRIP_SEC = 0.3, S_GUARD_RELEASE_SEC = 1.0;
    public static boolean S_GATHER_MIXED = true;
    /**
     * Daryl's FULL GUARD (user, 2026-12-11, from Supremo's 23:50 jam; built, not run): the same guard as Supremo's blind gather (DuoKit.FullGuard, the timing S_GUARD_TRIP_SEC / S_GUARD_RELEASE_SEC)
     * on the nectar swoop (from the swoop start to the rear launch spot, let go before the mixed salvo) and on the Blue Wall flower (from the ram to the rear launch spot, let go before its salvo).
     */
    public static boolean D2_FULL_GUARD = true;
    /**
     * Daryl's forced intake let go (user, 2026-12-11; built, not run): the audience flower's forceIntakeIn was never let go, so the stop at full was off through the partial salvo, the nectar swoop,
     * the mixed salvo, the wall flower and the park (every Daryl log: one "intake forced IN" line, no release), as in Supremo's 23:50 jam. True: let go after the partial salvo, forced IN again
     * for the Blue Wall flower only, let go after its salvo. CORRECTION 2026-12-11: this has NO EFFECT while the autos call Mechanisms.setIntakeAlwaysOn(true) (every auto since 2026-11-07, user, edc0edf): the intake runs IN the whole auto whatever the count says and nothing stops it at full, forced or not (the autos do not allow the entry-full actions or the keeper). Only an outtake (the full guard) overrides it. Kept, harmless.
     */
    public static boolean D2_FORCED_INTAKE_RELEASE = true;

    // ---- FLOWER SIDE (2026-12-11, the user's design; built, NOT run): the audience-wall start at y 8 (our rear-wall start mirrored across the field, then over y 12), AutonFlowerSide ----
    /** The start (blue frame): back flush to the audience wall at this y, heading 180 (the user, 2026-12-11: y 8; Blaser's Gambit keeps B_START_Y_IN 7.5). */
    public static double FS_START_Y_IN = 8.0;
    /**
     * The preload waits until this many seconds into the auto (aimed, at speed, at the launch-ready angle meanwhile). The DEFAULT of the wait set in INIT (user, 2026-12-11: 6 s, set in INIT):
     * gamepad 1 D-pad up / down adds / takes FS_WAIT_STEP_SEC, kept within 0 and FS_WAIT_MAX_SEC; each INIT starts from this default. 0 = launch as soon as aimed and at speed.
     */
    public static double FS_PRELOAD_NOT_BEFORE_SEC = 6.0, FS_WAIT_STEP_SEC = 0.5, FS_WAIT_MAX_SEC = 15.0;
    /** After the preload the robot drives straight off the wall to this x (blue) before it turns to the flower: the back corners are 10.2 in from the centre, and the centre starts 7.6 in from the wall. */
    public static double FS_CLEAR_X = 56.0;
    /**
     * The audience-wall flower CENTRED (user: "do it centered on the flower"): the approach line on the flower's opening centre, blue y 23.4 (specs/field.md section 3; Solo uses 26.3, Daryl 24.3),
     * straight in at heading 0 (FS_FLOWER_APPROACH_DEG 0: no angled approach; a number turns the pre-position and the ram counterclockwise and caps the ram's turn, as Daryl's 5).
     */
    public static double FS_FLOWER_Y = 23.4, FS_FLOWER_APPROACH_DEG = 0.0;
    /** The flower jostle is cut short at this many seconds into the auto at the latest. */
    public static double FS_FLOWER_JOSTLE_DEADLINE_SEC = 20.0;
    /**
     * The launch spot for the flower salvo AND the nectar salvo (user: "a more centered position on the hive", the same spot for both; 2026-12-11 later: "closer to the wall"): blue (58, 8), on the
     * cell's line between two MEASURED good spots of the 2-D grid, (49.0, 8.1) and the start (63.2, 7.5) (spot-audit 2026-12-11: 1399 ticks/s, residual +7.1). The back is 5.4 in from the audience
     * wall at heading 180, the back corners 2.8 in in a turn. It was (49.0, 8.1) when first built.
     */
    // Trims (user, 2026-12-13): -3 deg = 3 deg to the RIGHT (the heading is counterclockwise-positive) for every Flower Side shot: starting on the audience wall instead of the rear wall may throw the
    // shots off (the 2-D grid's audience side is mostly the rear cell's mirror). Built, not run.
    public static double FS_LAUNCH_X = 58.0, FS_LAUNCH_Y = 8.0, FS_LAUNCH_TRIM_DEG = -3.0, FS_PRELOAD_TRIM_DEG = -3.0;
    /**
     * THE NECTAR (user): one nectar at the loading zone corner nearest us, the inner audience-side corner (blue x 46.6, y 59.1). The swoop goes TOWARD the Blue Wall (user, 2026-12-11; it went along
     * the wall at first): heading 90 with the intake leading, on x FS_NECTAR_X from y FS_SWOOP_START_Y to FS_SWOOP_END_Y at FS_SWOOP_POWER, no settle (the front is 9.9 in ahead of the centre: at
     * y 58.0 it is 3.1 in short of the wall; the front corners are 12.0 in from the centre, so the turn on the way back starts clear of the wall). GUESSES: set FS_NECTAR_X from where the nectar really sits.
     */
    public static double FS_NECTAR_X = 46.6, FS_SWOOP_START_Y = 40.0, FS_SWOOP_END_Y = 58.0, FS_SWOOP_POWER = 0.65, FS_SWOOP_MAX_SEC = 2.0;
    /** The nectar salvo assumes this load (checked against the track sensors before the launch, as Daryl's; a mixed reading launches as a mixed salvo). */
    public static String FS_ASSUMED_LOAD = "N";
    /**
     * The park (user, 2026-12-11): in the loading zone toward its audience-side corner, the REAR toward the Blue Wall (heading 270, blue) and off it by FS_PARK_REAR_GAP_IN (the centre at
     * y = HALF_IN - originFromBack - gap: 57.4 with the 7.6 in back). User, 2026-12-11 later: further toward the audience wall and 4 in more off the Blue Wall (was x 44, gap 2). At x 50 the
     * robot covers x 43.2 to 56.9: 3.4 in of it inside the zone (which ends at x 46.6; only part has to be in), and its rear (y 65.0) is inside the zone's y 59.1 to 70.1. Do not go past about x 52.
     */
    public static double FS_PARK_X = 50.0, FS_PARK_REAR_GAP_IN = 6.0, FS_PARK_HEADING_DEG = 270.0;

    // ---- KAOS PASS (AutonDuoKaosPass, 2026-12-12, user; built, NOT run): for playing with team 8646 KAOS (plan: specs/kaos-auto-plan.md). Blue frame. ----
    /** The garden salvo: ALL 4 garden pollen into the audience cell (Supremo launches a partial 2). */
    public static boolean K_GARDEN_ALL = true;
    /** The nectar carry: the grab start (K_GRAB_X, K_GRAB_START_Y) and the slow approach to K_GRAB_AT_Y at heading 90 (the intake toward the Blue Wall). K_GRAB_X is a first guess: set it from where our 2 nectar sit. */
    public static double K_GRAB_X = 30.0, K_GRAB_START_Y = 44.0, K_GRAB_AT_Y = 60.0, K_GRAB_BACK_Y = 50.0;   // K_GRAB_AT_Y 55 -> 60 (user, 2026-12-12): the front about 1 in off the Blue Wall, the wall jams the nectar firmly into the intake
    /** The intake's power scale during the grab, the approach's power, the arm's block angle past the rest spot (90, user 2026-12-12: where the arm closes the track's entrance). */
    public static double K_GRAB_INTAKE_SCALE = 0.10, K_GRAB_APPROACH_POWER = 0.7, K_GRAB_BLOCK_DEG = 90.0, K_GRAB_APPROACH_MAX_SEC = 1.5;
    /** The back-off from the wall after the grab (user, 2026-12-12: the approach 0.4 -> 0.7 and a fast back-off, since the wall jams the nectar firmly into the intake). */
    public static double K_GRAB_BACK_POWER = 1.0;
    /** The approach ends within this of y K_GRAB_AT_Y (not the coarse 3 in, which could stop the front 4 in off the wall); the approach time limit K_GRAB_APPROACH_MAX_SEC ends it if the nectar stop it short. */
    public static double K_GRAB_AT_TOL_IN = 1.0;
    /** The intake's power scale during the carry to the corner, from the end of the grab's back-off (user, 2026-12-12: 0, the intake STOPPED once we have them; its grip holds them). The usual intake rules stay off. */
    public static double K_CARRY_INTAKE_SCALE = 0.0;
    /** The carry: along y K_CARRY_Y at heading 180 to x K_CARRY_PASS_X (not stopping), then into the rear/Blue Wall corner at (K_CORNER_X, K_CORNER_Y) at heading 135, at K_CARRY_POWER. */
    public static double K_CARRY_Y = 50.0, K_CARRY_PASS_X = -40.0, K_CORNER_X = -57.0, K_CORNER_Y = 57.0, K_CARRY_POWER = 0.7, K_CORNER_MAX_SEC = 2.5;
    /** The release: back off K_RELEASE_BACKOFF_IN along the diagonal (about one nectar) with the intake OUT at K_RELEASE_OUT_SCALE; the outtake runs until the flower pre-position. */
    public static double K_RELEASE_BACKOFF_IN = 5.0, K_RELEASE_OUT_SCALE = 0.3, K_RELEASE_POWER = 0.4;
    /** The dwell at the corner after the back-off, the outtake still on (user, 2026-12-12: a nectar drawn far in, up to the blocking arm, has time to come out; the later wait for tip 2 absorbs it). */
    public static double K_RELEASE_DWELL_SEC = 1.0;
    /** The flower salvo waits until this time into the auto for tip 2 (KAOS's flower salvo into the audience cell; user, 2026-12-12: 21.5). */
    public static double K_FLOWER_SALVO_NOT_BEFORE_SEC = 21.5;
    /** The corner grab: into the corner with the intake on, pressing toward it for K_CORNER_GRAB_SEC (the press target K_CORNER_PRESS_IN further along the diagonal), then the turn to heading -90 in place. */
    public static boolean K_CORNER_GRAB = true;
    public static double K_CORNER_GRAB_SEC = 1.0, K_CORNER_PRESS_IN = 3.0, K_CORNER_PRESS_POWER = 0.35;
    /** The reversed slide's power (user, 2026-12-12: full power, not Supremo's clock rule) and the latest time the blind gather may start (else straight to the park dash). */
    public static double K_SLIDE_POWER = 1.0, K_GATHER_LATEST_START_SEC = 25.5;
    /** The park dash: through the via (D_PARK_VIA_X, D_PARK_VIA_Y) at K_PARK_HEADING_DEG, not stopping, then straight along that heading to the stop pose (K_PARK_X, K_PARK_Y) inside the loading zone
     * (user, 2026-12-12: stop there if there is time, else the coast carries it on); the drive FLOATs from the dash on (K_PARK_FLOAT). */
    public static boolean K_PARK_DASH = true, K_PARK_FLOAT = true;
    public static double K_PARK_HEADING_DEG = 15.0, K_PARK_X = 30.0, K_PARK_Y = 57.4;

    // ---- CLOVER (planned 2026-12-13, the second KAOS auto; NOT built yet): switches built ahead of it ----
    /** Aim while driving on Clover's launch legs (DuoKit.launchLegAimed; user, 2026-12-13, option 1): within C_AIM_LIVE_WITHIN_IN of the spot the heading target is the aim from the live pose. Built, NOT run; no opmode uses it yet. */
    public static boolean C_AIM_WHILE_DRIVING = true;
    public static double C_AIM_LIVE_WITHIN_IN = 12.0;
    /** Clover's launch legs at full power (the others 0.85). */
    public static double C_LAUNCH_LEG_POWER = 1.0;
    /** The 15 ms beam break thread in Clover (the once-per-loop read missed 4 of 33 nectar passes); never run in an auto before. */
    public static boolean C_BEAM_THREAD = true;
    /** THE NECTAR COUNT (the 2026-12-12 log study): TWO when the beam counts C_COUNT_TWO_BLOCKS blocks within C_COUNT_WINDOW_SEC of the swoop leg's start (2 known by +0.55 to +0.80 s; "only 1" safe at +2.0 s),
     *  else TWO when the track reads two nectar letters held C_COUNT_HOLD_SEC (a single nectar can read 2 briefly), else ONE. */
    public static int C_COUNT_TWO_BLOCKS = 2;
    public static double C_COUNT_WINDOW_SEC = 2.0, C_COUNT_HOLD_SEC = 0.5;
    /** The mixed salvo's assumed load (first out first; the swoop nectar are deepest, the blind pollen behind them), checked against the track sensors. */
    public static String C_ASSUMED_LOAD_EARLY = "NNP", C_ASSUMED_LOAD_LATE = "NP";
    /** The mixed salvo not before: EARLY (two nectar, tip 2 done, the rear cell up) at once; LATE (one nectar) after tip 2 from KAOS's flower salvo (as K_FLOWER_SALVO_NOT_BEFORE_SEC). */
    public static double C_MIXED_EARLY_NOT_BEFORE_SEC = 0.0, C_MIXED_LATE_NOT_BEFORE_SEC = 23.0;   // 23.0 (user, 2026-12-13: KAOS keeps its tip detection, tip 2 settles 21.0-24.6 s, 23.0 covers about 69 %); was 21.5
    /** The return after the blind pick: sideways off the rear wall to x = flush + C_RETURN_OFF_WALL_IN at y C_RETURN_Y (heading 90), then the rear spot. */
    public static double C_RETURN_OFF_WALL_IN = 7.0, C_RETURN_Y = 50.0;
    /** THE FAST FLOWER: a pass point on the flower's line at y C_PRE_Y (no stop; slowed to the ram power within C_PRE_SLOW_ZONE_IN), the ram limited to C_RAM_SEC (Supremo 0.6 from a stop at y 38). */
    public static double C_PRE_Y = 44.0, C_PRE_SLOW_ZONE_IN = 8.0, C_PRE_PASS_TOL_IN = 2.5, C_RAM_SEC = 0.45;
    /** The extra press in the LATE case (off: the press only when EARLY, where there is time). */
    public static boolean C_LATE_EXTRA_PRESS = false;
    /** EARLY (time to spare): the Blue Wall flower exactly as Supremo (pre-position stop, 0.6 s ram, extra press, the rear spot); the fast flower only when LATE (user, 2026-12-13). */
    public static boolean C_EARLY_OLD_FLOWER = true;
    /** After the back-out a pass point C_TURN_HOLD_IN along the line to the flower salvo spot at heading 90 (the deployed ramp clear of the stand before the turn). */
    public static double C_TURN_HOLD_IN = 5.0, C_TURN_HOLD_TOL_IN = 2.5;
    /** The flower salvo spot: a MEASURED launch-grid spot (157135: 1359 ticks/s, residual +9.6 deg), 24.2 in from the back-out against 38.4 to the rear spot. */
    public static double C_FLOWER_SPOT_X = -43.1, C_FLOWER_SPOT_Y = 34.8;
    /** The LATE flower salvo from C_FLOWER_SPOT (with the turn hold) instead of the rear spot: OFF (user, 2026-12-13: the fast approach, the original launch spot). */
    public static boolean C_LATE_CLOSER_SPOT = true;   // ON (user, 2026-12-13 late: the 23.0 s late wait needs the time; off earlier the same night)
    /** LATE only: the wall flower jostle ends after at most this many seconds (user, 2026-12-13: 1.0; it took 1.1-2.0 s), so the flower salvo's 4th pollen leaves by about 29.5 s. */
    public static double C_LATE_JOSTLE_MAX_SEC = 1.0;
    /**
     * ZERO (user, 2026-12-13; built, NOT run): no nectar came in from the swoop (beam 0 blocks and an empty track at the rear via, at least C_ZERO_MIN_SEC after the swoop started) means our preload missed
     * and TIP 1 NEVER HAPPENED (the human player puts nectar out only after a tip). Then: no seam blind pick; the fast Blue Wall flower (jostle capped at C_ZERO_JOSTLE_MAX_SEC) and its salvo into the
     * 1st (rear) cell from C_FLOWER_SPOT at once (that cell is still up; this makes tip 1); then the BLIND PICK BACK: via (C_ZB_VIA_X, C_ZB_VIA_Y) east of the flower, along the swoop line y D2_SWOOP_Y
     * from C_ZB_START_X to C_ZB_END_X at C_ZB_POWER (heading 0, the intake leading), intake on under a full guard; the audience spot, not before C_ZERO_AUD_NOT_BEFORE_SEC (tip 1 swung), the salvo
     * into the audience cell; the park straight into the zone. Estimate: flower salvo 16.2-17.1 s, audience salvo 21-22 s, parked about 23.5 s.
     */
    public static boolean C_ZERO_CASE = true;
    /**
     * Supremo ZERO (user, 2026-12-13; ON since 2026-12-13, user; built, NOT run): after the swoop's via, no beam block since the swoop started, no nectar or unknown (?) letter on the track and no rise in the count means our preload missed and tip 1 never
     * happened. Then: no quick pick and no wait; the kept PP (the partial's remainder) into the REAR cell from the rear spot at once (tip 1); the Blue Wall flower as usual; via
     * (S_Z_AUD_VIA_X, S_Z_AUD_VIA_Y) north of the hive to the audience spot (56, 36) and its salvo into the AUDIENCE cell; the park (D_PARK_*) straight from there. Estimate: PP salvo about 12.9 s,
     * flower done about 17.4 s, audience salvo about 20-21 s; then the reversed blind pick at full power and the park, about 29.5 s (tight).
     */
    public static boolean S_ZERO_CASE = true;   // ON (user, 2026-12-13)
    public static double S_Z_AUD_VIA_X = 20.0, S_Z_AUD_VIA_Y = 46.0;
    /** Supremo ZERO's end (user, 2026-12-13): the reversed blind pick at full power (no salvo) via (S_Z_RG_VIA_X, S_Z_RG_VIA_Y), then the park through D_PARK_VIA; estimate parked about 29.5 s. */
    public static double S_Z_RG_VIA_X = -40.0, S_Z_RG_VIA_Y = 46.0, S_Z_RG_SLIDE_POWER = 1.0;
    /** Auton - Volts (user, 2026-12-13; built, NOT run): Supremo's audience spot tucked in 1.0 in from a partner in the audience flower, and the helper raised to keep 1.0 in on the way in (AutonDuoVolts). */
    public static double V_AUD_X = 56.0, V_AUD_Y = 45.3, V_HELPER_X = 36.0, V_HELPER_Y = 44.0;   // V_AUD_Y 44.3 -> 45.3 (user, 2026-12-13: 1 in more toward the loading zone)
    /** Volts launches ALL the garden pollen at the audience spot (user, 2026-12-13): the mixed salvo then assumes only the swoop (and the quick pick). */
    public static boolean V_FULL_AUD_SALVO = true;
    public static String V_ASSUMED_LOAD = "N", V_QP_ASSUMED_LOAD = "NP";
    /** Volts (user, 2026-12-13): the FULL blind pick after the swoop (in place of the quick pick) and the park after the flower salvo (no blind gather). Built, not run. */
    public static boolean V_FULL_BLIND_PICK = true, V_PARK_AFTER_FLOWER = true;
    public static String V_BP_ASSUMED_LOAD = "NP";
    public static double C_ZERO_MIN_SEC = 1.5, C_ZERO_JOSTLE_MAX_SEC = 1.0, C_ZERO_AUD_NOT_BEFORE_SEC = 19.5;
    public static double C_ZB_VIA_X = -10.0, C_ZB_VIA_Y = 46.0, C_ZB_START_X = 2.0, C_ZB_END_X = 44.0, C_ZB_POWER = 0.65, C_ZB_MAX_SEC = 2.5;
}
