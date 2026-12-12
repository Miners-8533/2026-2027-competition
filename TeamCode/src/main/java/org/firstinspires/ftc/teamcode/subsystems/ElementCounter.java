package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.util.Clock;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.broadcom.BroadcomColorSensorImpl;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.lang.reflect.Method;
import java.util.Arrays;

/**
 * Counts and identifies the elements in the transport with four REV Color Sensor V3 named CS1 to CS4, numbered along the
 * track: intake -> CS1 -> CS2 -> CS3 -> CS4 -> flywheel (CS4 is deepest, nearest the flywheel and the pusher arm). CS2 was on the feed ramp
 * from 2026-11-18 to 2026-12-05 (read by a LaunchSensor, since deleted, and not here); it is back between CS1 and CS3 and counts again, so the
 * count is 4 at most and {@link #isFull()} can be true. Its empty baseline was re-measured on 2026-12-05 (the table below; the one from before the move read as OTHER with the track empty) and still wants a check with
 * Color Sensors Test, which was deleted 2026-12-07, see git history (the sensor was a V2 for a while and is a V3 again). From 2026-12-06 this is the robot's own count again (Mechanisms.COUNT_BY_ENTRIES false: the user dropped CS5 as a count); from 2026-11-17 until then it was the CS5 entry count. The count
 * is the number of sensors that see an element. The stack fills from the CS4 end, so the run of elements in a row from
 * CS4 is a check: an element seen without a neighbor toward the flywheel is still moving (or a misread) and sets
 * {@link #hasGap()}, but it still counts as held.
 *
 * Each sensor's slot is EMPTY, POLLEN, RED_NECTAR, BLUE_NECTAR, OTHER, or PUSHER_ARM (CS4 sees the arm; it is not an
 * element). Presence is decided by how far the color shares move from the sensor's own EMPTY readings (the empty views
 * differ from sensor to sensor and brightness contrast against a near wall is small), then the alpha ratio and a nearer
 * distance, with separate on and off thresholds and a debounce so a pollen near a threshold does not flicker. The kind
 * comes from the color shares. The thresholds were measured on the robot (the Color Sensors Test, deleted 2026-12-07 (git history), scored them against
 * labels and shares these same settings) and are in the FTC Dashboard.
 *
 * Reading: each sensor read is two blocking I2C transactions (about 13 ms) and the sensors only refresh every 100 ms, so
 * {@link #update()} reads ONE sensor every READ_PERIOD_MS, cycling (about 4 x READ_PERIOD_MS for a full refresh), and does
 * nothing in between. The reported count changes only after the raw count has been steady (COUNT_RISE_STABLE_MS when it
 * goes up; COUNT_FULL_STABLE_MS when it reaches CAPACITY, so four are certain before the intake stops; COUNT_FALL_STABLE_MS when it goes down), because the end sensor flickers
 * for about a second while an element moves. A fourth element is reported about 1.3 s after it is first seen (COUNT_FULL_STABLE_MS is 1000 since 2026-11-04, was 500: of the 111 stretches with all four sensors lit on 2026-11-03, 79 lasted 0.5 s or more and 59 lasted 1.0 s or more). If a sensor has not been read for STALE_MS the
 * counter is not {@link #isValid() valid}, and callers should not act on it.
 * In a SWEEP ({@link #setSweep}, 2026-12-07: a salvo, a reject, the arm's ready move) the order changes: since 2026-12-08 CS4 is read on EVERY loop by one burst read (CS4_BURST_READ, CS4_EVERY_LOOP_IN_SWEEP),
 * one of CS1 to CS3 on every second loop as well, and CS4 measures its colour every 25 ms (before: one read on every loop, CS4 on every second one).
 *
 * The EMPTY baseline is the table below (first measured 2026-10-31 with the track empty; each sensor re-measured since, the last on 2026-12-05: the dates are at the table). Lighting changes the empty readings,
 * so re-measure it in the pit (the Pit Check shows one read of each empty sensor and whether it matches the table; the Color Sensors Test that measured the medians was deleted 2026-12-07, git history, so take the medians from the TR lines or the raw sample columns of a run with the track empty) and copy them into the table.
 * It cannot be captured automatically at the start of a match, because the robot may already hold elements.
 */
@Config
public class ElementCounter {

    public enum Slot { EMPTY, POLLEN, RED_NECTAR, BLUE_NECTAR, OTHER, PUSHER_ARM }

    /** Software gain: a multiplier clipped at 1.0 (no signal is added), so keep it 1.0. */
    public static double GAIN = 1.0;
    public static double READ_PERIOD_MS = 40.0;
    public static double STALE_MS = 1000.0;
    public static double COUNT_RISE_STABLE_MS = 150.0;
    /** Reaching CAPACITY (FULL, which stops the intake) must be steady this long, so a flicker at CS4 does not read as four. */
    public static double COUNT_FULL_STABLE_MS = 1000.0;   // 500 before 2026-11-04 (user): a sliding pack lit all four sensors for 0.5 to 1 s at a time
    public static double COUNT_FALL_STABLE_MS = 300.0;
    /** The most elements the robot may hold (rule G407). */
    public static int CAPACITY = 4;

    /** Presence turns ON when the color shares move this far from the empty baseline (distance in share space) ... */
    public static double COLOR_SHIFT_ON = 0.05;
    /** ... or alpha is this many times the empty level (and this much above it) ... */
    public static double ALPHA_RATIO_ON = 2.0;
    public static double ALPHA_MIN_RISE = 0.02;
    /** ... or the object is this much nearer than the empty distance. It turns OFF only when all three are below the OFF values. */
    public static double DIST_DROP_ON_CM = 1.5;
    public static double COLOR_SHIFT_OFF = 0.03;
    public static double ALPHA_RATIO_OFF = 1.6;
    public static double DIST_DROP_OFF_CM = 0.8;
    /**
     * CS1 ONLY (2026-12-05, user: the feed wheel is seen as OTHER at CS1): a reading at CS1 that is present but classifies as OTHER counts as an element only if its colour shares are at least this far from CS1's empty baseline. In the 17:56 to 18:54 Mixed Salvo
     * Test logs all 28 CS1 OTHER readings had a shift of 0.071 or less (17 of them an alpha and a distance equal to the empty track's), while the pollen and nectar read at CS1 shifted 0.09 and more (pollen 0.15 on average, blue nectar 0.33). Those false
     * elements made the held count one too high and stopped the intake. Below this CS1 reads EMPTY. 0 turns it off (every present CS1 reading that is not pollen or nectar is OTHER again).
     */
    public static double CS1_OTHER_MIN_SHIFT = 0.08;
    /**
     * CS2 to CS4 (2026-12-07, user; built, NOT run on the robot): the same rule with its own limit. A present reading that classifies as OTHER counts only if its colour shares are at least this far from that sensor's empty
     * baseline; below it the sensor shows the empty track's colour and is only held "present" by its brightness or its distance, so it reads EMPTY. Of the 223 OTHER readings with raw values in the Mixed Salvo Test logs of
     * 2026-12-05 and 12-06, 148 had a shift under 0.05 (CS2 51 of 83, CS3 62 of 83), while no pollen or nectar reading at any sensor was under 0.062. Hand fed, the robot standing: the TRACK RAW lines of the competition
     * TeleOp (Mechanisms.TRACK_RAW_LOG) are there to check it on a driven run. 0 turns it off.
     */
    public static double OTHER_MIN_SHIFT = 0.05;
    /**
     * CS1 to CS3 (2026-12-07, user: "build B at 1.40 behind a switch"; built, NOT run on the robot): a reading that is still OTHER after the rule above (so its colour is away from the empty track's) is a POLLEN when its green is
     * at least POLLEN_RELAXED_GREEN_OVER_BLUE times its blue (and red at most POLLEN_MAX_RED), in place of POLLEN_MIN_GREEN_OVER_BLUE 1.5. A pollen squeezed beside a blue nectar reads just under 1.5 (N P P N read as
     * B O P B from CS1: 0.26/0.44/0.30, 1.9 times the empty brightness, 1.7 cm nearer). Not 1.30: the OTHER readings beside a RED nectar reach a green/blue of 1.29, and a nectar taken for a pollen is the worse mistake
     * (it can jam the flywheel); 14 such readings only, all with the robot standing. Not CS4: its OTHER is also the arm's edge, and two OTHER readings there beside a red nectar would have become pollen. false: 1.5 everywhere.
     */
    public static boolean POLLEN_RELAXED_CS1_TO_CS3 = true;
    public static double POLLEN_RELAXED_GREEN_OVER_BLUE = 1.40;
    /** A new presence state must persist this long before it is reported. */
    public static double DEBOUNCE_MS = 150.0;
    /**
     * CS3 ONLY (2026-12-07, user; built, NOT run on the robot): false leaves the DISTANCE out of CS3's presence test (colour and alpha decide alone). CS3's empty distance wanders: 3.4 to 3.9 cm at 17:45 to 19:17 on
     * 2026-12-05, 4.1 to 4.2 cm from 19:39 to midnight, then down to 3.2 cm by 00:53 (the stored value is 4.10). At 3.2 to 3.3 cm the drop of 0.8 to 0.9 cm sits on DIST_DROP_OFF_CM, so once an element had lit CS3 it stayed
     * present with the empty track's colour and read OTHER: a lone OTHER at CS3 after 10 of the 11 salvos of the 01:00 TeleOp of 2026-12-06, 1.4 to 6.7 s each, and one salvo launched on it at an empty track. The distance
     * does no work at CS3: all 340 pollen and nectar readings there in the Mixed Salvo Test logs of 2026-12-05 and 12-06 were present by colour, and a pollen is only about 1.0 cm nearer than the empty view (under the
     * 1.5 cm ON). true brings the distance back (then re-measure BASE_DIST for CS3 first).
     */
    public static boolean CS3_PRESENCE_BY_DISTANCE = false;
    /**
     * NECTAR EDGE RULE (2026-12-07, user; built, NOT run on the robot): an OTHER reading next to a sensor that reads nectar is that nectar's own edge, not another element, unless all four sensors hold something (then every
     * sensor has its own element, or it is the three-nectar picture of normalizeLetters). A nectar is wider than the sensor spacing, so its edge shows at the next sensor as OTHER. In the TeleOp runs of 2026-12-05 21:29
     * to 2026-12-06 01:00 such an edge was held as an element for seconds (a nectar alone read as N plus an undecided element for 3.2 s; a pollen and a nectar launched as PNN, which reads full when there was room for two
     * more pollen); the salvo sweep showed one nectar each time. Replayed on the 49 labelled loads of the Mixed Salvo Test logs: 1 more right (NN read N?N), none worse; WITHOUT the four-sensor exception it would have
     * taken away a real pollen read as OTHER beside a nectar in 4 packed loads (NPPN read as B O P B from CS1). The slot string in the log (slotsCompact) still shows the O. false: every OTHER counts as before.
     */
    public static boolean NECTAR_EDGE_RULE = true;
    /**
     * A POLLEN AND THREE NECTAR LETTERS ARE A POLLEN AND TWO NECTARS (2026-12-11, user; built, NOT run): four letters, first out first, of a pollen at CS4 and nectar behind it at CS3, CS2 and CS1 (N, or a ? as a nectar's
     * edge, at least two definite N) are "PNN". A pollen and three nectars cannot fit (57.5 + 3 x 85 = 312 deg of the 270), and a nectar is wider than the sensor spacing. The review of 2026-12-05 to 12-11: the CS4 sweep
     * found two nectars behind the pollen in 5 of 5 such loads (about one pollen wasted each as a mixed PNNN). Used by sensedLetters and the LoadTracker alike. false: every letter is an element, as before.
     */
    public static boolean PNNN_IS_PNN = true;
    /**
     * LONE CS3 RULE (2026-12-07, user; built, NOT run on the robot): an OTHER at CS3 with nothing at CS1, CS2 and CS4 is not an element. An element alone in the track rests at CS4, against the arm, and one passing CS3
     * reads as pollen or nectar; both salvos launched on a lone OTHER at CS3 (2026-12-05 22:00 #9, 2026-12-06 01:00 #10) found nothing at any sensor. The main cause is taken away by CS3_PRESENCE_BY_DISTANCE; this
     * catches what is left. false: it counts as before.
     */
    public static boolean LONE_CS3_OTHER_RULE = true;
    /**
     * SWEEP READING (2026-12-07, user: a second check of what was held, from what slides past CS4 in a salvo; built, NOT run on the robot). While the owner says a sweep is on ({@link #setSweep}: a salvo, a reject, the
     * arm's ready move before a launch; the Track Sensor Position Study keeps it on for its whole run) a sensor is read every SWEEP_READ_PERIOD_MS (0: on every loop) in place of READ_PERIOD_MS, and CS4 takes one of every SWEEP_CS4_EVERY reads (2: CS4, CS1, CS4, CS2, CS4, CS3; never
     * under 2, so CS1 to CS3 are still read and the counter stays valid). Before, CS4 was read every 160 to 240 ms: at the arm's 320 deg/s that is 50 to 75 deg between reads, about one pollen (57.5 deg), and the
     * sweep showed only the order of the kinds in a slow mixed salvo. With CS4_FAST_IN_SWEEP CS4 also measures its colour every 25 ms during the sweep, in place of the SDK's 100 ms (the resolution stays the SDK's
     * 16 bit, which is a 25 ms exposure either way, so the brightness scale and the baseline do not change; the proximity, and with it the distance, is not touched). The rate is set by reflection, as for CS5
     * (EntryCounter); if that fails CS4 stays at 100 ms and {@link #cs4RateProblem} says why. Nothing in the count, the slots or the rules changes: this is for the log (Mechanisms.TRACK_READ_LOG). SWEEP_READING false:
     * the reads are as before at all times.
     */
    public static boolean SWEEP_READING = true;
    public static int SWEEP_CS4_EVERY = 2;
    public static double SWEEP_READ_PERIOD_MS = 0.0;
    public static boolean CS4_FAST_IN_SWEEP = true;
    /**
     * CS4 BY ONE BURST READ (2026-12-08, user: "Build the CS4 burst read every loop during salvos"; built, NOT run). The SDK's read of a REV Color Sensor V3 is three I2C transactions (the status, the 9 colour
     * bytes, then the 2 proximity bytes: the "about 13 ms" of a standard read in robot_design/hub-configuration.md). With this on CS4 is read by ONE transaction of 15 bytes from MAIN_STATUS (status, proximity,
     * IR, green, blue, red), as the CS5 thread (EntryCounter) read it: about 7 ms with the main loop running in the CS5 study (its 2-byte proximity read alone was about 3 ms). The bytes are turned into exactly the SDK's numbers (blue x 1.55,
     * red x 1.07, each over 65535 times GAIN, the SDK's alpha formula, and the SDK's proximity-to-inches fit; Hardware 12.0.0, BroadcomColorSensorImpl.updateColors and RevColorSensorV3.inFromOptical), so the
     * shares, the alpha, the distance, the baselines, the limits and the TR lines mean what they meant. CS4 is read this way at ALL times, not only in a sweep: the burst also clears the sensor's "new colour"
     * status bit, and an SDK read that finds the bit clear hands back its own cached colours, which could be from before the sweep. Three failed bursts in a row turn it off for the run (cs4BurstProblem says
     * why); one failure reads that turn by the SDK. false: CS4 is read by the SDK as before.
     */
    public static boolean CS4_BURST_READ = true;
    /**
     * CS4 ON EVERY LOOP IN A SWEEP (2026-12-08, user; built, NOT run): in a sweep CS4 is read on every loop (SWEEP_READ_PERIOD_MS still sets the period, 0 = every loop) and one of CS1 to CS3 as well on one loop in
     * SWEEP_OTHER_EVERY (2), so each of them is read as often as before (one read in six loops) and the counter stays valid. CS4's reads come twice as often: about 9 deg of arm travel apart at the TR logs' 18 deg
     * per 83 ms before. The hub time per loop stays about the same with the burst read (a burst every loop and a 13 ms standard read every second loop, against a standard read every loop before). Two reads in one
     * loop give two TR lines ({@link #readLines}). false: the order of SWEEP_CS4_EVERY as before.
     */
    public static boolean CS4_EVERY_LOOP_IN_SWEEP = true;
    public static int SWEEP_OTHER_EVERY = 2;

    // the SDK's own conversion of a REV Color Sensor V3 read (Hardware 12.0.0): BroadcomColorSensorImpl.updateColors (blue and red scaled, colorSaturation 65535) and RevColorSensorV3.inFromOptical
    private static final int BURST_BYTES = 15;
    private static final double SDK_BLUE_SCALE = 1.55, SDK_RED_SCALE = 1.07, SDK_COLOR_SATURATION = 65535.0;
    private static final double SDK_PROX_A = 325.961, SDK_PROX_BINV = -0.75934, SDK_PROX_C = 26.980, SDK_PROX_MAX_IN = 6.0;
    private static final int BURST_FAILS_TO_STOP = 3;

    /** Pollen: green at least this many times blue (a dim or far pollen reads about 1.5; the empty views read 1.25-1.45), modest red. */
    public static double POLLEN_MIN_GREEN_OVER_BLUE = 1.5;
    public static double POLLEN_MAX_RED = 0.35;
    // RELAXED 2026-12-05 (user), from the 13:29 Intake Count Study run, where nectar sits at two distances from CS2 and CS3 (CS3: 3.1 cm and alpha 0.24 near, 3.7 cm and alpha 0.15 far) and the far
    // reads fell under the old limits: red nectar read red 0.30 / green 0.39 / blue 0.30 (the limit was red 0.35, red not below green), blue nectar 0.19 / 0.38 / 0.43 (the limit was blue 0.44 and 0.08 over green).
    // Replayed on that run's known-load windows: red nectar right 41% -> 79%, blue 67% -> 84%, pollen 99% -> 99%, no read of one kind classified as another. Old values: red 0.35, blue < 0.30, red not below green;
    // blue 0.44, gap 0.08. The empty views (red 0.21-0.25, blue 0.34-0.37), the pusher arm and pollen (green 0.47 and up) stay outside. One run: check against more nectar.
    /** Red nectar: red share at least this (0.30-0.31 far from the sensor, 0.37 nearer, 0.42-0.51 close), red not below blue (less 0.01), green at most RED_NECTAR_MAX_GREEN (pollen's is 0.47 and up), blue under RED_NECTAR_MAX_BLUE. */
    public static double RED_NECTAR_MIN_RED = 0.28;
    public static double RED_NECTAR_MAX_BLUE = 0.34;
    public static double RED_NECTAR_MAX_GREEN = 0.42;
    /** Blue nectar: blue share at least this, and at least BLUE_NECTAR_MIN_BLUE_OVER_GREEN above the green share, with little red. */
    public static double BLUE_NECTAR_MIN_BLUE = 0.40;
    public static double BLUE_NECTAR_MIN_BLUE_OVER_GREEN = 0.04;
    public static double BLUE_NECTAR_MAX_RED = 0.25;
    /** Pusher arm: bluish with GREEN CLOSE TO BLUE (about 0.23 / 0.38 / 0.39); a dim blue nectar has blue well above green. */
    // 2026-11-19 (user, the new normal at CS4): the arm now reads rgb 0.21 to 0.22 / 0.41 to 0.42 / 0.36 to 0.37 at 2.5 to 3.0 cm (Pusher Calibration Test), so the blue floor is 0.34, the green to blue gap 0.10, there is
    // a blue CEILING (blue nectar is 0.44 and up), and the distance is no longer asked for (below).
    public static double ARM_MIN_BLUE = 0.34;
    public static double ARM_MAX_BLUE = 0.42;
    public static double ARM_MAX_RED = 0.28;
    public static double ARM_MAX_GREEN_BLUE_GAP = 0.10;
    /** The arm is only expected at CS4; the Color Sensors Test (deleted 2026-12-07) turned this on to hold it in front of any sensor. */
    public static boolean ARM_ANY_SENSOR = false;
    public static boolean ARM_REQUIRE_DISTANCE = false;   // FALSE 2026-11-19: the arm now reads 2.5 to 3.0 cm, as near as pollen (3.0), so the color alone says arm: pollen's blue is 0.18 to 0.27, nectar's 0.44 and up
    /**
     * The arm reads farther than pollen at CS4 (pollen about 3.0 cm, an empty track about 7.7). 4.0 since 2026-11-05 (was 5.5): with the recolored transport the arm's CENTER reads 5.1 to 5.2 cm and only
     * its shoulders read 5.8 cm or more, so 5.5 accepted only the shoulders: the pusher check saw a crossing 8 to 18 deg wide instead of about 46 and corrected the zero by 14 to 29 deg (and by 94 and 155 deg
     * in two runs) from the wrong center. Checked on the Color Sensor Study of 2026-11-05: no pollen read at CS4 is accepted at 4.0 (0 of 130 still reads).
     */
    public static double ARM_MIN_DIST_CM = 4.0;

    public static final String[] NAMES = {"CS1", "CS2", "CS3", "CS4"};
    public static final int N = NAMES.length;
    public static final int ARM_SENSOR = 3;   // CS4
    /**
     * Empty-track readings: alpha, distance (cm), and the red / green / blue shares, per sensor. RE-MEASURED 2026-11-05 after the rotary transport was
     * recolored (Color Sensor Study step 1, 8 s, 57 reads per sensor, the alpha spread within 0.003): the old values read CS1 to CS3 as lit on an empty track
     * (shifts 0.10, 0.14 and 0.06 against the 0.05 ON threshold); the values before this were alpha 0.062 0.023 0.173 0.039, distance 3.69 5.39 4.11 7.75, shares
     * 0.318/0.389/0.293 0.328/0.429/0.244 0.274/0.402/0.325 0.266/0.403/0.331. Re-measured 2026-11-03 from the empty STILL takes of the
     * Color Sensor Study (874 rows, two runs): CS2's empty view had changed (alpha 0.080 -> 0.023, shares 0.29/0.42/0.29 -> 0.33/0.43/0.24), which put it 0.06 from
     * the old baseline, over the 0.05 ON threshold, so the empty track read one POLLEN at CS2 for good and the count was always one too high. (Measured
     * 2026-10-31: alpha 0.077 0.080 0.173 0.038, distance 3.68 5.23 4.11 7.87, shares 0.32/0.38/0.30 0.29/0.42/0.29 0.28/0.40/0.32 0.30/0.39/0.31.)
     * Lighting and the sensor views change: re-measure in the pit (the Color Sensor Study is deleted: medians of an empty track from the TR lines or the raw sample columns of any run) and copy them here.
     */
    // CS4 re-measured 2026-11-19 (user: the new normal for this sensor): its empty view now reads about 3 cm, not 7.7 (the 19:53 TeleOp read 6.1 to 6.9, every run from 21:45 on 2.7 to 2.9). The Pusher
    // Calibration Test's two empty baselines, the arm at HOLD (alpha 0.078, 2.74 cm, 0.237/0.429/0.335) and the arm 40 deg past it (0.055, 3.13 cm, 0.263/0.430/0.306), averaged, so both are within about 0.02 of it.
    // CS4 REPLACED (a new sensor, 2026-11-21, user) and re-measured the same day with the Pusher Calibration Test (robot-logs/2026-11-21/093545_bringup.log), the arm at HOLD as always: alpha 0.128, 4.53 cm,
    // 0.248/0.415/0.337 (the old sensor's last values were 0.067, 2.94 cm, 0.250/0.430/0.320; against those the new sensor's empty view read 2.6 times the alpha, a phantom element). With the arm far away the new
    // sensor reads alpha 0.094 and 0.277/0.412/0.311 (a shift of 0.039, under the 0.05 ON threshold); the arm at its center reads alpha 0.28 to 0.38 (2.2 to 3.0 times the baseline), 3.5 to 3.9 cm, 0.23/0.41/0.36.
    // CS3 re-measured 2026-11-21 (user, after the Novi Qualifier), from the same Pusher Calibration Test (093545_bringup.log, the robot empty): alpha 0.575, 3.51 cm, 0.230/0.428/0.343. The stored values were
    // 0.353, 3.92 cm, 0.226/0.414/0.360: against them the empty CS3 read 1.63 to 1.66 times the alpha, over ALPHA_RATIO_OFF (1.6), so once the first pollen of a run had passed it CS3 never read empty again. It
    // showed OTHER whenever nothing was in front of it and counted as one element all day: every pusher check was skipped ("the robot did not read empty") and the held count read up to one too high.
    // CS2 re-measured 2026-12-05 (user: it is a V3 again, back between CS1 and CS3; the old values 0.109, 5.20 cm, 0.220/0.448/0.332 read as OTHER with the track empty, shift 0.055 over the 0.05 ON threshold).
    // PROVISIONAL, from the Intake Count Study run of 12:10:53 (robot-logs/2026-12-05/121053_bringup.log: 108 rows of an empty track, alpha 0.125 to 0.130, 5.7 to 6.1 cm); the shares are not in that log, they are the
    // ones that give its shift of 0.055 against the old values, with red at 0.22 as the four Pit Check readings of that morning (0.22/0.41/0.36 to 0.37). Measure it properly (the Color Sensors Test is deleted, 2026-12-07).
    // CS1 re-measured 2026-12-05 (user: update the baseline), from the Feed Wheel Assessment of 12:57 (robot-logs/2026-12-05/125718_bringup.log, the track empty, the wheel stopped at 12 positions and running at three powers,
    // the clearest 40% of 901 stopped readings, none of the 2292 readings read as an element): alpha 0.035, 8.26 cm, 0.211/0.422/0.367. The stored values (0.209, 3.60 cm, 0.238/0.410/0.352) were from before CS1's view
    // changed: against them the empty CS1 sat at a shift of about 0.033, over the 0.03 OFF threshold, so once anything had lit CS1 it never read empty again (93% of the 611 CS1-occupied readings with nothing in the track
    // of the 12:58 run were this empty view). The feed wheel is NOT seen by CS1.
    // CS3 alpha and distance re-measured 2026-12-05 (user), PROVISIONAL, from the 12:58 Intake Count Study run (robot-logs/2026-12-05/125822_bringup.log): the 2451 readings at which CS3's slot read clear give alpha 0.153
    // (10th to 90th percentile 0.148 to 0.155), 4.1 cm (4.0 to 4.2) and a colour shift of 0.005 against the shares below, which stay. The stored alpha 0.575 and 3.51 cm were far above and nearer than the real empty view, so
    // alpha and distance could never show a dim element at CS3 (colour alone did). Measure it properly (the Color Sensors Test is deleted, 2026-12-07).
    private static final double[] BASE_ALPHA = {0.035, 0.126, 0.153, 0.128};
    private static final double[] BASE_DIST = {8.26, 5.80, 4.10, 4.53};
    private static final double[][] BASE_SHARES = {{0.211, 0.422, 0.367}, {0.220, 0.409, 0.371}, {0.230, 0.428, 0.343}, {0.248, 0.415, 0.337}};

    private final NormalizedColorSensor[] color = new NormalizedColorSensor[N];
    private final DistanceSensor[] distance = new DistanceSensor[N];
    private final boolean[] present = new boolean[N];
    private final boolean[] candidate = new boolean[N];
    private final long[] candidateSinceNs = new long[N];
    private final Slot[] slot = new Slot[N];
    private final Slot[] rawSlot = new Slot[N];   // the kind at the last read, without the presence debounce (readSlot)
    private final long[] readAtNs = new long[N];
    private final int[] readCount = new int[N];
    private final double[] lastAlpha = new double[N];
    private final double[] lastDist = new double[N];
    private final double[][] lastShares = new double[N][3];
    private boolean armCountIgnored = false;
    private boolean allCountIgnored = false;
    private boolean armNear = false;
    private long countIgnoredUntilNs = 0L;
    private int nextSensor = 0;
    private long lastReadNs = 0L;
    private boolean sweep = false, cs4Fast = false;
    private int sweepTurn = 0;
    private int lastRead = -1;
    private char lastMark = ' ';
    private final int[] made = new int[2];          // the sensors read in the last update(), in order (two in a sweep loop with CS4_EVERY_LOOP_IN_SWEEP)
    private final char[] madeMark = new char[2];
    private int madeN = 0;
    private final double[] sense = new double[5];   // one read: red, green, blue (0..1, the SDK's normalized values), alpha, distance cm
    private int burstFailsInARow = 0;
    private String cs4BurstProblem = null;
    private long cs4Bursts = 0L;
    private long readSeq = 0L;
    private Method lsRate = null;
    private String cs4RateProblem = null;
    private int stableCount = 0;
    private int rawCount = 0;
    private long rawSinceNs = 0L;

    private ElementCounter(HardwareMap hardwareMap) {
        for (int i = 0; i < N; i++) {
            color[i] = hardwareMap.get(NormalizedColorSensor.class, NAMES[i]);
            distance[i] = hardwareMap.tryGet(DistanceSensor.class, NAMES[i]);
            color[i].setGain((float) GAIN);
            if (color[i] instanceof ColorSensor) ((ColorSensor) color[i]).enableLed(true);
        }
        Arrays.fill(slot, Slot.EMPTY);
        Arrays.fill(rawSlot, Slot.EMPTY);
    }

    /** The counter if all four sensors CS1 to CS4 are configured, else null (a robot without them still runs). */
    public static ElementCounter tryCreate(HardwareMap hardwareMap) {
        for (int i = 0; i < N; i++) {
            if (hardwareMap.tryGet(NormalizedColorSensor.class, NAMES[i]) == null) return null;
        }
        return new ElementCounter(hardwareMap);
    }

    // ---- classification (the Color Sensors Test, deleted 2026-12-07, shared it so the two could not drift apart) ----

    /** Whether something is present at a sensor, given its readings, its empty baseline, and whether it was present. Thresholds with hysteresis, no debounce. */
    public static boolean presenceNext(boolean wasPresent, double shareR, double shareG, double shareB, double alpha, double dist,
                                       double baseR, double baseG, double baseB, double baseAlpha, double baseDist) {
        double shift = Math.sqrt(Math.pow(shareR - baseR, 2) + Math.pow(shareG - baseG, 2) + Math.pow(shareB - baseB, 2));
        double ratio = alpha / Math.max(baseAlpha, 1e-6);
        double rise = alpha - baseAlpha;
        double drop = Double.isNaN(dist) ? 0.0 : baseDist - dist;
        boolean on = shift >= COLOR_SHIFT_ON || (ratio >= ALPHA_RATIO_ON && rise >= ALPHA_MIN_RISE) || drop >= DIST_DROP_ON_CM;
        boolean off = shift < COLOR_SHIFT_OFF && ratio < ALPHA_RATIO_OFF && drop < DIST_DROP_OFF_CM;
        return wasPresent ? !off : on;
    }

    /** The distance the presence test of this sensor (0 = CS1) is given: its reading, or NaN (the test then leaves the distance out) for CS3 while CS3_PRESENCE_BY_DISTANCE is false. */
    public static double distanceForPresence(int sensor, double distCm) {
        return sensor == 2 && !CS3_PRESENCE_BY_DISTANCE ? Double.NaN : distCm;
    }

    /** True if a reading looks like sensor i's EMPTY baseline: nothing in the track in front of it, and the lighting as measured (for the pit check). */
    public static boolean looksEmpty(int sensor, double shareR, double shareG, double shareB, double alpha, double dist) {
        return !presenceNext(false, shareR, shareG, shareB, alpha, distanceForPresence(sensor, dist),
                BASE_SHARES[sensor][0], BASE_SHARES[sensor][1], BASE_SHARES[sensor][2], BASE_ALPHA[sensor], BASE_DIST[sensor]);
    }

    /** What a PRESENT object is, from its color shares (and distance, for the arm). */
    public static Slot classify(int sensor, double red, double green, double blue, double distCm) {
        if ((ARM_ANY_SENSOR || sensor == ARM_SENSOR) && (!ARM_REQUIRE_DISTANCE || distCm >= ARM_MIN_DIST_CM)
                && blue >= ARM_MIN_BLUE && blue <= ARM_MAX_BLUE && red <= ARM_MAX_RED && Math.abs(green - blue) <= ARM_MAX_GREEN_BLUE_GAP) return Slot.PUSHER_ARM;
        if (red >= RED_NECTAR_MIN_RED && red >= blue - 0.01 && green <= RED_NECTAR_MAX_GREEN && blue < RED_NECTAR_MAX_BLUE) return Slot.RED_NECTAR;
        if (blue >= BLUE_NECTAR_MIN_BLUE && blue - green >= BLUE_NECTAR_MIN_BLUE_OVER_GREEN && red <= BLUE_NECTAR_MAX_RED) return Slot.BLUE_NECTAR;
        if (green >= POLLEN_MIN_GREEN_OVER_BLUE * blue && red <= POLLEN_MAX_RED) return Slot.POLLEN;
        return Slot.OTHER;
    }

    // ---- running ----

    /** Call once per loop. Reads one sensor every READ_PERIOD_MS; in a sweep CS4 on every loop and one of the other three on one loop in SWEEP_OTHER_EVERY (CS4_EVERY_LOOP_IN_SWEEP). */
    public void update() {
        long now = Clock.nanoTime();
        madeN = 0;
        if ((now - lastReadNs) / 1e6 >= (sweep ? SWEEP_READ_PERIOD_MS : READ_PERIOD_MS)) {
            lastReadNs = now;
            if (sweep && CS4_EVERY_LOOP_IN_SWEEP) {
                readSensor(ARM_SENSOR, now);   // a sweep: CS4 on every loop ...
                int every = Math.max(1, SWEEP_OTHER_EVERY);
                if (sweepTurn++ % every == every - 1) {   // ... and one of the other three on one loop in SWEEP_OTHER_EVERY
                    if (nextSensor == ARM_SENSOR) nextSensor = (nextSensor + 1) % N;
                    readSensor(nextSensor, now);
                    nextSensor = (nextSensor + 1) % N;
                }
            } else {
                int i;
                if (sweep && sweepTurn++ % Math.max(2, SWEEP_CS4_EVERY) == 0) {
                    i = ARM_SENSOR;   // a sweep: CS4 has its own turns
                } else {
                    if (sweep && nextSensor == ARM_SENSOR) nextSensor = (nextSensor + 1) % N;   // ... and is left out of the cycle of the other three
                    i = nextSensor;
                    nextSensor = (nextSensor + 1) % N;
                }
                readSensor(i, now);
            }
        }
        if (frozen) return;   // the pusher lock: the sensors are still read (and logged) but the count stays where it was
        // the count changes only after the raw count has been steady for the COUNT_RISE / FULL / FALL_STABLE_MS of its direction
        int raw = elementsSeen();
        if (raw != rawCount) {
            rawCount = raw;
            rawSinceNs = now;
        }
        double steadyMs = rawCount < stableCount ? COUNT_FALL_STABLE_MS
                : rawCount >= CAPACITY ? COUNT_FULL_STABLE_MS : COUNT_RISE_STABLE_MS;
        if (rawCount != stableCount && (now - rawSinceNs) / 1e6 >= steadyMs) stableCount = rawCount;
    }

    /**
     * One read of sensor i into {@link #sense}: red, green, blue (the SDK's normalized 0..1), alpha (the SDK's brightness), distance (cm, NaN without one). Returns true when it was CS4's burst read
     * (CS4_BURST_READ), false when the SDK read it.
     */
    private boolean senseNow(int i) {
        if (i == ARM_SENSOR && CS4_BURST_READ && cs4BurstProblem == null) {
            try {
                if (!(color[i] instanceof BroadcomColorSensorImpl)) throw new IllegalStateException("CS4 is not a REV Color Sensor V3");
                byte[] d = ((BroadcomColorSensorImpl) color[i]).read(BroadcomColorSensor.Register.MAIN_STATUS, BURST_BYTES);
                if (d == null || d.length < BURST_BYTES) throw new IllegalStateException("a burst of " + (d == null ? 0 : d.length) + " bytes");
                // bytes: 0 MAIN_STATUS, 1-2 PS_DATA, 3-5 IR, 6-8 green, 9-11 blue, 12-14 red (the SDK reads the low 16 bits of each 3-byte colour, as here)
                int prox = u16(d, 1) & 0x7FF;
                int green = u16(d, 6);
                int blue = (int) Math.max(0, Math.min(65535, (int) (SDK_BLUE_SCALE * u16(d, 9))));
                int red = (int) Math.max(0, Math.min(65535, (int) (SDK_RED_SCALE * u16(d, 12))));
                float gain = color[i].getGain();
                sense[0] = Math.max(0f, Math.min(1f, (float) red * gain / (float) SDK_COLOR_SATURATION));
                sense[1] = Math.max(0f, Math.min(1f, (float) green * gain / (float) SDK_COLOR_SATURATION));
                sense[2] = Math.max(0f, Math.min(1f, (float) blue * gain / (float) SDK_COLOR_SATURATION));
                float avg = (float) (red + green + blue) / 3;
                sense[3] = (float) (-(65535f / (Math.pow(avg, 2) + 65535)) + 1);
                double inches = prox <= SDK_PROX_C ? SDK_PROX_MAX_IN : Math.min(Math.pow((prox - SDK_PROX_C) / SDK_PROX_A, SDK_PROX_BINV), SDK_PROX_MAX_IN);
                sense[4] = distance[i] != null ? DistanceUnit.CM.fromUnit(DistanceUnit.INCH, inches) : Double.NaN;
                burstFailsInARow = 0;
                cs4Bursts++;
                return true;
            } catch (Throwable e) {
                if (++burstFailsInARow >= BURST_FAILS_TO_STOP) cs4BurstProblem = "three CS4 burst reads in a row failed (" + e + "): CS4 is read by the SDK for the rest of the run";
            }
        }
        NormalizedRGBA c = color[i].getNormalizedColors();
        sense[0] = c.red;
        sense[1] = c.green;
        sense[2] = c.blue;
        sense[3] = c.alpha;
        sense[4] = distance[i] != null ? distance[i].getDistance(DistanceUnit.CM) : Double.NaN;
        return false;
    }

    private static int u16(byte[] d, int i) {
        return (d[i] & 0xFF) | ((d[i + 1] & 0xFF) << 8);
    }

    private void readSensor(int i, long now) {
        boolean burst = senseNow(i);
        double d = sense[4];
        double sum = sense[0] + sense[1] + sense[2] + 1e-9;
        double shareR = sense[0] / sum, shareG = sense[1] / sum, shareB = sense[2] / sum;
        lastAlpha[i] = sense[3];
        lastDist[i] = d;
        lastShares[i][0] = shareR;
        lastShares[i][1] = shareG;
        lastShares[i][2] = shareB;
        readAtNs[i] = now;
        readCount[i]++;

        boolean raw = presenceNext(present[i], shareR, shareG, shareB, sense[3], distanceForPresence(i, d),
                BASE_SHARES[i][0], BASE_SHARES[i][1], BASE_SHARES[i][2], BASE_ALPHA[i], BASE_DIST[i]);
        if (raw != candidate[i]) {
            candidate[i] = raw;
            candidateSinceNs[i] = now;
        }
        if (candidate[i] != present[i] && (now - candidateSinceNs[i]) / 1e6 >= DEBOUNCE_MS) present[i] = candidate[i];
        slot[i] = present[i] ? kindOf(i, shareR, shareG, shareB, d) : Slot.EMPTY;
        rawSlot[i] = raw ? kindOf(i, shareR, shareG, shareB, d) : Slot.EMPTY;
        if (isKind(slot[i])) kindReads++;

        lastRead = i;
        lastMark = !sweep ? ' ' : i == ARM_SENSOR && burst ? 'b' : i == ARM_SENSOR && cs4Fast ? 'f' : 's';
        if (madeN < made.length) {
            made[madeN] = i;
            madeMark[madeN] = lastMark;
            madeN++;
        }
        readSeq++;
    }

    /** The kind of what sensor i sees at this read (the colour shares and the distance), with the OTHER corrections; used for both the debounced slot and the raw one. */
    private Slot kindOf(int i, double shareR, double shareG, double shareB, double d) {
        Slot k = classify(i, shareR, shareG, shareB, d);
        double otherMin = i == 0 ? CS1_OTHER_MIN_SHIFT : OTHER_MIN_SHIFT;
        if (k == Slot.OTHER && otherMin > 0.0) {
            double shift = Math.sqrt(Math.pow(shareR - BASE_SHARES[i][0], 2) + Math.pow(shareG - BASE_SHARES[i][1], 2) + Math.pow(shareB - BASE_SHARES[i][2], 2));
            if (shift < otherMin) k = Slot.EMPTY;   // the empty track's colour (at CS1 also the wheel), held present by brightness or distance: not an element
        }
        if (k == Slot.OTHER && POLLEN_RELAXED_CS1_TO_CS3 && i != ARM_SENSOR && shareG >= POLLEN_RELAXED_GREEN_OVER_BLUE * shareB && shareR <= POLLEN_MAX_RED) {
            k = Slot.POLLEN;   // a pollen just under the usual green/blue limit (squeezed beside a nectar)
        }
        return k;
    }

    /**
     * What sensor i saw at its LAST read, without the presence debounce (DEBOUNCE_MS 150) that {@link #slot} has (2026-12-07, for the mixed salvo's CS4 gate: the debounce would keep a nectar that has just left on
     * the screen for 150 ms). EMPTY when the read looked empty. Together with {@link #readCount} it tells a new read from an old one.
     */
    public Slot readSlot(int i) {
        return rawSlot[i];
    }

    /**
     * SWEEP READING on or off (see SWEEP_READING): call every loop with whether the arm is sweeping the load past CS4. A change costs one hub write (CS4's colour rate) when CS4_FAST_IN_SWEEP is on.
     */
    public void setSweep(boolean on) {
        boolean want = on && SWEEP_READING;
        if (want == sweep) return;
        sweep = want;
        sweepTurn = 0;
        setCs4Fast(want && CS4_FAST_IN_SWEEP);
    }

    /** CS4's colour measurement rate: 25 ms (fast) or the SDK's 100 ms, at the SDK's own resolution. After a failure it is not tried again. */
    private void setCs4Fast(boolean fast) {
        if (fast == cs4Fast || cs4RateProblem != null) return;
        try {
            if (!(color[ARM_SENSOR] instanceof BroadcomColorSensorImpl)) throw new IllegalStateException("CS4 is not a REV Color Sensor V3");
            if (lsRate == null) {
                lsRate = BroadcomColorSensorImpl.class.getDeclaredMethod("setLSRateAndRes", BroadcomColorSensor.LSResolution.class, BroadcomColorSensor.LSMeasurementRate.class);
                lsRate.setAccessible(true);
            }
            lsRate.invoke(color[ARM_SENSOR], BroadcomColorSensor.Parameters.lightSensorResolution, fast ? BroadcomColorSensor.LSMeasurementRate.R25ms : BroadcomColorSensor.LSMeasurementRate.R100ms);
            cs4Fast = fast;
        } catch (Exception e) {
            cs4RateProblem = String.valueOf(e);
        }
    }

    /** Null, or why CS4's burst read was turned off for the run (CS4_BURST_READ; it is then read by the SDK). */
    public String cs4BurstProblem() {
        return cs4BurstProblem;
    }

    /** CS4 burst reads so far (CS4_BURST_READ). */
    public long cs4Bursts() {
        return cs4Bursts;
    }

    /** Null, or why CS4's colour rate could not be changed (it then stays where it was). */
    public String cs4RateProblem() {
        return cs4RateProblem;
    }

    /** True while the sweep reading is on. */
    public boolean isSweep() {
        return sweep;
    }

    /** Goes up by one with every sensor read (the owner logs the lines of {@link #readLines} when it changes). */
    public long readSeq() {
        return readSeq;
    }

    /**
     * The read just made, as one short log line: "TR", the sensor (1 to 4), its slot letter, the red, green and blue shares and the alpha in thousandths, the distance in cm, the arm angle given (the caller's, as the
     * sample column pusher_deg; "-" when unknown), then, in a sweep, "s" for a read, "f" for CS4 at its 25 ms rate read by the SDK, or "b" for CS4 by its burst read (CS4_BURST_READ; at the 25 ms rate too unless
     * {@link #cs4RateProblem} says otherwise). For example "TR 4 P 262 441 297 193 2.41 31.2 b". Empty before the first read. A loop can make two reads in a sweep: use {@link #readLines} to log them all.
     */
    public String readLine(double armDeg) {
        return lastRead < 0 ? "" : lineFor(lastRead, lastMark, armDeg);
    }

    /** One line ({@link #readLine}'s form) for each read made by the last {@link #update}, in the order made; none when it read nothing. Both carry the same arm angle (the same loop). */
    public String[] readLines(double armDeg) {
        String[] out = new String[madeN];
        for (int k = 0; k < madeN; k++) out[k] = lineFor(made[k], madeMark[k], armDeg);
        return out;
    }

    /** True when read k of the last update was a sweep read (marked s, f or b in its TR line). */
    public boolean madeInSweep(int k) {
        return madeMark[k] != ' ';
    }

    private String lineFor(int i, char mark, double armDeg) {
        StringBuilder s = new StringBuilder(48);
        s.append("TR ").append(i + 1).append(' ').append(symbol(slot[i]))
                .append(' ').append(Math.round(lastShares[i][0] * 1000.0)).append(' ').append(Math.round(lastShares[i][1] * 1000.0)).append(' ').append(Math.round(lastShares[i][2] * 1000.0))
                .append(' ').append(Math.round(lastAlpha[i] * 1000.0)).append(' ');
        if (Double.isNaN(lastDist[i])) s.append('-');
        else s.append(Math.round(lastDist[i] * 100.0) / 100.0);
        s.append(' ');
        if (Double.isNaN(armDeg)) s.append('-');
        else s.append(Math.round(armDeg * 10.0) / 10.0);
        if (mark != ' ') s.append(' ').append(mark);
        return s.toString();
    }

    /**
     * COUNT KINDS WHILE IGNORED (2026-12-08, user; built, NOT run): while the count is ignored (a pusher check, its sweep, the hold-off after it, a re-home), a sensor that reads a POLLEN or a NECTAR still counts; only
     * OTHER (and the arm) is left out, which is what the ignoring is for: the arm reads OTHER or PUSHER_ARM, never a pollen or a nectar (37 sweeps of 2026-12-05 to 12-08: every pollen and nectar read in a sweep
     * was a real element). The Hat Trick of 2026-12-08 19:11 (hub clock): two garden pollen read PP.. and ..PP for 2.5 s while the check swept, the count stayed 0, and the lock froze it at 0 (0 held (..PP)). false: as before.
     */
    public static boolean COUNT_KINDS_WHILE_IGNORED = true;

    private static boolean isKind(Slot s) {
        return s == Slot.POLLEN || s == Slot.RED_NECTAR || s == Slot.BLUE_NECTAR;
    }

    /** Reads, on any sensor, that classified as a pollen or a nectar since power-up (the pusher check's abort counts them; never reset). */
    public long kindReadCount() {
        return kindReads;
    }

    private long kindReads = 0L;

    private boolean isElement(int i) {
        boolean ignored = allCountIgnored || Clock.nanoTime() < countIgnoredUntilNs || (i == ARM_SENSOR && armCountIgnored);
        if (ignored && COUNT_KINDS_WHILE_IGNORED && isKind(slot[i])) return true;
        if (allCountIgnored || Clock.nanoTime() < countIgnoredUntilNs) return false;
        if (i == ARM_SENSOR && armCountIgnored) return false;
        if (i == ARM_SENSOR && armNear && slot[i] == Slot.OTHER) return false;   // the edge of the arm in CS4's view, not an element
        if (otherIsNotElement(i)) return false;   // a nectar's edge, or a lone OTHER at CS3
        return slot[i] != Slot.EMPTY && slot[i] != Slot.PUSHER_ARM;
    }

    /** Something other than the arm is read at sensor j (an OTHER at CS4 with the arm near is the arm's edge). */
    private boolean holdsSomething(int j) {
        return slot[j] != Slot.EMPTY && slot[j] != Slot.PUSHER_ARM && !(j == ARM_SENSOR && armNear && slot[j] == Slot.OTHER);
    }

    /** True when sensor i reads OTHER and one of the two rules says it is not an element: NECTAR_EDGE_RULE (next to a nectar, not all four sensors holding something) or LONE_CS3_OTHER_RULE (CS3, the other three empty). */
    private boolean otherIsNotElement(int i) {
        if (slot[i] != Slot.OTHER) return false;
        int holding = 0;
        for (int j = 0; j < N; j++) if (holdsSomething(j)) holding++;
        if (LONE_CS3_OTHER_RULE && i == 2 && holding == 1) return true;
        return NECTAR_EDGE_RULE && holding < N && ((i > 0 && isNectar(slot[i - 1])) || (i < N - 1 && isNectar(slot[i + 1])));
    }

    /**
     * While the pusher check moves the arm across CS4, the edge of the arm can read as "other" and would count as an element.
     * True keeps CS4 out of the count (CS4 is still read, and {@link #pusherArmSeen} still works) until set false.
     */
    public void ignoreArmSensorCount(boolean on) {
        armCountIgnored = on;
    }

    /**
     * Tells the counter the pusher arm is where CS4 can see part of it. CS4 then reads the arm's edge as "other" (and flickers between that
     * and the arm itself) for as long as the arm rests there, which counted as an element: 2026-11-01 logs show the arm resting 5-15 deg
     * past HOLD, its usual rest, read "other" about a quarter of the time. An "other" at CS4 is then not counted; pollen and nectar still are.
     */
    public void setArmNear(boolean near) {
        armNear = near;
    }

    /**
     * True keeps ALL four sensors out of the count until set false. A pusher sweep turns the arm through the whole track, past CS1 to
     * CS3 as well, and the arm reads as "other" there (the 2026-11-01 manual sweep was aborted at CS1 for "an element in the robot").
     */
    public void ignoreAllCount(boolean on) {
        allCountIgnored = on;
    }

    /** Keeps all sensors out of the count for this many seconds from now (the arm's last readings as it leaves their view). */
    public void ignoreCountFor(double seconds) {
        countIgnoredUntilNs = Clock.nanoTime() + (long) (seconds * 1e9);
    }

    private boolean frozen = false;

    /**
     * True holds the reported count where it is (the sensors are still read, so the slots can be logged). The pusher lock uses it: with the arm parked across the entrance the
     * arm may read as an element at one of the sensors, and nothing can enter or leave while it is locked. Set false and the count follows the sensors again after the usual steady time.
     */
    public void setFrozen(boolean on) {
        setFrozen(on, false);
    }

    /**
     * requalifyFull (only when releasing): a reported FULL drops to CAPACITY - 1 if the sensors still read CAPACITY, so FULL has to be confirmed again by the normal COUNT_FULL_STABLE_MS
     * (used when the operator forces the intake IN through the pusher lock: the robot is locked again as soon as the sensors have shown full for that long, with no further wait).
     */
    public void setFrozen(boolean on, boolean requalifyFull) {
        if (on == frozen) return;
        frozen = on;
        if (!on) {
            rawCount = elementsSeen();
            rawSinceNs = Clock.nanoTime();
            if (requalifyFull && stableCount >= CAPACITY && rawCount >= CAPACITY) stableCount = CAPACITY - 1;
        }
    }

    public boolean isFrozen() {
        return frozen;
    }

    /** Sensors that currently see an element (not the pusher arm). */
    private int elementsSeen() {
        int n = 0;
        for (int i = 0; i < N; i++) if (isElement(i)) n++;
        return n;
    }

    /** Elements in a row from CS4 (the flywheel end) back toward CS1: the expected fill order. */
    private int contiguousFromFlywheelEnd() {
        int n = 0;
        for (int i = N - 1; i >= 0; i--) {
            if (isElement(i)) n++;
            else if (otherIsNotElement(i)) continue;   // a nectar's edge is part of the run
            else break;
        }
        return n;
    }

    // ---- results ----

    /** True once every sensor has been read recently. Do not act on the counter while this is false. */
    public boolean isValid() {
        long now = Clock.nanoTime();
        for (int i = 0; i < N; i++) {
            if (readAtNs[i] == 0L || (now - readAtNs[i]) / 1e6 > STALE_MS) return false;
        }
        return true;
    }

    /** Elements held (sensors that see an element), steady for COUNT_RISE_STABLE_MS / COUNT_FALL_STABLE_MS. */
    public int count() {
        return stableCount;
    }

    public boolean isFull() {
        return stableCount >= CAPACITY;
    }

    /** True if an element is seen that is not part of the run from CS4 (still moving, or a misread). It still counts as held. */
    public boolean hasGap() {
        return elementsSeen() != contiguousFromFlywheelEnd();
    }

    /** What sensor i (0 = CS1) sees right now. */
    public Slot slot(int i) {
        return slot[i];
    }

    /** The element at the deepest slot (it launches first), or EMPTY if CS4 holds none. */
    public Slot next() {
        return isElement(N - 1) ? slot[N - 1] : Slot.EMPTY;
    }

    public int countOf(Slot kind) {
        int n = 0;
        for (int i = 0; i < N; i++) if (slot[i] == kind) n++;
        return n;
    }

    /** True for a slot read as nectar of either colour (the colour does not matter for the flywheel position, the capacity or the jam risk). OTHER is NOT counted: it is also the edge of a pollen. */
    public static boolean isNectar(Slot s) {
        return s == Slot.RED_NECTAR || s == Slot.BLUE_NECTAR;
    }

    /** How many sensors read nectar, whichever colour (a nectar spans more than one sensor, so this is a sensor count, not an element count). */
    public int nectarSensors() {
        int n = 0;
        for (int i = 0; i < N; i++) if (isNectar(slot[i])) n++;
        return n;
    }

    /**
     * The slots as a load string, first out first (CS4 is deepest and launches first): P pollen, N nectar of either colour, ? something unclassified (OTHER), A the pusher arm; empty slots are left out.
     * The same letters as the Mixed Salvo Test's sensed order (2026-12-05).
     */
    public String sensedLetters() {
        return normalizeLetters(rawLetters());
    }

    /**
     * Four nectars can NEVER fit under the four sensors (user, 2026-12-05): a nectar is wide, so three packed nectars cover all four sensors. Four letters that are all nectar (N, or a ? between or beside
     * them: a nectar's edge reads OTHER) with at least two definite N are therefore THREE nectars, "NNN". The 19:45 run cycled on it: the sensors read NNNN for a full load of three nectars, the clear
     * took one out, the intake took it back in, and so on seven times. Every other string is left as the sensors read it (one letter per sensor).
     */
    public static String normalizeLetters(String raw) {
        if (raw == null || raw.length() != N) return raw;
        if (isPollenThenThreeNectar(raw)) return "PNN";
        int n = 0;
        for (int i = 0; i < raw.length(); i++) {
            char c = raw.charAt(i);
            if (c == 'N') n++;
            else if (c != '?') return raw;
        }
        return n >= 2 ? "NNN" : raw;
    }

    /** PNNN_IS_PNN: four letters (first out first, no arm) of a pollen first and three nectar letters (N or ?, at least two N) behind it. */
    public static boolean isPollenThenThreeNectar(CharSequence s) {
        if (!PNNN_IS_PNN || s == null || s.length() != N || s.charAt(0) != 'P') return false;
        int n = 0;
        for (int i = 1; i < N; i++) {
            char c = s.charAt(i);
            if (c == 'N') n++;
            else if (c != '?') return false;
        }
        return n >= 2;
    }

    /**
     * One letter per sensor that holds something, first out first, as the sensors read it; an OTHER that the nectar edge rule or the lone CS3 rule says is not an element is left out, and so is an OTHER at CS4
     * with the arm near (the arm's edge: the count leaves it out too, isElement; 2026-12-07, code review: it was a "?" here, one element more than the count). slotsCompact still shows each as O.
     */
    public String rawLetters() {
        StringBuilder s = new StringBuilder();
        for (int i = N - 1; i >= 0; i--) {
            if (otherIsNotElement(i)) continue;
            if (i == ARM_SENSOR && armNear && slot[i] == Slot.OTHER) continue;   // the edge of the arm in CS4's view, not an element
            switch (slot[i]) {
                case POLLEN: s.append('P'); break;
                case RED_NECTAR: case BLUE_NECTAR: s.append('N'); break;
                case OTHER: s.append('?'); break;
                case PUSHER_ARM: s.append('A'); break;
                default: break;
            }
        }
        return s.toString();
    }

    /** True while any sensor reads nectar of either colour. */
    public boolean hasNectar() {
        return nectarSensors() > 0;
    }

    // ---- raw readings (the Color Sensor Study that logged them was deleted 2026-12-07) ----

    /** Alpha (total light) of sensor i's latest read. */
    public double lastAlpha(int i) {
        return lastAlpha[i];
    }

    /** Distance (cm) of sensor i's latest read; NaN if it has no distance sensor. */
    public double lastDistCm(int i) {
        return lastDist[i];
    }

    /** Color share of sensor i's latest read: channel 0 = red, 1 = green, 2 = blue. */
    public double lastShare(int i, int channel) {
        return lastShares[i][channel];
    }

    /** True while sensor i's presence test says something is there (before the kind, and before the rules that read an OTHER as empty). */
    public boolean isPresent(int i) {
        return present[i];
    }

    /** True when a sensor reads OTHER, or is present but shown as empty (an OTHER with the empty track's colour): the cases the TRACK RAW log line follows. */
    public boolean hasUnclearReading() {
        for (int i = 0; i < N; i++) if (slot[i] == Slot.OTHER || (present[i] && slot[i] == Slot.EMPTY)) return true;
        return false;
    }

    /** One text with every sensor's latest reading, for the log: its letter, colour shift, alpha, distance, shares, and "lit" while its presence test is on (a lit sensor shown as "." is an OTHER read as empty). */
    public String rawDetail() {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < N; i++) {
            s.append(String.format(java.util.Locale.US, "%s%s %s shift %.3f alpha %.3f dist %.1f shares %.3f/%.3f/%.3f%s", i > 0 ? " | " : "", NAMES[i], symbol(slot[i]), colorShift(i), lastAlpha[i], lastDist[i],
                    lastShares[i][0], lastShares[i][1], lastShares[i][2], present[i] ? " lit" : ""));
        }
        return s.toString();
    }

    /** How many sensor reads the last {@link #update} made (0, 1, or 2 in a sweep loop); each is of a different sensor, so {@link #readSlot} and {@link #colorShift} of {@link #readMadeSensor} are that read's. */
    public int readsMade() {
        return madeN;
    }

    /** The sensor (0 = CS1) of the k-th read made by the last {@link #update}. */
    public int readMadeSensor(int k) {
        return made[k];
    }

    /** How far sensor i's latest color shares are from its own empty baseline (the presence rule's first test). */
    public double colorShift(int i) {
        return Math.sqrt(Math.pow(lastShares[i][0] - BASE_SHARES[i][0], 2) + Math.pow(lastShares[i][1] - BASE_SHARES[i][1], 2)
                + Math.pow(lastShares[i][2] - BASE_SHARES[i][2], 2));
    }

    /** The stored empty baselines, for the log (tools/logs/baseline_health.py compares the live empty readings with them). */
    public static String describeBaselines() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < N; i++) {
            sb.append(String.format(java.util.Locale.US, "%sCS%d alpha %.3f dist %.2f cm shares %.3f/%.3f/%.3f", i == 0 ? "" : "; ", i + 1, BASE_ALPHA[i], BASE_DIST[i],
                    BASE_SHARES[i][0], BASE_SHARES[i][1], BASE_SHARES[i][2]));
        }
        return sb.toString();
    }

    /** Sensor i's presence result on its latest read, before the debounce. */
    public boolean rawPresent(int i) {
        return candidate[i];
    }

    /** Sensors that see an element right now (before the steady-count windows that make {@link #count}). */
    public int elementsNow() {
        return elementsSeen();
    }

    /** How many times sensor i has been read so far (the pusher check waits for fresh reads after the arm stops). */
    public int readCount(int i) {
        return readCount[i];
    }

    /**
     * Reads CS4 right now (about 13 ms) and says whether it sees the pusher arm, without touching the counter's own state. For the
     * pusher check's sweep, which cannot wait for the counter's one-sensor-per-40-ms schedule. The sensor still only refreshes every 100 ms.
     */
    public boolean armSeenNow() {
        senseNow(ARM_SENSOR);   // the burst read when CS4_BURST_READ is on (an SDK read after bursts could hand back old cached colours)
        NormalizedRGBA c = new NormalizedRGBA();
        c.red = (float) sense[0];
        c.green = (float) sense[1];
        c.blue = (float) sense[2];
        c.alpha = (float) sense[3];
        double d = sense[4];
        double sum = c.red + c.green + c.blue + 1e-9;
        double r = c.red / sum, g = c.green / sum, b = c.blue / sum;
        return !looksEmpty(ARM_SENSOR, r, g, b, c.alpha, d) && classify(ARM_SENSOR, r, g, b, d) == Slot.PUSHER_ARM;
    }

    /** True while CS4 sees the pusher arm (for the pusher position check). */
    public boolean pusherArmSeen() {
        return slot[ARM_SENSOR] == Slot.PUSHER_ARM;
    }

    /** The first sensor (1 to 4, from the intake) holding the OPPONENT's nectar, or 0 if none. */
    public int opponentNectarAt(boolean blueAlliance) {
        Slot opponent = blueAlliance ? Slot.RED_NECTAR : Slot.BLUE_NECTAR;
        for (int i = 0; i < N; i++) if (slot[i] == opponent) return i + 1;
        return 0;
    }

    private static String symbol(Slot s) {
        switch (s) {
            case POLLEN: return "P";
            case RED_NECTAR: return "R";
            case BLUE_NECTAR: return "B";
            case PUSHER_ARM: return "A";
            case OTHER: return "O";
            default: return ".";
        }
    }

    /** For example ".PRB" (CS1 to CS4; P pollen, R red nectar, B blue nectar, O other, A arm, . empty). */
    public String slotsCompact() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < N; i++) sb.append(symbol(slot[i]));
        return sb.toString();
    }

    /** For example "intake > [.] [P] [R] [B] > flywheel". */
    public String stackString() {
        StringBuilder sb = new StringBuilder("intake > ");
        for (int i = 0; i < N; i++) sb.append("[").append(symbol(slot[i])).append("] ");
        return sb.append("> flywheel").toString();
    }

    public void log(Telemetry telemetry) {
        telemetry.addData("Elements held", "%d%s   next out: %s   %s", stableCount, isFull() ? " (FULL)" : "",
                next(), isValid() ? "" : "   SENSORS NOT READ RECENTLY");
        telemetry.addData("Stack (P pollen, R red nectar, B blue nectar, O other, A arm)", "%s%s%s", stackString(),
                hasGap() ? "   (gap: an element is moving)" : "", pusherArmSeen() ? "   (CS4 sees the pusher arm)" : "");
    }
}
