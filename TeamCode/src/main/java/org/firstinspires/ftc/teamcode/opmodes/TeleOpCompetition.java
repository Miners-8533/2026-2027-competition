package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.drive.HeadingGuard;
import org.firstinspires.ftc.teamcode.drive.Pp2Watch;
import org.firstinspires.ftc.teamcode.drive.HubImu;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.drive.HiveDash;
import org.firstinspires.ftc.teamcode.drive.ParkDash;
import org.firstinspires.ftc.teamcode.drive.HoldPosition;
import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.WallSnap;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.PinpointInitWatch;
import org.firstinspires.ftc.teamcode.drive.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.drive.PoseStorage;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchMap;
import org.firstinspires.ftc.teamcode.subsystems.LoadKeeper;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Arrays;
import java.util.Locale;

/**
 * The competition TeleOp: a driver (gamepad 1) drives the chassis FIELD-oriented and an operator (gamepad 2) runs
 * the mechanisms through the {@link Mechanisms} coordinator.
 *
 * Start pose: if an auto ran recently (see AUTO_POSE_MAX_AGE_SEC) the TeleOp starts from the alliance the auto saved in
 * {@link PoseStorage} and ADOPTS the Pinpoint's own pose: nothing is written to the device and its IMU is not recalibrated, so the pose it
 * kept tracking since the auto (a bump in the transition included) is used as it is (a device that is not READY, reads (0, 0, 0) while the saved
 * pose is elsewhere, or reads a pose outside the field is reset and seeded with the saved pose instead). Otherwise (no fresh auto pose: a
 * practice start, or the app restarted) the Pinpoint is reset, recalibrated and seeded with the alliance's default start pose: blue (-63.4, +16) facing +X against the
 * rear wall, red (+63.4, -16) facing -X against the audience wall (the same pose turned 180 deg about the center, so neither
 * starts on a flower). The INIT screen says which.
 * It also reports whether both gamepads are assigned (Start + A on the driver's controller, Start + B on the
 * operator's), because a gamepad that is not assigned silently does nothing.
 *
 * The drive, the Pinpoint and the mechanisms are built in INIT. When the Pinpoint is reset and seeded (no fresh auto pose) the robot must be
 * still and in the start pose from INIT on; when it is adopted the robot may be anywhere. The INIT screen shows which, checks the Pinpoint
 * pose (against the start pose, or against the pose the auto saved), which mechanisms were found, and whether the element counter is reading.
 * The run log's PINPOINT lines (INIT decision, START with the device numbers, reseeds, at Start) say what was done and why.
 *
 * INIT (gamepad 1):
 *   D-pad right / left   BLUE / RED alliance (only when there is no auto pose; an auto pose fixes the alliance)
 *   D-pad up             discard what the last opmode saved: the auto pose (the default start pose is used, then the D-pad picks the alliance) and the CS5 held count (it starts at 0)
 *   (no other choice in INIT since 2026-11-18: the TeleOp always runs COUNT ONLY and the 2-D launch grid; FULL AUTO is the build-time switch FULL_AUTO, false)
 *
 * Gamepad 1 (driver):
 *   left stick           drive, field-oriented: up = away from the driver, right = the driver's right
 *   right stick X        turn
 *   left trigger (hold)  precision mode (30%)
 *   A                    launch a salvo (spins up and launches when ready); also cancels a running reject, the way out of a jam the other way.
 *                        Works with any number of elements held, locked or not. While the target lock (right bumper) is held and not yet ALIGNED the launch is QUEUED until it is
 *                        (LAUNCH_WAITS_FOR_ALIGN): it goes the moment the lock aligns, and is dropped if the trigger is released or LAUNCH_ALIGN_WAIT_SEC passes (10 of 19 salvos on
 *                        2026-11-03 went before the lock was aligned, two pointing 70 to 110 deg off the cell). REFUSED where the 2-D launch grid measured no shot for the cell
 *                        (BLOCK_LAUNCH_IN_NO_SHOT; the screen says NO SHOT and LAUNCH BLOCKED: MOVE): back away and press again. Every press counts: one just after a salvo ends starts another salvo.
 *   right bumper (hold)  TARGET LOCK by hand (it was the right trigger until 2026-11-05): while it is held the robot turns itself to point its front (intake and launcher end) at the nearest of your alliance's two
 *                        CELLs while you keep driving; the right stick does nothing while locked (the left bumper + right stick nudge was removed 2026-12-11, user);
 *                        ALIGNED on the screen says it is on target. The automatic lock when the robot is full is OFF (AUTO_LOCK_WHEN_FULL = false: a sliding
 *                        pack of 3 pollen lit all four sensors and kept engaging it). Release the trigger to drive normally.
 *   D-pad left / right   (HOLD) HIVE DASH: the robot drives to the launch spot of a cell, target locks and launches when ALIGNED. Left = the cell on the driver's LEFT, right = the
 *                        cell on the driver's RIGHT as seen from behind the alliance wall (blue: left = audience cell, right = rear cell; red the other way round). Releasing
 *                        the D-pad cancels at once (the sticks drive again); a salvo already launched always finishes. Refused, with no movement (the screen says DASH REFUSED), in backup mode, with a
 *                        Pinpoint fault, when the robot reads empty (the CS5 entry count and the counter on CS1 to CS4 both hold nothing; with CS5 off since 2026-12-06 that is the counter alone), or when the robot is touching a hive support. See {@link HiveDash} and specs/dashes.md.
 *   D-pad up / down      (HOLD) PARK DASH: the robot drives to a park corner of its own loading zone and stays there while the D-pad is held. Up = the corner on the driver's LEFT
 *                        (the audience-side corner for blue), down = the corner on the driver's RIGHT (the hive-side corner). The ramp is stowed when it starts. Releasing the D-pad
 *                        cancels at once. Refused, with no movement (the screen says PARK DASH REFUSED), in backup mode, with a Pinpoint fault, with an unseeded pose, while the Hive Dash runs, or when the
 *                        robot is touching a hive support. See {@link ParkDash} and specs/dashes.md.
 *   (DRIVE LOCK has no control and is a BUILD-TIME switch, LOCK_DRIVE_DURING_SALVO: while the pusher turns forward from the START of a salvo to the next HOLD the driver's translation is ignored, the robot is braked to a stop
 *                        and then held in its pose; the screen shows DRIVE HELD. See the constant.)
 *   (HOLD POSITION has no control: from a launch request to the end of the salvo, once the robot has settled, it holds that pose with a PID, resisting a push, and the heading too when the
 *                        target lock is not turning it; moving either stick cancels it at once. See {@link HoldPosition} and HoldPosition.ENABLED.)
 *   Y (press)            WALL SNAP (2026-12-10 late, user; INSTANT on the press since the same night; on Y since 2026-12-11, user: it was B): square ANY face of the robot flat on a perimeter wall (or two faces into a corner), then press Y: the heading snaps to the
 *                        nearest 90 deg and the coordinate across each touched wall is set from the wall; the coordinate along the wall is kept. Refused (the screen says why) when no wall is within
 *                        WallSnap.MAX_GAP_IN of a face, or the heading is more than WallSnap.MAX_HEADING_ERR_DEG from a 90, or in backup mode. Clears the remembered aims, as a reseed does. See {@link WallSnap}.
 *   left bumper + right trigger  (hold 1 s) reseed the pose to the default start pose (held, so it cannot happen by accident; it was left + right bumper until 2026-11-05, when the right bumper became the target lock)
 *
 * Gamepad 2 (operator):
 *   (the intake has no toggle: since 2026-11-06 it is ALWAYS IN, whatever the count and the pusher lock say, except while the left trigger or a reject runs it OUT; since 2026-12-05 the load keeper (LoadKeeper) also stops it while the track is full by width and runs it OUT for a moment to clear a fourth element that does not fit)
 *   (no right trigger since 2026-12-11, user: forcing the intake IN did nothing with the intake always IN and the pusher lock off)
 *   left trigger (hold)  force the intake OUT
 *   hold left bumper + right bumper  REJECT (since 2026-12-11, user; it was left bumper + B): pusher reverse + outtake; also the way out of a jam: it cancels a running salvo or a queued launch
 *   hold left bumper + B EJECT (since 2026-12-11, user; it was left bumper + A): one full sweep at the nectar servo position and the nectar speed from the launch map, whatever the sensors read; empties the track without driving backwards
 *   X / Y                deploy / stow the ramp (manual, no limits: the stow does not wait for the pose or a flower)
 *   (the pusher has no control for its LAUNCH-READY position, and since 2026-11-21 the TeleOp does not use it: LAUNCH_READY_IN_TELEOP is false, so a target lock or a Hive Dash does not move the arm. Since 2026-12-05 the arm leaves the HOLD by itself in two other cases: the nectar wait position (LoadKeeper.NECTAR_WAIT_DEG, 30 deg forward, while a nectar is seen) and the pre-ready move of a full track with a confident load (Mechanisms.PRE_READY_ENABLED); a mixed load is launched element by element (MixedSalvo).
 *                        With the switch true, while a target lock or a Hive Dash is on, whatever is held, the arm moves forward to Pusher.LAUNCH_READY_DEG (141 deg past HOLD) by itself, the count on CS1 to CS4
 *                        is frozen while it is there, a launch goes from it, a reject or the right trigger unlocks it, and the arm goes back to HOLD 0.5 s after the lock or dash ends without a launch.
 *                        The robot being full never locks the pusher. The autos ask for the same position before each salvo (Mechanisms.requestLaunchReady).)
 *   (the flywheel has no control: it runs from Start, keeps running after salvos, and stops only when the opmode ends)
 *   D-pad (unguarded)    REPORT where the LAST salvo landed, seen from behind the robot: left = it landed LEFT (the remembered aim for that cell turns 3 deg right),
 *                        right = landed RIGHT (3 deg left), down = landed LOW / UNDER (speed trim +10 ticks/s), up = landed HIGH / OVER (speed trim -10). The remembered aim is kept
 *                        per CELL (the cell of the last launch), is used by the next lock on that cell, and is cleared by a driver reseed; the speed trim is one shared offset
 *                        added to the launch speed (the 2-D launch grid's, or the launch map's where the grid has no data). Each report is logged with the aim of the last launch.
 *   hold left bumper + D-pad left / right   clear the remembered aim of the last launched cell;  hold left bumper + D-pad up / down   clear the speed trim
 *   (the target cell is not picked: it is always the closer of your alliance's own two cells, chosen from the pose)
 *   (no auto-launch since 2026-12-11, user: the operator's right bumper toggle and the arming by FULL were removed; the right bumper alone does nothing, with the left bumper it is the reject)
 *   hold left bumper + Y pusher calibration sweep now (the track must be empty; the intake is held off by itself until it ends; again to stop it); Y alone stows
 *   (no control clears a pusher fault: the pusher does not fault while Pusher.FAULTS_ENABLED is false, the current setting)
 *   (neither controller uses Back or Start)
 *
 * BACKUP MODE (no trusted pose or heading), one way: it is entered by the driver holding the left bumper and X for BACKUP_HOLD_SEC (1 s), or automatically
 * when the Pinpoint stays faulted or silent for BACKUP_PINPOINT_FAULT_SEC (a blip does not count). The screen shows BACKUP MODE in red (the F310 controllers have no rumble, so there are no rumble signals anywhere).
 * From then on, until the opmode ends: robot-oriented drive (stick up = robot forward), no target lock (auto or manual), no
 * reseed, and the flywheel speed comes from the fixed distance BACKUP_LAUNCH_DISTANCE_IN (the start position, about 42 in) with the speed trim
 * still working; the driver drives to that spot to launch. There is no way out: service the robot.
 *
 * There are no sensor overrides to toggle: a failed Pinpoint is handled by the backup mode above, a counter that stops reading shows a
 * warning (count by eye; hold the operator's left trigger to push extras out), and the flywheel always runs closed loop.
 *
 * Log: the run is written to /sdcard/FIRST/runlogs/teleop.log (the one before it to teleop_prev.log; see
 * {@link RunLog}), so it can be read after the match.
 *
 * "Away from the driver" is a field direction fixed by the alliance: drivers stand behind their alliance wall, so
 * blue faces -Y (-90 deg) and red faces +Y (+90 deg). If a stick direction is wrong at the field, correct
 * BLUE_DRIVER_FORWARD_DEG / RED_DRIVER_FORWARD_DEG in the Dashboard.
 */
@Config
@TeleOp(name = "TeleOp - Competition", group = "Competition")
public class TeleOpCompetition extends LinearOpMode {

    /** The blue default start (rear wall); red is it rotated 180 deg about the field center. X comes from the profile's depth. */
    public static double START_Y_IN = 16.0;
    public static double START_HEADING_DEG = 0.0;
    /** Field heading (deg) of the direction each driver faces, i.e. "stick up". */
    public static double BLUE_DRIVER_FORWARD_DEG = -90.0;
    public static double RED_DRIVER_FORWARD_DEG = 90.0;
    /**
     * DRIVE LOCK during the salvo (2026-11-14, a BUILD-TIME switch: change it here and reinstall; there is no Dashboard value or button): while the pusher turns forward from the START of the
     * salvo (it began at the LOCK position, 90 deg, in the first version) to the next HOLD (360 deg past the HOLD it started from), the driver's translation is ignored, the robot is BRAKED to a
     * stop (HoldPosition.BRAKE_KP: minus a gain times the measured velocity, until it is under the latch speed) and HOLD POSITION then keeps it where it is (the sticks do not cancel it). The 2026-11-07 to 11-12 logs: 21 percent of TeleOp salvos moved the robot more than 2 in, 13 percent more than 4 in (2 to 4 in sideways at
     * 45 to 60 in is 2 to 4 deg of aim). The turn is not locked (the target lock and the nudge keep working). Not while the launch is only queued (waiting for the flywheel or the lock), not in
     * backup mode. A fail-safe releases it after DRIVE_LOCK_MAX_SEC (a jammed pusher must not hold the driver), and a reject, a fault or a jam back-off ends the window by itself (the pusher
     * leaves the forward salvo). The competition screen shows DRIVE HELD and the log a DRIVE HELD line with the time, the angle range and how far the robot moved and how hard the driver pushed.
     * A MIXED salvo's lock ends when its last element has left (2026-12-06, user; Mechanisms.DRIVE_HOLD_ENDS_AT_LAST_ELEMENT), about a third of a second before the arm ends its travel.
     */
    public static final boolean LOCK_DRIVE_DURING_SALVO = true;
    /**
     * FALSE from 2026-11-21 (user, at the Novi Qualifier): the TeleOp does NOT ask for the LAUNCH-READY pusher position during a target lock or a Hive Dash any more, so the arm stays at HOLD, the intake stays open
     * and every TeleOp salvo starts from HOLD (about 1.3 s instead of about 1.0 s). The AUTOS keep the launch-ready position: they ask for it themselves (Mechanisms.requestLaunchReady), not through this.
     * True brings the TeleOp's request back.
     */
    public static boolean LAUNCH_READY_IN_TELEOP = false;
    /**
     * (2026-11-18, user) The CS5 FULL actions, off by default and no longer chosen at INIT (the INIT switch was removed): true = FULL AUTO (a CS5 FULL stops the intake, locks the pusher, runs the intake OUT and arms the auto-launch: the Mechanisms FULL_* settings and
     * AUTO_LAUNCH_WHEN_FULL); false = COUNT ONLY (the count is shown and logged, nothing acts on the CS5 FULL: no lock on FULL, no auto-launch from FULL, as at Hartland. The intake is IN, and since 2026-12-05 the load keeper
     * stops it while the track is full by the track sensors, which is a different full: specs/load.md). Changed only in the code or on the Dashboard before Start.
     */
    public static boolean FULL_AUTO = false;
    /**
     * BACKSTOP only (6.0 s since 2026-12-05, was 2.0): the drive lock ends by itself when the sweep ends, and the pusher bounds the sweep (the salvo gives up after about 3 s, a jam after about 2.4 s, a reject or a fault ends it), so this
     * only matters if the sweep never ends. At 2.0 it released the hold in the middle of 10 of the 16 mixed salvos of the 20:48 run (they take 2.0 to 3.4 s), which defeated its purpose.
     */
    private static final double DRIVE_LOCK_MAX_SEC = 6.0;

    /** An auto pose older than this is ignored (a leftover from an earlier run). */
    /** The auto-eject of a sure opponent nectar (Mechanisms.AUTO_EJECT_OPPONENT, SureNectar; user, 2026-12-12; built, not run). */
    public static boolean AUTO_EJECT = true;
    /** The auto's alliance check is used while it is this fresh (saved when the auto's nectar salvo starts, about 15 to 20 s into the auto, so a 30 s limit could expire before the TeleOp's INIT). */
    public static double NECTAR_CHECK_MAX_AGE_SEC = 90.0;
    public static double AUTO_POSE_MAX_AGE_SEC = 30.0;   // 30 s since 2026-12-10 late (user; 300 before): the AUTO-to-TELEOP transition is a fixed 8 s (manual 10.4), so only a TeleOp INITed right after an auto, or restarted at once, continues its pose
    public static double RESEED_HOLD_SEC = 1.0;
    /** WALL SNAP: how long the driver holds B before it snaps; 0 = instant on the press (user, 2026-12-10 late: "it should be instant"; it was 0.5). */
    public static double WALL_SNAP_HOLD_SEC = 0.0;
    /** CORNER SQUARE (driver X alone, 2026-12-11, built, NOT run): held this long first. 0 = instant on the press (user, 2026-12-11; it was 0.5 so an X pressed just before the left bumper of the LB + X backup could not set the whole pose). */
    public static double CORNER_SQUARE_HOLD_SEC = 0.0;
    /**
     * POSE OFF THE FIELD (2026-12-11, user: "make POSE OFF THE FIELD big and noticeable on the driver hub"; built, NOT run): the very large red warning when the pose puts the robot's centre more than
     * this far past where it can physically be (the wall less the nearest face, the sides' 6.85 in on ROBOT_1). The 17:49 run of 2026-12-11 read y -78 against a limit of about -64 and the driver pressed
     * A 49 times against "LAUNCH BLOCKED: MOVE". Screen and log only: nothing the robot does changes. Replayed on the 2026-12-11 TeleOps: at 4 in and no wait it flashed 12 times in the 17:06 run (a robot
     * driven along a wall reads 1 to 5 in past it for a second or two); 8 in held 0.5 s keeps the real cases (17:49 up to 30 in for 30 s, 17:38 after the snap, the 10:48 runs past the rear wall) and drops most blips.
     */
    public static double OFF_FIELD_MARGIN_IN = 8.0;
    /** POSE OFF THE FIELD shows once the pose has been past the limit this long, and goes as soon as it is back. */
    public static double OFF_FIELD_SHOW_SEC = 0.5;
    /**
     * False (the match screen, 2026-11-06): the short, large, colored HTML screen of CompetitionScreen. True: the old detailed screen (every value, the controls cheat sheet) in the plain display
     * format, for the pit and practice. Changed on the Dashboard; read every loop.
     */
    public static boolean TELEMETRY_VERBOSE = false;
    /** True: target lock also engages by itself when the robot holds a full load (until the salvo is done). OFF since 2026-11-03: the lock is held by the driver (the right trigger, the right bumper since 2026-11-05). */
    public static boolean AUTO_LOCK_WHEN_FULL = false;
    /** With the lock held and not ALIGNED, the driver's launch waits for ALIGNED (at most this long, then it is dropped) instead of firing at once. */
    public static boolean LAUNCH_WAITS_FOR_ALIGN = true;
    /**
     * (2026-11-19, user) No launch from a spot the 2-D launch grid measured as NO SHOT: the driver's launch, the Hive Dash's and the auto-launch are refused (a log line, and the screen shows NO SHOT in very large
     * letters while the robot stands in the zone). Not applied in backup mode or with a Pinpoint fault (the pose, so the zone, cannot be trusted). The autos never use it.
     */
    public static boolean BLOCK_LAUNCH_IN_NO_SHOT = true;
    /**
     * (2026-12-08, user; built, NOT run) The speed and the aim of every launch come from the TWO 1-D LAUNCH MAPS ({@link LaunchMaps1D}: speed by the distance to the cell, aim by the angle around it, fitted from the
     * Launch 1D Map Tuner's runs of 2026-12-08) instead of the 2-D grid's spots. They have no no-shot zones, so BLOCK_LAUNCH_IN_NO_SHOT never refuses a launch while this is on (the drive team decides). The remembered-aim
     * trims and the nudge add on top as before. False: the 2-D grid as at the Novi Qualifier.
     * FALSE since 2026-12-09 late (user: "finish updating our whole map, then integrate it into the teleOp"; built, not run): the 2-D grid retuned at the new launch angle (the free-mode Launch Grid
     * Tuner runs of 2026-12-08 late and 2026-12-09: rear 15 measured good and 4 no shot, audience 10 measured over the rear's mirror). BLOCK_LAUNCH_IN_NO_SHOT refuses launches in its no-shot zones again.
     * The autos: Solo and Daryl moved to the 2-D grid the same night (AutonSolo.LAUNCH_MAPS_1D, DuoAutos.DARYL_LAUNCH_MAPS_1D); Blaser's Gambit stays on the 1-D maps.
     */
    public static boolean LAUNCH_MAPS_1D = false;
    /**
     * (2026-12-09 late, user; built, not run) MANUAL LOAD CONTROL (Mechanisms.setManualLoadControl): the drive team handles the load by hand. No fifth-element outtake; no load keeper actions (no nectar wait
     * position, no intake stop when full, no automatic clear of a fourth element); the intake is IN unless the operator outtakes (left trigger), a reject or an eject runs; the feed wheel runs forward only while
     * the intake runs IN and stands still otherwise; the arm stays at HOLD until a launch (no nectar wait position, no pre-ready move). The pusher checks after a salvo and at Start and the operator's
     * calibration sweep (left bumper + Y) stay (user, 2026-12-09 late). False: as before.
     */
    public static boolean MANUAL_LOAD_CONTROL = true;
    /** (2026-12-09 late, user; built, not run) A nectar adds Mechanisms.NECTAR_DELTA_A + NECTAR_DELTA_PER_IN x distance to the pollen speed instead of the flat +100. False: the flat +100. */
    public static boolean NECTAR_DELTA_BY_DISTANCE = true;
    public static double LAUNCH_ALIGN_WAIT_SEC = 1.5;
    /**
     * A launch pressed before the lock is ALIGNED (2026-12-09, user; built, NOT run): true queues it in the mechanisms at the press with the start held (Mechanisms.requestLaunchHeld), so the launch gate or the
     * pollen-only flag, the servo, the flywheel band and a mixed salvo's ready move happen while the robot turns, and the salvo starts at ALIGNED. Before, nothing started until ALIGNED: in the TeleOps of 2026-12-08
     * evening 85 of 218 launches waited for the lock (24 s in all) and 45 of them then waited on the gate as well (about 11 s that could have overlapped). false: as before.
     */
    public static boolean LAUNCH_READIES_WHILE_ALIGNING = true;
    /** BACKUP MODE: the fixed launch distance (the start position's distance to the cell), and how long the Pinpoint must stay faulted before it is not just a blip. */
    public static double BACKUP_LAUNCH_DISTANCE_IN = 42.0;
    public static double BACKUP_PINPOINT_FAULT_SEC = 0.5;
    /** How long the driver holds left bumper + X to enter the backup mode by hand. */
    public static double BACKUP_HOLD_SEC = 1.0;
    public static double TURN_SCALE = 0.5;
    public static double PRECISION_SCALE = 0.30;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double SETPOINT_STEP = 10.0;
    /** One D-pad report of a salvo that landed left or right turns the remembered aim for that cell by this much, up to NUDGE_MAX_DEG either way. */
    public static double NUDGE_STEP_DEG = 3.0;   // 1.5 until 2026-11-05 (user)
    public static double NUDGE_MAX_DEG = 10.0;
    /** How often the log writes a sample row (events are written when they happen). */
    public static long SAMPLE_PERIOD_MS = 100;


    /** What the driver is commanding and where the robot is, for the log's sample rows. */
    private double logX, logY, logHeadingDeg, cmdForward, cmdLeft, cmdTurn, lockErrDeg = Double.NaN, logUp, logRight;
    private final TargetLock targetLock = new TargetLock();
    /** The operator's standing aim correction for each cell (index = HiveTarget ordinal), degrees, positive = counterclockwise. */
    private final double[] cellNudgeDeg = new double[HiveTarget.values().length];

    /** Driver override: false drives robot-oriented (stick up = robot forward), for when the heading is unreliable. */
    private boolean fieldOriented = true;
    /** BACKUP MODE: no trusted pose or heading. Entered by the driver (left bumper + X) or a Pinpoint fault; never left within a run. */
    private boolean backupMode = false;

    /** Switch to the backup mode for the rest of the run: robot-oriented drive, no lock, a fixed launch speed. */
    private void enterBackupMode(String why, Mechanisms mechanisms) {
        if (backupMode) return;
        backupMode = true;
        fieldOriented = false;
        mechanisms.enterBackupMode(BACKUP_LAUNCH_DISTANCE_IN);
        RunLog.event("BACKUP MODE ENTERED (" + why + "): robot-oriented drive, fixed launch speed, no target lock, no way back this run");
    }

    /**
     * One line describing the aim at this moment, for the LAUNCH log events and the operator's reports: the pose, the target cell and its distance, the bearing to it,
     * where the target sits relative to the robot's front line, and the miss predicted from the launcher's sideways offset (+ = the launch lands to the
     * LEFT of the target, - = to the RIGHT, seen from behind the robot). Compare the predicted miss with the reports of left or right.
     */
    private String aimSummary(Pose2d pose, Mechanisms mechanisms, boolean blue, boolean lockOn) {
        HiveTarget t = mechanisms.getOpenCell();
        double dx = t.x - pose.position.x, dy = t.y - pose.position.y;
        double dist = Math.hypot(dx, dy);
        double bearing = Math.atan2(dy, dx);
        double err = Rotation2d.normalize(bearing - pose.heading.toDouble());   // + = the target is counterclockwise (left) of the front
        double targetLeftIn = dist * Math.sin(err);
        double miss = TargetLock.LAUNCHER_OFFSET_LEFT_IN - targetLeftIn;
        return String.format(Locale.US, "%s, pose (%.1f, %.1f, %.1f deg), target %s (%.1f, %.1f) %.1f in, bearing %.1f deg, target %+.1f deg / %+.1f in left of the front line, "
                        + "launcher offset %+.1f in + far-cell extra %+.1f in, predicted miss %+.1f in (against the launcher offset alone), setpoint %.0f (trim %+.0f), lock %s, remembered nudge %+.1f deg | %s",
                blue ? "BLUE" : "RED", pose.position.x, pose.position.y, pose.heading.toDegrees(), t, t.x, t.y, dist, Math.toDegrees(bearing),
                Math.toDegrees(err), targetLeftIn, TargetLock.LAUNCHER_OFFSET_LEFT_IN, TargetLock.farCellExtraLeftIn(t, blue), miss, mechanisms.getLastSetpoint(), mechanisms.getSpeedTrim(),
                lockOn ? (targetLock.isAligned() ? "ALIGNED" : "on") + String.format(Locale.US, " err %+.1f deg nudge %+.1f deg", targetLock.errorDeg(), targetLock.trimDeg()) : "off", cellNudgeDeg[t.ordinal()], gridSummary(t, pose, blue));
    }

    /** The robot stands where the 2-D launch grid says no shot works (for the cell it targets); false without a trusted pose (backup mode, a Pinpoint fault) or when the grid is not in use. */
    private static boolean inNoShotZone(Mechanisms m, boolean backupMode, boolean pinpointBad) {
        if (backupMode || pinpointBad || !m.isGridOn()) return false;
        LaunchGridMap.Result r = m.getGridResult();
        return r != null && r.zone == LaunchGridMap.Zone.NO_SHOT;
    }

    /** The launch data's answer for a cell from a pose: the two 1-D maps while LAUNCH_MAPS_1D, else the 2-D grid. */
    private static LaunchGridMap.Result launchLookup(HiveTarget t, Pose2d pose, boolean blue) {
        return LAUNCH_MAPS_1D ? LaunchMaps1D.lookup(t, pose.position.x, pose.position.y, blue) : LaunchGridMap.lookup(t, pose.position.x, pose.position.y);
    }

    /** True (and a log line) when a launch from here is refused because of the no-shot zone. */
    private static boolean launchBlockedInNoShot(Mechanisms m, String who, boolean backupMode, boolean pinpointBad) {
        if (!BLOCK_LAUNCH_IN_NO_SHOT || !inNoShotZone(m, backupMode, pinpointBad)) return false;
        RunLog.event("LAUNCH BLOCKED (" + who + "): the 2-D launch grid has no shot from here | " + m.getGridResult().note);
        return true;
    }

    /** What the 2-D launch grid (in use from Start) and the formula aim and the 1-D launch map (used where the grid has no data) say for this launch. */
    private static String gridSummary(HiveTarget t, Pose2d pose, boolean blue) {
        LaunchGridMap.Result g = launchLookup(t, pose, blue);
        double bearing = Math.toDegrees(Math.atan2(t.y - pose.position.y, t.x - pose.position.x));
        double formulaAim = Math.toDegrees(TargetLock.aimHeadingRad(pose.position.x, pose.position.y, t, TargetLock.farCellExtraLeftIn(t, blue)));
        double dist = t.distanceFrom(pose);
        String mapSpeed = LaunchMap.isEmpty() ? "map empty" : String.format(Locale.US, "map %.0f ticks/s", LaunchMap.velocityFor(dist));
        return String.format(Locale.US, "GRID (USED where it has data) %s | formula aim %.1f deg%s | %s", g.describe(), formulaAim,
                g.hasValues() ? String.format(Locale.US, ", grid aim %.1f deg (bearing %.1f %+.1f)", bearing + g.residualDeg, bearing, g.residualDeg) : "", mapSpeed);
    }

    private static String gridColumns(Mechanisms m) {
        LaunchGridMap.Result g = m.getGridResult();
        if (g == null) return "-,,";
        return String.format(Locale.US, "%s,%s,%s", g.zone, g.hasValues() ? String.format(Locale.US, "%.0f", g.speed) : "", g.hasValues() ? String.format(Locale.US, "%.1f", g.residualDeg) : "");
    }

    private static boolean assigned(Gamepad gamepad) {
        return gamepad.getGamepadId() != Gamepad.ID_UNASSOCIATED;
    }

    /**
     * Where the robot starts: the pose the auto saved, or the alliance's default pose. Blue starts against the rear wall; red is the
     * same pose turned 180 deg about the field center (against the audience wall, facing -X), so neither starts on a flower.
     */
    private static Pose2d expectedStart(boolean fromAuto, boolean blue, double startX) {
        if (fromAuto) return PoseStorage.pose();
        return blue ? new Pose2d(startX, START_Y_IN, Math.toRadians(START_HEADING_DEG))
                : new Pose2d(-startX, -START_Y_IN, Math.toRadians(START_HEADING_DEG + 180.0));
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.TELEOP, "TeleOp - Competition", hardwareMap);
        try {
            runCompetition();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private void runCompetition() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        double startX = -(FieldGeometry.HALF_IN - profile.originFromBackIn);   // back against the wall

        boolean useAutoPose = PoseStorage.isFresh(AUTO_POSE_MAX_AGE_SEC);
        boolean blue = useAutoPose ? PoseStorage.isBlue() : true;

        // Everything is built here, in INIT, like the autos, and the INIT screen can check the pose, the mechanisms and the element counter
        // before Start. The motors are not driven in INIT (the counter only reads). The Pinpoint: with a fresh auto pose the device is ADOPTED
        // (nothing written to it, IMU not recalibrated: the auto left it in a good state and it kept tracking through the transition); without
        // one it is reset, recalibrated and seeded with the default start, and then the robot must be still and not moved until Start.
        boolean seededAuto = useAutoPose, seededBlue = blue;
        Pose2d expected = expectedStart(useAutoPose, blue, startX);
        double savedAgeSec = PoseStorage.ageSec();
        Pose2d savedPose = PoseStorage.pose();
        RunLog.event(savedPose == null
                ? "PINPOINT INIT decision: no saved pose (no auto or TeleOp has run since the app started, or it was discarded): reset, recalibrate and seed the default start"
                : String.format(Locale.US, "PINPOINT INIT decision: saved pose (%.2f, %.2f, %.1f deg, alliance %s) is %.1f s old, limit %.0f s: %s",
                        savedPose.position.x, savedPose.position.y, savedPose.heading.toDegrees(), PoseStorage.isBlue() ? "BLUE" : "RED", savedAgeSec,
                        AUTO_POSE_MAX_AGE_SEC, useAutoPose ? "adopt the device's own pose (no reset, no seed, no IMU recalibration)"
                                : "too old, reset, recalibrate and seed the default start"));
        MecanumDrive drive = new MecanumDrive(hardwareMap, expected, useAutoPose);
        PinpointLocalizer loc = (PinpointLocalizer) drive.localizer;
        RunLog.event(String.format(Locale.US, "PINPOINT START mode %s, seedConfirmed %s, bring-up %.0f ms: %s", loc.startMode, loc.seedConfirmed, loc.bringUpMs, loc.startNote));
        Pose2d initPose = drive.getPose();   // where the device was after bring-up (and after each reseed in INIT), to see whether the robot moved before Start
        // The ramp is NOT commanded in INIT: the servos sag when the auto ends, the auto may leave the ramp stuck or deployed, and G403 allows no
        // powered movement in the transition. It is stowed once, at Start. (The intake, flywheel and pusher constructors only set power 0.)
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE, false);
        // The CS5 held count continues from the last opmode (2026-11-17, user: remember the count from the auto to the TeleOp and through an unexpected TeleOp restart). CS5 only sees elements
        // come in, so a count that started at 0 read low until the first salvo. The autos and this TeleOp save it every loop (PoseStorage.saveHeld); it is used while it is as fresh as a saved pose
        // must be. D-pad up in INIT discards it together with the saved pose. Nothing can be counted while no opmode runs: an element that rolled in or out since the save is missed.
        // With CS5 switched off (EntryCounter.CS5_PRESENT false since 2026-12-06) there is no entry count: nothing is saved or continued, and hasCs5 below is false.
        // The operator's remembered aims continue too (2026-11-17, user), but only with the pose they corrected: when this TeleOp ADOPTED the device's pose (a restart in a match). After an auto
        // there are none (the auto drops them when it reseeds), and a reseed or a discarded pose starts them at 0 as before.
        boolean aimsRestored = false;
        if (useAutoPose && loc.startMode == PinpointLocalizer.StartMode.ADOPTED && PoseStorage.isAimsFresh(AUTO_POSE_MAX_AGE_SEC)) {
            double[] savedAims = PoseStorage.aims();
            if (savedAims != null && savedAims.length == cellNudgeDeg.length) {
                System.arraycopy(savedAims, 0, cellNudgeDeg, 0, cellNudgeDeg.length);
                for (double a : cellNudgeDeg) aimsRestored |= Math.abs(a) > 1e-6;
                RunLog.event(String.format(Locale.US, "REMEMBERED AIM continued from the last TeleOp (the pose was adopted): blue rear %+.1f, blue audience %+.1f, red rear %+.1f, red audience %+.1f deg",
                        cellNudgeDeg[HiveTarget.BLUE_REAR.ordinal()], cellNudgeDeg[HiveTarget.BLUE_AUDIENCE.ordinal()], cellNudgeDeg[HiveTarget.RED_REAR.ordinal()], cellNudgeDeg[HiveTarget.RED_AUDIENCE.ordinal()]));
            }
        }
        boolean hasCs5 = mechanisms.getHeldForHandOver() >= 0;
        boolean heldSaved = hasCs5 && PoseStorage.isHeldFresh(AUTO_POSE_MAX_AGE_SEC);
        if (heldSaved) {
            mechanisms.setHeldByEntries(PoseStorage.held(), PoseStorage.heldOrder(), String.format(Locale.US, "saved by the last opmode %.1f s ago (limit %.0f s)", PoseStorage.heldAgeSec(), AUTO_POSE_MAX_AGE_SEC));
        } else if (hasCs5) {
            RunLog.event(PoseStorage.held() < 0 ? "ENTRY COUNT starts at 0: no count was saved by an earlier opmode"
                    : String.format(Locale.US, "ENTRY COUNT starts at 0: the saved count (%d) is %.0f s old, limit %.0f s", PoseStorage.held(), PoseStorage.heldAgeSec(), AUTO_POSE_MAX_AGE_SEC));
        }

        PinpointInitWatch initWatch = new PinpointInitWatch(loc, "TeleOp");   // 2026-12-10: a move or a gyro creep in INIT recalibrates the Pinpoint, the pose kept (not run)
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpadUpWasPressed() && (useAutoPose || heldSaved)) {   // discard what the last opmode saved: the pose and the CS5 held count
                if (useAutoPose) {
                    useAutoPose = false;
                    blue = true;
                    if (aimsRestored) {
                        aimsRestored = false;
                        Arrays.fill(cellNudgeDeg, 0.0);   // they corrected the pose that is being discarded
                        RunLog.event("REMEMBERED AIM cleared: the saved pose was discarded in INIT");
                    }
                }
                if (heldSaved) {
                    heldSaved = false;
                    mechanisms.setHeldByEntries(0, "the driver pressed D-pad up in INIT: the saved count is discarded");
                }
                PoseStorage.clear();
            }
            if (!useAutoPose) {
                if (gamepad1.dpad_right) blue = true;
                if (gamepad1.dpad_left) blue = false;
            }
            if (useAutoPose != seededAuto || blue != seededBlue) {
                Pose2d was = drive.getPose();
                boolean discarded = useAutoPose != seededAuto;
                seededAuto = useAutoPose;
                seededBlue = blue;
                expected = expectedStart(useAutoPose, blue, startX);
                drive.setPose(expected);
                initPose = expected;
                initWatch.reference();
                RunLog.event(String.format(Locale.US, "PINPOINT INIT manual reset: %s; the device was reseeded to (%.2f, %.2f, %.1f deg) (it read %.2f, %.2f, %.1f deg; position written only, the IMU is not recalibrated)",
                        discarded ? "the driver pressed D-pad up and the auto pose is discarded" : "the alliance was changed to " + (blue ? "BLUE" : "RED"),
                        expected.position.x, expected.position.y, expected.heading.toDegrees(), was.position.x, was.position.y, was.heading.toDegrees()));
            }
            drive.updatePoseEstimate();
            final boolean keepPose = useAutoPose && loc.startMode == PinpointLocalizer.StartMode.ADOPTED;
            final Pose2d expectedNow = expected;
            initWatch.update(() -> keepPose ? drive.getPose() : expectedNow);   // a continued auto pose is kept as it is (only the gyro is fixed); a default start is reseeded
            if (mechanisms.counter != null) mechanisms.counter.update();
            Pose2d p = drive.getPose();
            // continuing: the device's own pose was adopted (not reset), so the robot may be anywhere and the pose is only checked for a healthy device
            boolean continuing = useAutoPose && loc.startMode == PinpointLocalizer.StartMode.ADOPTED;
            boolean poseOk = continuing ? loc.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    : Math.hypot(p.position.x - expected.position.x, p.position.y - expected.position.y) < 1.5
                    && Math.abs(Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - expected.heading.toDouble()))) < 3.0;
            double savedDiffIn = Math.hypot(p.position.x - expected.position.x, p.position.y - expected.position.y);
            double savedDiffDeg = Math.abs(Math.toDegrees(Rotation2d.normalize(p.heading.toDouble() - expected.heading.toDouble())));
            telemetry.addData("Chassis profile", profile.label());
            telemetry.addData("Pinpoint INIT watch", initWatch.text());
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Start pose", useAutoPose
                    ? String.format("AUTO pose, saved %.0f s ago (D-pad up on gamepad 1 discards it and reseeds the default start)", PoseStorage.ageSec())
                    : blue ? "default start pose (blue: rear wall, facing +X)" : "default start pose (red: audience wall, facing -X)");
            if (continuing) {
                telemetry.addData("Pinpoint", "%s   pose %.1f, %.1f, %.0f deg   CONTINUING from the auto: the device was not reset or reseeded   %s", loc.getDeviceStatus(),
                        p.position.x, p.position.y, p.heading.toDegrees(), poseOk ? "OK" : "WARNING: the device is not READY");
                telemetry.addData("Auto saved", "%.1f, %.1f, %.0f deg; the device differs by %.1f in / %.0f deg%s", expected.position.x, expected.position.y,
                        expected.heading.toDegrees(), savedDiffIn, savedDiffDeg,
                        savedDiffIn > 3.0 || savedDiffDeg > 5.0 ? "   CHECK where the robot really is (it moved after the auto's last save, or the save was stale); D-pad up reseeds" : "");
            } else {
                telemetry.addData("Pinpoint", "%s   pose %.1f, %.1f, %.0f deg   %s   (%s)", loc.getDeviceStatus(),
                        p.position.x, p.position.y, p.heading.toDegrees(),
                        poseOk && loc.seedConfirmed ? "OK" : "WARNING: does not match the start pose (do not move the robot after INIT; restart the opmode)",
                        loc.startMode == PinpointLocalizer.StartMode.RESEEDED_AFTER_FAILED_ADOPT ? "the device was not usable as it was: reset and reseeded with the auto's pose, see the log"
                                : loc.startMode == PinpointLocalizer.StartMode.ADOPTED ? "reseeded to the default start (position written, the IMU was not recalibrated)"
                                : "reset, recalibrated and seeded with the default start");
            }
            telemetry.addData("Mechanisms present", mechanisms.describe());
            if (mechanisms.rampPositionUnknown()) telemetry.addData("Ramp", "position unknown: not commanded in INIT, it stows when you press Start");
            telemetry.addData("CS5 FULL", FULL_AUTO ? "FULL AUTO (set in the code): a FULL (4 entered) stops the intake, locks the pusher, runs the intake OUT and arms the auto-launch"
                    : "COUNT ONLY: no CS5 FULL sequence (no pusher lock, no auto-launch on FULL). The intake runs IN"
                            + (LoadKeeper.ENABLED && LoadKeeper.CAPACITY_STOP_ENABLED ? " and stops by itself while the track is full (CS1 to CS4)" : " the whole time (the stop on a full track is switched off)"));
            telemetry.addData("Launch speed and aim", "2-D launch grid (the 1-D launch map and the formula aim where the grid has no data)");
            if (aimsRestored) {
                telemetry.addData("Remembered aim", "continued from the last TeleOp: rear %+.0f, audience %+.0f deg (D-pad up discards it with the pose)",
                        cellNudgeDeg[(blue ? HiveTarget.BLUE_REAR : HiveTarget.RED_REAR).ordinal()], cellNudgeDeg[(blue ? HiveTarget.BLUE_AUDIENCE : HiveTarget.RED_AUDIENCE).ordinal()]);
            }
            telemetry.addData("CS5 held count", !hasCs5 ? "no CS5: no count"
                    : heldSaved ? String.format(Locale.US, "starts at %d (load order %s), saved by the last opmode %.0f s ago (D-pad up on gamepad 1 discards it)", mechanisms.getHeldByEntries(), mechanisms.getLoadOrder().isEmpty() ? "-" : mechanisms.getLoadOrder(), PoseStorage.heldAgeSec())
                    : "starts at 0 (nothing saved to continue from)");
            telemetry.addData("Flywheel position", mechanisms.flywheelPositionText());
            telemetry.addData("Element counter", mechanisms.counter == null ? "not configured"
                    : mechanisms.counter.isValid() ? "reading   " + mechanisms.counter.stackString()
                    : "NOT READING (all four sensors must answer; count by eye in the match if it stays this way)");
            telemetry.addData("Gamepad 1 (driver)", assigned(gamepad1) ? "assigned" : "NOT ASSIGNED: press Start + A on it");
            telemetry.addData("Gamepad 2 (operator)", assigned(gamepad2) ? "assigned" : "NOT ASSIGNED: press Start + B on it");
            telemetry.addLine(useAutoPose ? "Press Start on the Driver Station when ready."
                    : "Gamepad 1: D-pad right = BLUE, D-pad left = RED, then press Start on the Driver Station.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RunLog.started();
        RunLog.event(initWatch.startLine());

        Pose2d defaultStart = expectedStart(false, blue, startX);
        boolean continuingAtStart = useAutoPose && loc.startMode == PinpointLocalizer.StartMode.ADOPTED;
        Pose2d atStart = drive.getPose();
        Pose2d startPose = continuingAtStart ? atStart : expected;
        RunLog.event(String.format(Locale.US, "PINPOINT at Start: %s, pose (%.2f, %.2f, %.1f deg), moved %.2f in / %.1f deg since INIT, device %s, seedConfirmed %s%s",
                continuingAtStart ? "CONTINUING from the auto" : loc.startMode == PinpointLocalizer.StartMode.RESEEDED_AFTER_FAILED_ADOPT && useAutoPose ? "reseeded with the auto's pose" : "seeded with the default start",
                atStart.position.x, atStart.position.y, atStart.heading.toDegrees(),
                Math.hypot(atStart.position.x - initPose.position.x, atStart.position.y - initPose.position.y),
                Math.abs(Math.toDegrees(Rotation2d.normalize(atStart.heading.toDouble() - initPose.heading.toDouble()))),
                loc.getDeviceStatus(), loc.seedConfirmed,
                continuingAtStart ? "" : " (the robot must not have moved since INIT: a move shows as an error in the pose)"));
        double driverForwardRad = Math.toRadians(blue ? BLUE_DRIVER_FORWARD_DEG : RED_DRIVER_FORWARD_DEG);

        mechanisms.stowRampAtStart();              // the first and only ramp command of the start (it was left alone in INIT)
        mechanisms.holdFlywheelPollenAtStart();    // the flywheel position servo: POLLEN, held all match (nothing moved in INIT)
        mechanisms.setOpenCell(blue ? HiveTarget.BLUE_REAR : HiveTarget.RED_AUDIENCE);
        mechanisms.setBlueAlliance(blue);
        // the auto's ALLIANCE CHECK (2026-12-12, user; built, not run): the colour of the nectar a sure read saw at the auto's own nectar pickup is our nectar's colour; it decides which colour the
        // auto-eject and the opponent warning treat as the opponent's (a disagreement is shown on the screen; the aim and the pose keep the alliance)
        String nectarCheck = PoseStorage.nectarCheck(NECTAR_CHECK_MAX_AGE_SEC);
        if (nectarCheck.isEmpty()) {
            mechanisms.setOwnNectarColour(null, "no fresh alliance check from an auto (" + (PoseStorage.nectarCheckDetail().isEmpty() ? "none saved" : PoseStorage.nectarCheckDetail()) + ")");
        } else {
            boolean checkBlue = nectarCheck.equals("B");
            mechanisms.setOwnNectarColour(checkBlue, (checkBlue == blue ? "CONFIRMED by the auto: " : "the auto DISAGREES with the alliance " + (blue ? "BLUE" : "RED") + ", the auto's nectar colour is used: ") + PoseStorage.nectarCheckDetail());
        }
        mechanisms.setAutoEjectAllowed(AUTO_EJECT);   // a sure opponent nectar on CS2 or CS3 is ejected by itself (Mechanisms.AUTO_EJECT_OPPONENT), 2026-12-12
        mechanisms.setAutoTarget(true);            // the target is the closer of the alliance's own two cells: nothing to pick
        mechanisms.setEntryFullActionsAllowed(FULL_AUTO);   // ... except STOPPED when FULL (4 entered by the CS5 count since the last salvo), OUT to clear a 5th element under CS5, the pusher locked, the auto-launch armed: Mechanisms.ENTRY_FULL_ACTIONS, 2026-11-14
        mechanisms.setIntakeAlwaysOn(true);        // the intake is always IN, whatever the count and the pusher lock say; only the operator's left trigger and a reject run it OUT (and, since 2026-12-05, the load keeper below: it stops it on a full track and runs it OUT for a moment to clear a fourth element that does not fit)
        mechanisms.setBeamThreadAllowed(true);    // the beam break on its own thread, its count logged only (Mechanisms.BEAM_THREAD_ENABLED), 2026-12-06
        mechanisms.setFullFlagLogAllowed(true);   // the CS1 full flag, logged only (Mechanisms.CS1_FLAG_IGNORE_AFTER_SEC), 2026-12-06
        mechanisms.setReadyRecheckAllowed(true);   // READY RECHECK: a mixed load read again at the launch-ready angle (Mechanisms.RECHECK_AFTER_READY), 2026-12-13 after Q57
        mechanisms.setManualLoadControl(MANUAL_LOAD_CONTROL);   // 2026-12-09 late (user): the load by hand, the arm at HOLD until a launch, the feed wheel with the intake
        mechanisms.setEmptyPressGuardAllowed(true);   // 2026-12-10 (user): a launch press just after a clean salvo with the track surely empty is ignored (Mechanisms.EMPTY_PRESS_GUARD)
        mechanisms.setNectarDeltaByDistance(NECTAR_DELTA_BY_DISTANCE);   // 2026-12-09 late (user): the nectar speed by the distance (Mechanisms.NECTAR_DELTA_A)
        mechanisms.setLoadKeeperAllowed(true);   // the nectar wait position, the intake stop by width and the clear of a fourth element that does not fit (LoadKeeper), 2026-12-05
        mechanisms.setMixedSalvoAllowed(true);   // a load the track sensors read as mixed pollen and nectar is launched element by element (Mechanisms.MIXED_SALVO_ENABLED), 2026-12-05
        mechanisms.setSeededBandAllowed(true);   // the flywheel runs the seeded band law with the element boost and the per-element speed log (Mechanisms.SEEDED_BAND_IN_TELEOP), 2026-12-06
        mechanisms.setAutoStopAfterSalvo(false);   // the flywheel runs the whole time ...
        mechanisms.setSpinRequested(true);         // ... from Start until the opmode ends (no control stops it)
        mechanisms.setLaunchGrid(true, "TeleOp - Competition at Start");
        mechanisms.setLaunchMaps1D(LAUNCH_MAPS_1D, "TeleOp - Competition at Start, LAUNCH_MAPS_1D");   // the speed and the aim of every launch: the 2-D launch grid where it has data, else the 1-D launch map and the formula aim

        RunLog.event("SETUP CS5 FULL mode: " + (FULL_AUTO ? "FULL AUTO (the intake / lock / auto-launch act on FULL)" : "COUNT ONLY (no CS5 FULL sequence: no pusher lock and no auto-launch on FULL; the stop of the intake on a full track is the load keeper's, from CS1 to CS4, "
                + (LoadKeeper.ENABLED && LoadKeeper.CAPACITY_STOP_ENABLED ? "on" : "switched off") + ")"));
        RunLog.event(String.format("SETUP profile %s, alliance %s, start pose %s (%.1f, %.1f, %.1f deg), driver forward %.0f deg; %s",
                profile.name, blue ? "BLUE" : "RED", useAutoPose ? "from the AUTO" : "default",   // (pull_logs.py parses this; the PINPOINT lines say whether the device was adopted)
                startPose.position.x, startPose.position.y, startPose.heading.toDegrees(), Math.toDegrees(driverForwardRad),
                mechanisms.describe()));
        RunLog.event("SETUP gamepad 1 " + (assigned(gamepad1) ? "assigned" : "NOT ASSIGNED") + " (" + gamepad1.type() + "), gamepad 2 "
                + (assigned(gamepad2) ? "assigned" : "NOT ASSIGNED") + " (" + gamepad2.type() + ")");
        drive.startPoseHealthLog(hardwareMap);   // 2026-12-10: the hub IMU beside the Pinpoint and the PINPOINT HEALTH lines
        final HeadingGuard headingGuard = new HeadingGuard(drive);   // 2026-12-12 (user): a Pinpoint heading jump is flagged and adopted from the hub IMU (HeadingGuard.ADOPT)
        final Pp2Watch pp2Watch = new Pp2Watch(hardwareMap);   // 2026-12-13 (user): a second Pinpoint "pp2" as a heading witness, LOG ONLY (Pp2Watch.ENABLED turns it all off)
        RunLog.setSampler("x,y,hdg_deg,stick_up,stick_right,cmd_fwd,cmd_left,cmd_turn,drive_mode,lock_err_deg," + Mechanisms.SAMPLE_COLUMNS + ",a_lf,a_lb,a_rb,a_rf,grid_zone,grid_speed,grid_resid_deg," + PinpointLocalizer.SAMPLE_COLUMNS + "," + HubImu.SAMPLE_COLUMNS + ",hg_d_deg," + Pp2Watch.SAMPLE_COLUMNS, SAMPLE_PERIOD_MS,
                () -> String.format(Locale.US, "%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%.1f,%s,%s", logX, logY, logHeadingDeg, logUp, logRight, cmdForward, cmdLeft,
                        cmdTurn, backupMode ? "backup" : fieldOriented ? "field" : "robot", lockErrDeg, mechanisms.sampleRow() + "," + drive.wheelAmpsRow() + "," + gridColumns(mechanisms) + "," + drive.pinpointRow() + "," + drive.poseHealthRow(),
                        (Double.isNaN(headingGuard.divergenceDeg()) ? "" : String.format(Locale.US, "%.2f", headingGuard.divergenceDeg())) + "," + pp2Watch.sampleRow(drive.getPose().heading.toDegrees())));
        boolean gamepad1Was = assigned(gamepad1), gamepad2Was = assigned(gamepad2);

        boolean reseedDown = false, reseeded = false, backupHeld = false, manualLockOn = false, autoLockSuppressed = false, prevDriverLock = false;
        int salvosSeen = 0;
        ElapsedTime backupHold = new ElapsedTime();
        ElapsedTime reseedHold = new ElapsedTime();
        boolean snapDown = false, snapDone = false;
        ElapsedTime snapHold = new ElapsedTime(), snapShown = new ElapsedTime();
        String snapText = "";
        boolean cornerDown = false, cornerDone = false;
        boolean poseOffField = false;
        double offFieldStart = 0.0, offFieldWorst = 0.0, offFieldPastSince = Double.NaN;
        ElapsedTime cornerHold = new ElapsedTime();
        boolean lockOn = false, lockWasAligned = false, autoLockLatched = false, pinpointBad = false;
        Telemetry.DisplayFormat shownFormat = null;   // the display format last set (the match screen is HTML, the verbose one CLASSIC)
        boolean launchWaiting = false;   // a driver launch queued until the lock is ALIGNED
        ElapsedTime launchAlignClock = new ElapsedTime();
        String lastLaunchAim = "none yet";   // the aim line of the last launch (with the lock state and nudge then), repeated in the operator's reports that follow it
        HiveTarget lastLaunchCell = null;    // the cell of the last launch: the operator's report of where it landed applies to this cell
        HiveDash hiveDash = new HiveDash(profile.robotDepthIn, profile.robotWidthIn, profile.originFromBackIn);
        HiveDash.Input dashIn = new HiveDash.Input();
        ParkDash parkDash = new ParkDash(profile.robotDepthIn, profile.robotWidthIn, profile.originFromBackIn);
        ParkDash.Input parkIn = new ParkDash.Input();
        HoldPosition hold = new HoldPosition();
        boolean driveHeld = false, driveHeldGaveUp = false;
        ElapsedTime driveHeldClock = new ElapsedTime();
        double heldStartX = 0.0, heldStartY = 0.0, heldMaxStick = 0.0, heldStartAngle = 0.0, heldStartSpeed = 0.0;
        boolean dashOverride = false;   // Hive Dash has taken over the target cell (the nearest-cell logic is off until it lets go)
        ElapsedTime pinpointBadFor = new ElapsedTime();
        ElapsedTime loopClock = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopClock.seconds();
            loopClock.reset();
            PoseVelocity2d measured = null;
            if (!backupMode) {
                // a Pinpoint that stops answering (a read error, a fault status, or an exception) for BACKUP_PINPOINT_FAULT_SEC is not a blip
                boolean bad;
                String badWhy;
                try {
                    measured = drive.updatePoseEstimate();
                    GoBildaPinpointDriver.DeviceStatus status = loc.getDeviceStatus();
                    bad = status != GoBildaPinpointDriver.DeviceStatus.READY;
                    badWhy = "status " + status;
                } catch (RuntimeException e) {
                    bad = true;
                    badWhy = e.toString();
                }
                if (bad && !pinpointBad) {
                    pinpointBad = true;
                    pinpointBadFor.reset();
                    RunLog.event("PINPOINT fault: " + badWhy + " (backup mode if it lasts " + BACKUP_PINPOINT_FAULT_SEC + " s)");
                } else if (bad && pinpointBadFor.seconds() >= BACKUP_PINPOINT_FAULT_SEC) {
                    enterBackupMode("Pinpoint " + badWhy + " for " + String.format(Locale.US, "%.1f", pinpointBadFor.seconds()) + " s", mechanisms);
                } else if (!bad && pinpointBad) {
                    pinpointBad = false;
                    RunLog.event(String.format(Locale.US, "PINPOINT recovered after %.2f s (a blip, no backup mode)", pinpointBadFor.seconds()));
                }
            }
            if (!backupMode && !pinpointBad && headingGuard.update(measured == null ? Double.NaN : measured.angVel)) pp2Watch.reanchor("heading adopted");   // may set the heading (HEADING ADOPTED)
            pp2Watch.update(drive.getPose().heading.toDegrees(), measured == null ? Double.NaN : Math.toDegrees(measured.angVel));   // log only
            Pose2d pose = drive.getPose();
            if (!backupMode) {
                PoseStorage.save(pose, blue);
                PoseStorage.saveAims(cellNudgeDeg);   // the remembered aims go with the pose they correct
            }
            PoseStorage.saveHeld(mechanisms.getHeldForHandOver(), mechanisms.getLoadOrder());   // the CS5 held count, for a TeleOp that has to be restarted (also in backup mode: the count does not need the pose); -1, nothing to hand over, while CS5 is switched off (EntryCounter.CS5_PRESENT false since 2026-12-06)
            double heading = pose.heading.toDouble();

            // driver: stick up = away from the driver, stick right = the driver's right, both in field terms
            double scale = gamepad1.left_trigger > TRIGGER_THRESHOLD ? PRECISION_SCALE : 1.0;
            double up = -gamepad1.left_stick_y * scale;
            double right = gamepad1.left_stick_x * scale;
            logUp = up;
            logRight = right;
            double robotForward, robotLeft;
            if (fieldOriented) {
                double fieldX = up * Math.cos(driverForwardRad) + right * Math.cos(driverForwardRad - Math.PI / 2.0);
                double fieldY = up * Math.sin(driverForwardRad) + right * Math.sin(driverForwardRad - Math.PI / 2.0);
                robotForward = fieldX * Math.cos(heading) + fieldY * Math.sin(heading);
                robotLeft = -fieldX * Math.sin(heading) + fieldY * Math.cos(heading);
            } else {
                robotForward = up;
                robotLeft = -right;
            }
            cmdForward = robotForward;
            cmdLeft = robotLeft;
            double manualTurn = -gamepad1.right_stick_x * TURN_SCALE * scale;
            // Hive Dash (driver D-pad, held): drive to the launch spot of a cell, lock on it, launch when aligned. It uses this loop's pose and flags; nothing is read again.
            int heldEstimate = mechanisms.getHeldEstimate();   // the higher of the CS5 entry count and the counter's (CS1 to CS4; the counter alone while CS5 is switched off, since 2026-12-06), -1 when neither reads: 0 means nothing to launch
            dashIn.pose = pose;
            dashIn.measured = measured;
            // Park Dash (driver D-pad up / down, held) shares the loop's pose and flags; the two dashes never run together
            parkIn.pose = pose;
            parkIn.measured = measured;
            parkIn.requested = hiveDash.state() != HiveDash.State.IDLE ? ParkDash.Corner.NONE : ParkDash.cornerForDpad(gamepad1.dpad_up, gamepad1.dpad_down);
            parkIn.blue = blue;
            parkIn.driverForwardRad = driverForwardRad;
            parkIn.blockedWhy = backupMode ? "backup mode" : pinpointBad ? "Pinpoint fault" : !loc.seedConfirmed ? "pose not seeded" : null;
            parkIn.otherDashBusy = hiveDash.state() != HiveDash.State.IDLE;
            long profiledPark = LoopProfiler.start();
            ParkDash.Output park = parkDash.update(parkIn);
            LoopProfiler.stop("park_dash", profiledPark);
            if (park.stowRamp) mechanisms.requestStowNow();   // the ramp must not be dragged into the zone; the dash does not wait for it
            dashIn.requestedCell = parkDash.state() != ParkDash.State.IDLE ? null : HiveDash.cellForDpad(gamepad1.dpad_left, gamepad1.dpad_right, blue, driverForwardRad);
            dashIn.blue = blue;
            dashIn.blockedWhy = backupMode ? "backup mode" : pinpointBad ? "Pinpoint fault" : !loc.seedConfirmed ? "pose not seeded" : null;
            dashIn.counterReadsEmpty = heldEstimate == 0;
            dashIn.hasElements = heldEstimate != 0;
            dashIn.lockAligned = targetLock.isAligned();
            dashIn.launchBusy = mechanisms.isLaunchBusy();
            long profiledHive = LoopProfiler.start();
            HiveDash.Output dash = hiveDash.update(dashIn);
            LoopProfiler.stop("hive_dash", profiledHive);   // route planning on the first loop of a dash shows as the maximum
            mechanisms.setDashLaunchDistance(dash.overrideCell != null ? dash.overrideDistanceIn : 0.0);
            if (dash.overrideCell != null) mechanisms.setDashLaunchSpot(dash.overrideGoalX, dash.overrideGoalY);
            if (dash.overrideCell != null) {
                if (!dashOverride) {
                    dashOverride = true;
                    mechanisms.setAutoTarget(false);
                }
                mechanisms.setOpenCell(dash.overrideCell);
            } else if (dashOverride) {
                dashOverride = false;
                mechanisms.setAutoTarget(true);
            }
            if (dash.translation) {
                robotForward = dash.forward;
                robotLeft = dash.left;
                cmdForward = dash.forward;
                cmdLeft = dash.left;
            }
            if (park.translation) {
                robotForward = park.forward;
                robotLeft = park.left;
                cmdForward = park.forward;
                cmdLeft = park.left;
            }
            // target lock: HELD on the driver's right bumper (it was the right trigger until 2026-11-05; the automatic lock when full is off unless AUTO_LOCK_WHEN_FULL is set; the operator has no lock control).
            boolean driverLockHeld = gamepad1.right_bumper;
            if (driverLockHeld != prevDriverLock) {
                prevDriverLock = driverLockHeld;
                RunLog.event("COMMAND target lock " + (driverLockHeld ? "held ON (driver right bumper)" : "released (driver right bumper)") + (backupMode ? " (no effect: backup mode)" : ""));
            }
            manualLockOn = driverLockHeld;
            if (mechanisms.getSalvosDone() != salvosSeen) {
                salvosSeen = mechanisms.getSalvosDone();
                if (autoLockLatched) RunLog.event("TARGET LOCK released: the salvo is done");
                autoLockLatched = false;
                autoLockSuppressed = true;
            }
            boolean manualLock = manualLockOn;
            boolean fullNow = mechanisms.isFull();
            if (fullNow) {
                if (!autoLockSuppressed) autoLockLatched = true;
            } else {
                autoLockSuppressed = false;
                if (!mechanisms.isLaunchBusy()) autoLockLatched = false;
            }
            boolean lockWanted = !backupMode && (manualLock || (AUTO_LOCK_WHEN_FULL && autoLockLatched) || dash.lockWanted);
            if (lockWanted) {
                HiveTarget lockTarget = mechanisms.getOpenCell();
                if (!lockOn) {
                    lockOn = true;
                    lockWasAligned = false;
                    RunLog.event(String.format(Locale.US, "TARGET LOCK on (%s): %s at (%.2f, %.2f), %.1f in away, robot pose (%.1f, %.1f, %.1f deg), alliance %s",
                            manualLock ? "manual" : dash.lockWanted ? "Hive Dash" : "full", lockTarget, lockTarget.x, lockTarget.y, lockTarget.distanceFrom(pose), pose.position.x, pose.position.y,
                            pose.heading.toDegrees(), blue ? "BLUE" : "RED"));
                }
                long profiledLock = LoopProfiler.start();
                // the aim of the 2-D launch grid (only where it has data), as a residual on the bearing; else (NaN) the formula
                LaunchGridMap.Result gridAim = launchLookup(lockTarget, pose, blue);
                double gridResidual = gridAim.hasValues() ? gridAim.residualDeg : Double.NaN;
                cmdTurn = targetLock.turn(pose, measured == null ? 0.0 : measured.angVel, lockTarget,
                        TargetLock.farCellExtraLeftIn(lockTarget, blue), cellNudgeDeg[lockTarget.ordinal()], 0.0, dt, gridResidual);   // no driver nudge since 2026-12-11 (user; it was left bumper + right stick X)
                LoopProfiler.stop("target_lock", profiledLock);
                lockErrDeg = targetLock.errorDeg();
                boolean aligned = targetLock.isAligned();
                if (aligned && !lockWasAligned) {
                    RunLog.event(String.format(Locale.US, "TARGET LOCK aligned: error %+.1f deg, nudge %+.1f deg, %.1f in from %s, bearing %.1f deg, robot pose (%.1f, %.1f, %.1f deg)",
                            lockErrDeg, targetLock.trimDeg(), lockTarget.distanceFrom(pose), lockTarget, targetLock.bearingDeg(),
                            pose.position.x, pose.position.y, pose.heading.toDegrees()));
                }
                lockWasAligned = aligned;

            } else {
                if (lockOn) {
                    lockOn = false;
                    targetLock.release();
                    RunLog.event("TARGET LOCK off");
                }
                lockErrDeg = Double.NaN;
                cmdTurn = dash.turnActive ? dash.turn : park.turnActive ? park.turn : manualTurn;
            }
            // hold position while launching: from the launch request to the end of the salvo the robot holds the pose it settled in (the sticks cancel it at once)
            boolean dashDriving = (dash.translation && (Math.abs(dash.forward) + Math.abs(dash.left) > 1e-3)) || (park.translation && (Math.abs(park.forward) + Math.abs(park.left) > 1e-3));
            boolean driverMoving = Math.abs(gamepad1.left_stick_x) > 0.1 || Math.abs(gamepad1.left_stick_y) > 0.1 || (!lockOn && Math.abs(gamepad1.right_stick_x) > 0.1);
            // DRIVE LOCK during the salvo's launching sweep (LOCK_DRIVE_DURING_SALVO): the translation is zero, HOLD POSITION keeps the pose and the sticks do not cancel it
            boolean inSweep = LOCK_DRIVE_DURING_SALVO && !backupMode && mechanisms.isLaunchSweep();
            if (!inSweep) driveHeldGaveUp = false;
            boolean wantHeld = inSweep && !driveHeldGaveUp;
            if (wantHeld && !driveHeld) {
                driveHeld = true;
                driveHeldClock.reset();
                heldStartX = pose.position.x;
                heldStartY = pose.position.y;
                heldMaxStick = 0.0;
                heldStartAngle = mechanisms.pusher.getSalvoProgressDeg();
                heldStartSpeed = measured == null ? 0.0 : Math.hypot(measured.linearVel.x, measured.linearVel.y);
            }
            if (driveHeld && wantHeld && driveHeldClock.seconds() > DRIVE_LOCK_MAX_SEC) {
                driveHeldGaveUp = true;
                wantHeld = false;
                RunLog.event(String.format(Locale.US, "DRIVE HELD gave up after %.1f s: the pusher is still in the sweep (a jam?)", driveHeldClock.seconds()));
            }
            if (wantHeld) {
                heldMaxStick = Math.max(heldMaxStick, Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y));
                robotForward = 0.0;
                robotLeft = 0.0;
                cmdForward = 0.0;
                cmdLeft = 0.0;
                driverMoving = false;
            } else if (driveHeld) {
                driveHeld = false;
                double progress = mechanisms.pusher != null ? mechanisms.pusher.getSalvoProgressDeg() : Double.NaN;
                RunLog.event(String.format(Locale.US, "DRIVE HELD ended after %.2f s (the pusher at %s deg of its travel, from %.0f; the robot was doing %.1f in/s when it began): the robot moved %.2f in, the driver pushed up to %.2f",
                        driveHeldClock.seconds(), Double.isNaN(progress) ? "the end of the sweep" : String.format(Locale.US, "%.0f", progress), heldStartAngle, heldStartSpeed,
                        Math.hypot(pose.position.x - heldStartX, pose.position.y - heldStartY), heldMaxStick));
            }
            long profiledHold = LoopProfiler.start();
            HoldPosition.Output holding = hold.update(pose, measured, !backupMode && !pinpointBad && (mechanisms.isLaunchBusy() || parkDash.holdWanted()), driverMoving || dashDriving || backupMode || pinpointBad, !lockOn, wantHeld);
            LoopProfiler.stop("hold", profiledHold);
            if (holding.active) {
                robotForward = holding.forward;
                robotLeft = holding.left;
                cmdForward = holding.forward;
                cmdLeft = holding.left;
                if (holding.turnActive) cmdTurn = holding.turn;
            }
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(robotForward, robotLeft), cmdTurn));
            logX = pose.position.x;
            logY = pose.position.y;
            logHeadingDeg = pose.heading.toDegrees();

            if (assigned(gamepad1) != gamepad1Was || assigned(gamepad2) != gamepad2Was) {
                gamepad1Was = assigned(gamepad1);
                gamepad2Was = assigned(gamepad2);
                RunLog.event("GAMEPAD assignment changed: gamepad 1 " + (gamepad1Was ? "assigned" : "NOT ASSIGNED")
                        + ", gamepad 2 " + (gamepad2Was ? "assigned" : "NOT ASSIGNED"));
            }

            // read both edges every loop so a press made without the guard cannot trigger an override later
            if (gamepad1.left_bumper && gamepad1.x && !backupMode) {
                if (!backupHeld) {
                    backupHeld = true;
                    backupHold.reset();
                } else if (backupHold.seconds() >= BACKUP_HOLD_SEC) {
                    enterBackupMode("driver held left bumper + X", mechanisms);
                }
            } else {
                backupHeld = false;
            }

            if (gamepad1.left_bumper && gamepad1.right_trigger > TRIGGER_THRESHOLD && !backupMode) {   // the reseed chord: left bumper + right trigger (the right bumper is the target lock)
                if (!reseedDown) {
                    reseedDown = true;
                    reseeded = false;
                    reseedHold.reset();
                }
                if (!reseeded && reseedHold.seconds() >= RESEED_HOLD_SEC) {
                    drive.setPose(defaultStart);
                    headingGuard.reanchor("the driver's reseed"); pp2Watch.reanchor("the driver's reseed");
                    reseeded = true;
                    Arrays.fill(cellNudgeDeg, 0.0);   // the remembered aim corrected the drift of the old pose
                    RunLog.event("DRIVER reseed cleared the remembered aim of every cell");
                    RunLog.event(String.format("DRIVER pose reseeded to the default start (was %.1f, %.1f, %.1f deg)",
                            pose.position.x, pose.position.y, pose.heading.toDegrees()));
                }
            } else {
                reseedDown = false;
            }

            // WALL SNAP (2026-12-10 late): Y (B until 2026-12-11, user) with a face squared on a wall
            if (gamepad1.y && !gamepad1.left_bumper) {
                if (!snapDown) {
                    snapDown = true;
                    snapDone = false;
                    snapHold.reset();
                }
                if (!snapDone && snapHold.seconds() >= WALL_SNAP_HOLD_SEC) {
                    snapDone = true;
                    if (backupMode) {
                        snapText = "WALL SNAP REFUSED: backup mode (no pose)";
                    } else {
                        WallSnap.Result ws = WallSnap.compute(pose, profile);
                        if (ws.ok()) {
                            drive.setPose(ws.pose);
                            headingGuard.reanchor("a wall snap"); pp2Watch.reanchor("a wall snap");
                            Arrays.fill(cellNudgeDeg, 0.0);   // the remembered aims corrected the old pose's drift
                            snapText = "WALL SNAP: " + ws.text;
                            RunLog.event(String.format(Locale.US, "WALL SNAP: pose (%.2f, %.2f, %.1f deg) -> (%.2f, %.2f, %.1f deg); %s; the remembered aim of every cell cleared",
                                    pose.position.x, pose.position.y, pose.heading.toDegrees(), ws.pose.position.x, ws.pose.position.y, ws.pose.heading.toDegrees(), ws.text));
                        } else {
                            snapText = "WALL SNAP " + ws.text;
                            RunLog.event(String.format(Locale.US, "WALL SNAP %s; pose (%.2f, %.2f, %.1f deg) kept", ws.text, pose.position.x, pose.position.y, pose.heading.toDegrees()));
                        }
                    }
                    if (backupMode) RunLog.event(snapText);
                    snapShown.reset();
                }
            } else {
                snapDown = false;
            }

            // CORNER SQUARE (2026-12-11, user): driver X alone, held, with two faces flat in any corner: sets x, y and heading in full (WallSnap.computeCorner)
            if (gamepad1.x && !gamepad1.left_bumper) {
                if (!cornerDown) {
                    cornerDown = true;
                    cornerDone = false;
                    cornerHold.reset();
                }
                if (!cornerDone && cornerHold.seconds() >= CORNER_SQUARE_HOLD_SEC) {
                    cornerDone = true;
                    if (backupMode) {
                        snapText = "CORNER SQUARE REFUSED: backup mode (no pose)";
                        RunLog.event(snapText);
                    } else {
                        WallSnap.Result cs = WallSnap.computeCorner(pose, profile);
                        if (cs.ok()) {
                            drive.setPose(cs.pose);
                            headingGuard.reanchor("a corner square"); pp2Watch.reanchor("a corner square");
                            Arrays.fill(cellNudgeDeg, 0.0);   // the remembered aims corrected the old pose's error
                            snapText = "CORNER SQUARE: " + cs.text;
                            RunLog.event(String.format(Locale.US, "CORNER SQUARE: pose (%.2f, %.2f, %.1f deg) -> (%.2f, %.2f, %.1f deg); %s; the remembered aim of every cell cleared",
                                    pose.position.x, pose.position.y, pose.heading.toDegrees(), cs.pose.position.x, cs.pose.position.y, cs.pose.heading.toDegrees(), cs.text));
                        } else {
                            snapText = "CORNER SQUARE " + cs.text;
                            RunLog.event(String.format(Locale.US, "CORNER SQUARE %s; pose (%.2f, %.2f, %.1f deg) kept", cs.text, pose.position.x, pose.position.y, pose.heading.toDegrees()));
                        }
                    }
                    snapShown.reset();
                }
            } else {
                cornerDown = false;
            }

            // operator
            // no operator right trigger since 2026-12-11 (user): it forced the intake IN, which does nothing with the intake always IN and the pusher lock off
            mechanisms.setManualOuttake(gamepad2.left_trigger > TRIGGER_THRESHOLD);
            boolean launchNow = false;
            boolean launchHeldNow = false;
            boolean aPress = gamepad1.aWasPressed();
            if (aPress) {
                String emptyWhy = mechanisms.emptyPressRefusal();   // 2026-12-10: the second press after a salvo with nothing left to launch
                if (emptyWhy != null) {
                    aPress = false;
                    mechanisms.noteEmptyPressIgnored(emptyWhy);
                }
            }
            // HEADING GUARD launch gate (2026-12-12, user): a forced hub read at the press; a heading jump found is adopted and the launch waits for the lock to re-align
            boolean gateAdopted = aPress && !backupMode && !pinpointBad && headingGuard.gate(measured == null ? Double.NaN : measured.angVel);
            if (gateAdopted) pp2Watch.reanchor("heading adopted (gate)");
            if (aPress) {
                if (LAUNCH_WAITS_FOR_ALIGN && lockOn && (!targetLock.isAligned() || gateAdopted)) {
                    launchWaiting = true;
                    launchAlignClock.reset();
                    RunLog.event(String.format(Locale.US, "LAUNCH queued until the lock is ALIGNED (error %+.1f deg, at most %.1f s)%s%s", targetLock.errorDeg(), LAUNCH_ALIGN_WAIT_SEC,
                            gateAdopted ? "; the heading was just adopted from the hub (HEADING GUARD gate), so the lock re-aims first" : "",
                            LAUNCH_READIES_WHILE_ALIGNING ? "; the mechanisms get ready meanwhile, only the start waits" : ""));
                    if (LAUNCH_READIES_WHILE_ALIGNING) launchHeldNow = true;
                } else {
                    launchNow = true;
                }
            }
            if (launchWaiting) {
                if (!lockOn) {
                    launchWaiting = false;
                    RunLog.event("LAUNCH queue dropped: the lock was released before it aligned");
                    mechanisms.cancelHeldLaunch("the lock was released before it aligned");
                } else if (targetLock.isAligned() && !headingGuard.isPending()) {
                    launchWaiting = false;
                    RunLog.event(String.format(Locale.US, "LAUNCH released: aligned after %.2f s", launchAlignClock.seconds()));
                    if (LAUNCH_READIES_WHILE_ALIGNING && mechanisms.isLaunchStartHeld()) mechanisms.releaseLaunchStart(String.format(Locale.US, "aligned after %.2f s", launchAlignClock.seconds()));
                    else if (!LAUNCH_READIES_WHILE_ALIGNING) launchNow = true;
                } else if (launchAlignClock.seconds() > LAUNCH_ALIGN_WAIT_SEC) {
                    launchWaiting = false;
                    RunLog.event(String.format(Locale.US, "LAUNCH queue dropped: still not aligned after %.1f s (error %+.1f deg)", LAUNCH_ALIGN_WAIT_SEC, targetLock.errorDeg()));
                    mechanisms.cancelHeldLaunch(String.format(Locale.US, "still not aligned after %.1f s", LAUNCH_ALIGN_WAIT_SEC));
                }
            }
            if (launchHeldNow) {
                lastLaunchAim = aimSummary(pose, mechanisms, blue, lockOn);
                lastLaunchCell = mechanisms.getOpenCell();
                if (launchBlockedInNoShot(mechanisms, "driver", backupMode, pinpointBad)) {
                    launchWaiting = false;
                } else {
                    RunLog.event("LAUNCH requested (start held until ALIGNED): " + lastLaunchAim);
                    mechanisms.requestLaunchHeld();
                    if (!mechanisms.isLaunchStartHeld()) launchWaiting = false;   // ignored (a salvo running, a fault): nothing to wait for
                }
            }
            if (dash.launchNow) launchNow = true;   // Hive Dash: aligned and stopped at the launch spot
            if (launchNow) {
                lastLaunchAim = aimSummary(pose, mechanisms, blue, lockOn);
                lastLaunchCell = mechanisms.getOpenCell();
                if (launchBlockedInNoShot(mechanisms, dash.launchNow ? "Hive Dash" : "driver", backupMode, pinpointBad)) {
                    launchNow = false;
                } else {
                    RunLog.event("LAUNCH requested: " + lastLaunchAim);
                    mechanisms.requestLaunch();
                }
            }
            if (gamepad2.rightBumperWasPressed() && gamepad2.left_bumper) mechanisms.requestReject();   // the reject: left bumper + right bumper (2026-12-11, user); the right bumper alone does nothing (no auto-launch since 2026-12-11)
            boolean operatorB = gamepad2.bWasPressed();   // read every loop; the eject needs the left bumper held, so it cannot be set off by accident
            if (operatorB && gamepad2.left_bumper) mechanisms.requestEject();   // the eject (LB + B since 2026-12-11, user; it was LB + A): one full nectar sweep that empties the track without driving backwards
            if (gamepad2.xWasPressed()) mechanisms.requestDeploy();
            boolean operatorY = gamepad2.yWasPressed();   // read once: with the left bumper held, Y is the pusher calibration instead of the stow
            if (operatorY && gamepad2.left_bumper) mechanisms.requestPusherCalibration();
            else if (operatorY) mechanisms.requestStowNow();   // stow at once: no flower check
            // the operator's reports of the last salvo (unguarded D-pad, seen from behind the robot); with the left bumper held they are resets instead
            boolean reportLeft = gamepad2.dpadLeftWasPressed(), reportRight = gamepad2.dpadRightWasPressed();
            boolean reportLow = gamepad2.dpadDownWasPressed(), reportHot = gamepad2.dpadUpWasPressed();   // down = landed LOW (more speed), up = landed HIGH (less speed)
            HiveTarget reportCell = lastLaunchCell != null ? lastLaunchCell : mechanisms.getOpenCell();
            if (gamepad2.left_bumper) {
                if (reportLeft || reportRight) {
                    cellNudgeDeg[reportCell.ordinal()] = 0.0;
                    RunLog.event("COMMAND remembered aim of " + reportCell + " cleared");
                }
                if (reportLow || reportHot) mechanisms.resetSpeedTrim();
            } else {
                if (reportLeft || reportRight) {
                    double before = cellNudgeDeg[reportCell.ordinal()];
                    double after = Math.max(-NUDGE_MAX_DEG, Math.min(NUDGE_MAX_DEG, before + (reportRight ? NUDGE_STEP_DEG : -NUDGE_STEP_DEG)));   // landed LEFT: aim right (clockwise, negative)
                    cellNudgeDeg[reportCell.ordinal()] = after;
                    RunLog.event(String.format(Locale.US, "REPORT landed %s (seen from behind the robot): remembered aim for %s %+.1f -> %+.1f deg | AT THE LAST LAUNCH: %s",
                            reportLeft ? "LEFT" : "RIGHT", reportCell, before, after, lastLaunchAim));
                }
                if (reportLow || reportHot) {
                    RunLog.event(String.format(Locale.US, "REPORT landed %s: speed trim %+.0f ticks/s | AT THE LAST LAUNCH: %s", reportLow ? "LOW / UNDER" : "HIGH / OVER",
                            reportLow ? SETPOINT_STEP : -SETPOINT_STEP, lastLaunchAim));
                    mechanisms.adjustManualSetpoint(reportLow ? SETPOINT_STEP : -SETPOINT_STEP);
                }
            }

            mechanisms.setAimLockHeld(!backupMode && (lockOn || hiveDash.state() != HiveDash.State.IDLE));   // the load type waits for a full track or an aim lock (the pre-ready arm position for a full track only, Mechanisms.PRE_READY_ON_AIM_LOCK)
            mechanisms.setPusherLockWanted(LAUNCH_READY_IN_TELEOP && !backupMode && (lockOn || hiveDash.state() != HiveDash.State.IDLE));   // the launch-ready pusher position during a target lock or a Hive Dash: OFF in the TeleOp from 2026-11-21 (LAUNCH_READY_IN_TELEOP false); the autos keep theirs
            mechanisms.update(pose);
            RunLog.tick();

            Telemetry.DisplayFormat wanted = TELEMETRY_VERBOSE ? Telemetry.DisplayFormat.CLASSIC : Telemetry.DisplayFormat.HTML;
            if (wanted != shownFormat) {
                shownFormat = wanted;
                telemetry.setDisplayFormat(wanted);
            }
            // POSE OFF THE FIELD (2026-12-11, user): the pose's centre more than OFF_FIELD_MARGIN_IN past where the robot can be on any heading
            double offLimit = FieldGeometry.HALF_IN - Math.min(profile.originFromSideIn(), Math.min(profile.originFromBackIn, profile.originFromFrontIn())) + OFF_FIELD_MARGIN_IN;
            double offBy = Math.max(Math.abs(pose.position.x), Math.abs(pose.position.y)) - offLimit;
            boolean pastNow = !backupMode && offBy > 0.0;
            if (!pastNow) offFieldPastSince = Double.NaN;
            else if (Double.isNaN(offFieldPastSince)) offFieldPastSince = RunLog.seconds();
            boolean offNow = pastNow && RunLog.seconds() - offFieldPastSince >= OFF_FIELD_SHOW_SEC;
            if (offNow && !poseOffField) {
                poseOffField = true;
                offFieldStart = RunLog.seconds();
                offFieldWorst = offBy;
                RunLog.event(String.format(Locale.US, "POSE OFF THE FIELD: pose (%.1f, %.1f, %.1f deg) puts the centre %.1f in past where the robot can be (limit +-%.1f): corner square (X) or wall snap (Y)",
                        pose.position.x, pose.position.y, pose.heading.toDegrees(), offBy + OFF_FIELD_MARGIN_IN, offLimit - OFF_FIELD_MARGIN_IN));
            } else if (offNow) {
                offFieldWorst = Math.max(offFieldWorst, offBy);
            } else if (poseOffField && !pastNow) {
                poseOffField = false;
                RunLog.event(String.format(Locale.US, "POSE OFF THE FIELD over after %.1f s (worst %.1f in past the limit): pose (%.1f, %.1f, %.1f deg)",
                        RunLog.seconds() - offFieldStart, offFieldWorst, pose.position.x, pose.position.y, pose.heading.toDegrees()));
            }

            if (!TELEMETRY_VERBOSE) {
                CompetitionScreen.State screen = new CompetitionScreen.State();
                screen.poseOffField = poseOffField;
                screen.blue = blue;
                screen.x = pose.position.x;
                screen.y = pose.position.y;
                screen.headingDeg = pose.heading.toDegrees();
                screen.aimRearDeg = cellNudgeDeg[(blue ? HiveTarget.BLUE_REAR : HiveTarget.RED_REAR).ordinal()];   // the operator's remembered aim of each of the alliance's cells (2026-11-17, user)
                screen.aimAudienceDeg = cellNudgeDeg[(blue ? HiveTarget.BLUE_AUDIENCE : HiveTarget.RED_AUDIENCE).ordinal()];
                if (backupMode) screen.alert(CompetitionScreen.RED, "BACKUP MODE");
                else if (pinpointBad) screen.alert(CompetitionScreen.RED, "PINPOINT FAULT");
                String driveWarning = drive.getHealthWarning();   // a wheel drawing far less current than the others (DriveHealth)
                if (!driveWarning.isEmpty()) screen.alert(CompetitionScreen.RED, driveWarning);
                String headingText = headingGuard.screenText();   // 2026-12-12: HEADING JUMP (snap) or HEADING FIXED (adopted from the hub)
                if (!headingText.isEmpty()) screen.alert(headingText.startsWith("HEADING FIXED") ? CompetitionScreen.CYAN : CompetitionScreen.YELLOW, headingText);
                if (backupHeld && !backupMode) screen.alert(CompetitionScreen.YELLOW, String.format(Locale.US, "BACKUP IN %.1f s", Math.max(0.0, BACKUP_HOLD_SEC - backupHold.seconds())));
                if (reseedDown && !reseeded) screen.alert(CompetitionScreen.YELLOW, String.format(Locale.US, "RESEED IN %.1f s", Math.max(0.0, RESEED_HOLD_SEC - reseedHold.seconds())));
                if (hiveDash.status().startsWith("REFUSED")) screen.alert(CompetitionScreen.YELLOW, "DASH REFUSED");   // replaces the old rumble: the dash did not start (the reason is in the log and the verbose screen)
                if (parkDash.status().startsWith("REFUSED")) screen.alert(CompetitionScreen.YELLOW, "PARK DASH REFUSED");
                CompetitionScreen.fromMechanisms(screen, mechanisms, backupMode, BACKUP_LAUNCH_DISTANCE_IN);
                if (driveHeld) screen.alert(CompetitionScreen.CYAN, "DRIVE HELD");
                if (mechanisms.isEntryFull()) screen.alert(CompetitionScreen.CYAN, mechanisms.fullStatusText());
                // the grid's no-shot zones (the launch is refused there, BLOCK_LAUNCH_IN_NO_SHOT): the very large NO SHOT line; the grid's answer is looked up every loop by Mechanisms.update anyway
                screen.noShot = inNoShotZone(mechanisms, backupMode, pinpointBad);
                HiveTarget dashCell = hiveDash.cell();
                if (dashCell != null) {
                    String dashName = dashCell.name().endsWith("REAR") ? "REAR" : "AUDIENCE";
                    HiveDash.State ds = hiveDash.state();
                    screen.activity = ds == HiveDash.State.DRIVING ? "DASH: " + dashName : ds == HiveDash.State.ARRIVED ? "DASH: AIMING" : "DASH: LAUNCHING";
                } else if (parkDash.state() != ParkDash.State.IDLE) {
                    screen.activity = parkDash.state() == ParkDash.State.PARKED ? "PARKED" : "PARK DASH";
                } else if (launchWaiting) {   // before LAUNCHING: a held launch is queued in the mechanisms while the lock aligns
                    screen.activity = "WAITING FOR AIM";
                    screen.activityColor = CompetitionScreen.YELLOW;
                } else if (mechanisms.isLaunchBusy()) {
                    screen.activity = "LAUNCHING";
                } else if (mechanisms.isRejectActive()) {
                    screen.activity = "REJECTING";
                    screen.activityColor = CompetitionScreen.YELLOW;
                } else if (lockOn) {
                    screen.activity = targetLock.isAligned() ? "LOCK ALIGNED" : "LOCKING";
                    screen.activityColor = targetLock.isAligned() ? CompetitionScreen.GREEN : CompetitionScreen.CYAN;
                }
                CompetitionScreen.render(telemetry, screen);
            } else {
            if (backupHeld && !backupMode) telemetry.addData("Backup mode", "keep holding LB + X... %.1f s", BACKUP_HOLD_SEC - backupHold.seconds());
            if (!snapText.isEmpty() && snapShown.seconds() < 5.0) telemetry.addLine(">>> " + snapText);
            else if (snapDown && !snapDone && WALL_SNAP_HOLD_SEC > 0.0) telemetry.addLine(String.format(Locale.US, ">>> WALL SNAP in %.1f s (keep holding Y)", Math.max(0.0, WALL_SNAP_HOLD_SEC - snapHold.seconds())));
            else if (cornerDown && !cornerDone && CORNER_SQUARE_HOLD_SEC > 0.0) telemetry.addLine(String.format(Locale.US, ">>> CORNER SQUARE in %.1f s (keep holding X)", Math.max(0.0, CORNER_SQUARE_HOLD_SEC - cornerHold.seconds())));
            if (backupMode) telemetry.addLine(String.format(Locale.US, "*** BACKUP MODE: no pose or heading. Robot-oriented drive, launch speed fixed for %.0f in (drive to that spot), no target lock. Service the robot. ***", BACKUP_LAUNCH_DISTANCE_IN));
            else if (pinpointBad) telemetry.addLine("*** PINPOINT FAULT (backup mode in a moment if it stays) ***");
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Pose x / y (in), heading (deg)", "%.1f / %.1f / %.1f",
                    pose.position.x, pose.position.y, pose.heading.toDegrees());
            if (reseedDown && !reseeded) {
                telemetry.addData("Reseed pose", "keep holding LB + RT... %.1f s", RESEED_HOLD_SEC - reseedHold.seconds());
            }
            telemetry.addData("Drive", backupMode ? "ROBOT-ORIENTED (backup mode)" : fieldOriented ? "field-oriented" : "robot-oriented");
            if (launchWaiting) telemetry.addData("Launch", "QUEUED: waiting for the lock to be ALIGNED (%.1f s left)", Math.max(0.0, LAUNCH_ALIGN_WAIT_SEC - launchAlignClock.seconds()));
            telemetry.addData("Target lock (driver right bumper, held)", lockOn
                    ? String.format(Locale.US, "ON -> %s, bearing %.1f deg, error %+.1f deg%s", mechanisms.getOpenCell(), targetLock.bearingDeg(),
                            targetLock.errorDeg(), targetLock.isAligned() ? "   ALIGNED" : "")
                    : "off");
            telemetry.addData("Remembered aim (operator D-pad left / right)", "blue rear %+.1f, blue audience %+.1f, red rear %+.1f, red audience %+.1f deg   | speed trim %+.0f ticks/s (D-pad up / down)",
                    cellNudgeDeg[HiveTarget.BLUE_REAR.ordinal()], cellNudgeDeg[HiveTarget.BLUE_AUDIENCE.ordinal()], cellNudgeDeg[HiveTarget.RED_REAR.ordinal()],
                    cellNudgeDeg[HiveTarget.RED_AUDIENCE.ordinal()], mechanisms.getSpeedTrim());
            telemetry.addData("Launch speed and aim", mechanisms.isGridOn() ? "2-D launch grid (the 1-D launch map and the formula aim where the grid has no data)" : "1-D launch map and the formula aim");
            telemetry.addData("CS5 FULL mode", mechanisms.isEntryFullActionsOn() ? "FULL AUTO" : "COUNT ONLY");   // the mode in use (set at Start, and the Mechanisms master switch), as on the match screen; not the FULL_AUTO static, which the Dashboard can change after Start
            telemetry.addData("Hive Dash (driver D-pad left / right, held)", hiveDash.status());
            telemetry.addData("Park Dash (driver D-pad up / down, held)", parkDash.status());
            telemetry.addData("Hold position (from the launch request to the end of the salvo)", hold.status());
            mechanisms.log(telemetry);
            telemetry.addLine("GP1: stick drive, hold LT precision, hold RB target lock, A launch, Y = WALL SNAP (a face squared on a wall), hold D-pad left / right = HIVE DASH (drive to a cell's launch spot and launch), hold D-pad up / down = PARK DASH (drive to the left / right park corner), hold LB + RT = reseed pose, hold LB + X 1 s = BACKUP MODE (no way back)");
            telemetry.addLine((MANUAL_LOAD_CONTROL ? "GP2: intake always IN (feed wheel with it), " : "GP2: intake automatic (IN, stops when full), ") + "hold LT = force out, hold LB + RB reject, hold LB + B eject (one full nectar sweep), X deploy, Y stow, D-pad = report the last salvo (left / right = aim, down = low, up = high = speed trim; hold LB to clear), hold LB + Y pusher calibration sweep");
            telemetry.addLine("BACKUP MODE (no way back): GP1 hold LB + X for 1 s, or a Pinpoint fault");
            }
            long profiledTelemetry = LoopProfiler.start();
            telemetry.update();
            LoopProfiler.stop("telemetry", profiledTelemetry);   // the Driver Station and the Dashboard
        }
        drive.stop();
        drive.logPoseHealthEnd();
        headingGuard.logSummary();
        pp2Watch.logSummary();
        mechanisms.stopAll();   // the intake, the flywheel and the pusher off, written at once; no update() after it (with the always-IN intake an update wrote the intake IN again)
        RunLog.event("STOPPED by the driver station");
    }
}
