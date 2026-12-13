package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Clock;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.PoseStorage;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;
import org.firstinspires.ftc.teamcode.util.RunLog;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.InstantAction;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Coordinates the four mechanisms and enforces the cross-actuator rules confirmed in specs/mechanisms.md:
 *
 *   1. REMOVED 2026-10-31: the intake is no longer gated on the pusher's position. (The pusher can rest a few degrees
 *      past HOLD after a salvo, and gating the intake and the next salvo on "within 8 deg of HOLD" locked both out.)
 *   2. NO LONGER SO: deploying or stowing the ramp does not switch the intake (requestDeploy and requestStow only move the ramp; the autos command the intake themselves, the TeleOp's is always IN).
 *   3. The flywheel must be ready (first ball only) before a salvo. Launch is queued: it spins up if needed and
 *      launches the moment the flywheel is ready and the pusher has stopped (wherever it rests: a salvo is a full
 *      turn from the nearest HOLD), with a timeout.
 *   4. A reject is a pusher reverse plus an intake outtake for the whole reject move.
 *   5. A stow requested under a flower is remembered and happens once the pose shows the robot is clear.
 *   6. With the element counter (CS1 to CS4), the intake stops by itself when the robot is full (AUTO_STOP_INTAKE_AT_FULL; full is the one rule of FULL_BY_FIT since 2026-12-07, four elements before) and
 *      the intake request is cleared. Not in the competition TeleOp, whose intake is always IN (setIntakeAlwaysOn): there only the load keeper stops it. Opponent nectar in the robot only
 *      raises a warning (reject is still the operator's call).
 *   Also: the flywheel stops by itself shortly after a salvo ends (unless setAutoStopAfterSalvo(false), which the
 *   competition TeleOp uses to keep the flywheel running the whole time).
 *
 * Since this list was written the coordinator has also taken on the pusher lock and the launch-ready position, the nectar mode and the mixed salvo (MixedSalvo), the load keeper and the load tracker,
 * the flywheel jam release, the feed wheel, the beam break and CS5 (off since 2026-12-06). Each has its comment at its settings below; specs/mechanisms.md and specs/load.md describe them.
 *
 * Any mechanism the robot does not have yet (no matching hardware-config entry) is null and skipped, so this
 * works on a partially built chassis. Call {@link #update(Pose2d)} once per loop; autos pass it to
 * Actions.runBlocking as the per-loop callback.
 *
 * Naming: the pusher (hardware name "gate") and the ramp (hardware names "depolLeft" and "depolRight"); the hub
 * configuration names were kept.
 *
 * Hardware config names: motors "intake", "fly_motor_enc", "gate"; servos "depolLeft", "depolRight"; and, when present, the flywheel position servo (FlywheelPosition.SERVO_NAME),
 * the feed wheel (FeedWheel.DEVICE_NAME), the color sensors CS1 to CS5 and the beam break (BeamBreak.DEVICE_NAME).
 */
@Config
public class Mechanisms {

    public static double LAUNCH_TIMEOUT_SEC = 3.0;
    /**
     * Nectar mode (2026-12-05, user): the load decides the flywheel position and speed, from the element counter, with no operator input. While the robot is idle (no launch queued, no salvo running) the load counts as
     * NECTAR when any sensor reads nectar of either colour (a mixed load counts as nectar), else POLLEN; a launch request keeps whatever was decided, and a salvo keeps it to the end. Nectar moves the flywheel to
     * FlywheelPosition.NECTAR_POSITION and adds NECTAR_SPEED_DELTA to the launch speed. Off: the pollen position and the pollen speed always (the behaviour before). Not used by the tuning opmodes (they set the speed or the
     * map switch themselves).
     */
    public static boolean NECTAR_MODE = true;
    /**
     * MIXED SALVO (2026-12-05; in the TeleOp from the 20:13 run that evening, hub clock): a load that the track sensors CS1 to CS4 read as BOTH pollen and nectar, steady for MIXED_STEADY_SEC, is launched by {@link MixedSalvo}: the arm stops where the type changes, and the flywheel
     * position servo and the speed (pollen, or pollen + NECTAR_SPEED_DELTA) follow each element's type. Before this a mixed load was launched in one sweep at the nectar position and speed, which put the pollen in it at the wrong position. Any other load, and any
     * mixed load the salvo refuses to start, is launched as before. Only an opmode that calls {@link #setMixedSalvoAllowed} (the competition TeleOp) gets it; the autos and the tuners do not. Needs NECTAR_MODE, the launch map or grid, and the position servo.
     */
    public static boolean MIXED_SALVO_ENABLED = true;
    /**
     * SEEDED BAND IN THE TELEOP (2026-12-06; ran once, in the TeleOp of 2026-12-06 01:00, hub clock): an opmode that calls {@link #setSeededBandAllowed} (the competition TeleOp) runs the flywheel in the SEEDED BAND control law
     * ({@link Flywheel}: a power from the target and the battery, a trim that learns, a boost while an element leaves) instead of bang-bang. The element boost windows and the per-element speed log
     * ({@link ElementTracker}) run for every salvo then: in a mixed salvo MixedSalvo drives them, in a one-sweep salvo of one type this class does. False: bang-bang as before. The autos and the tuners
     * never call the setter, so they keep their own law (a tuner may select one itself).
     */
    public static boolean SEEDED_BAND_IN_TELEOP = true;
    /** The track sensors' load string must read the same this long before it counts (CS2 and CS3 flicker). */
    public static double MIXED_STEADY_SEC = 0.25;
    /**
     * CURRENT EVERY LOOP IN A SALVO (2026-12-08, user; built, not run): while a salvo (one sweep, mixed, eject) or a reject runs, the pusher and the flywheel read their motor current on every loop instead of every
     * 250 ms, so pusher_amps and fly_amps show the load of each element (the PC exit check, tools/logs/exit_check.py). Two more blocking hub calls a loop, on the Expansion Hub, for the 1.5 to 4 s of a salvo:
     * the LOOP PROFILE's mech.pusher and mech.flywheel sections show the cost. False: the old refresh.
     */
    public static boolean CURRENT_EVERY_LOOP_IN_SALVO = true;
    /**
     * The LAUNCH GATE (2026-12-05, TeleOp with the load tracker): a launch request does not fix the load at once. It waits until the tracker's count has settled and every element is firm (LoadTracker.isFirm),
     * at most LAUNCH_GATE_MAX_SEC, and only then decides the load type, the servo, the speed and a mixed salvo. The 20:48 run launched 0.1 to 0.6 s after elements arrived and sent a nectar at the pollen position (two jams)
     * and two mixed loads as all nectar (undecided elements count as nectar). SAFE FALLBACK: when the load is not a mixed salvo (count not settled at the end of the wait, a refusal), the one sweep uses the NECTAR position and speed
     * if any nectar was seen (tracker or sensors): pollen at the nectar position only misses, nectar at the pollen position jams the flywheel.
     */
    public static boolean LAUNCH_GATE_ENABLED = true;
    /**
     * POLLEN-ONLY FAST LAUNCH (2026-12-09, user; built, NOT run): when the {@link PollenOnlyFlag} says ALL-POLLEN at the driver's launch (or while the launch gate waits), the launch gate and the tracker's
     * count are skipped: the load is launched at once in one sweep at the pollen position and speed (the count does not matter for a one-kind sweep). Any other answer of the flag goes the usual way.
     * The TeleOp only (the gate's opmodes: the load keeper allowed). Before, 71 of 191 all-pollen salvos of 2026-12-08 waited more than 0.3 s from the press to the start (the 90th percentile 1.1 s),
     * mostly the gate settling three against four after the pre-ready move. false: the gate as before; the flag is still worked out and logged (POLLEN FLAG lines, the summary's flag field).
     */
    public static boolean POLLEN_ONLY_FAST = true;
    /**
     * EMPTY PRESS GUARD (2026-12-10, user; built, NOT run): a launch press within EMPTY_PRESS_WINDOW_SEC of a completed salvo is IGNORED when the track is surely empty:
     * the salvo finished cleanly, the beam break saw nothing enter since that salvo STARTED, and no track sensor has read an element (pollen or not, clear of the arm,
     * above the pollen-only flag's faint floor) since it ended. At Novi 100 of 217 salvos started within 1 s of the last one ending, most of them empty, and held the
     * drive (about 4.6 s a match of wanted driving). Only where the opmode allows it (setEmptyPressGuardAllowed: the competition TeleOp; the autos always launch).
     * Without a beam break reading, or with any doubt, the press counts as before. A press after the window always counts (a real leftover needs one later press).
     */
    public static boolean EMPTY_PRESS_GUARD = true;
    public static double EMPTY_PRESS_WINDOW_SEC = 1.0;
    /**
     * FAST APPROACH (2026-12-09, user; built, NOT run): a pollen-only fast launch (POLLEN_ONLY_FAST) starts its sweep with the arm at Pusher.APPROACH_BOOST_POWER up to four pollen's launch-ready
     * angle (MixedSalvo.launchReadyDeg of PPPP, 85 deg): no all-pollen load reaches further back, so the count is not needed. The hand-back to the sweep power is predicted from the pusher model
     * (Pusher.startSalvoFastApproach); the sweep itself is unchanged. Saves about 0.06 to 0.15 s to the first exit when the arm starts at the HOLD (nothing from the pre-ready angle). false: the plain sweep.
     */
    public static boolean POLLEN_FAST_APPROACH = true;
    /**
     * AIM-WAIT APPROACH (2026-12-09, user; built, NOT run): while a held launch (the driver pressed A before the lock was ALIGNED) waits for the aim, an all-pollen load on a
     * full track (the intake is stopped, so nothing can arrive behind the arm) sends the arm forward from the HOLD to four pollen's launch-ready angle (85 deg) the way the
     * fast approach does (Pusher.startApproachOnly). ALIGNED while it still moves: the move becomes the salvo without a stop (Pusher.continueApproachAsSalvo); after it has
     * stopped there: the salvo starts from 85 as from the old pre-ready angle. A dropped launch sends the arm back to the HOLD; a load fixed again as mixed or nectar sends it
     * back before its own start. Why: with the pre-ready move off (PRE_READY_ENABLED false) a full pollen load starts at the HOLD, and its sweep took about 0.15 s longer
     * than one from 85 (TeleOp 2026-12-09 19:01); 4 of that run's 6 presses came before ALIGNED, 0.18 to 0.56 s ahead. false: the arm stays at the HOLD until the start.
     */
    public static boolean AIM_WAIT_APPROACH = true;
    /**
     * The LOAD TYPE (the flywheel position servo and the speed delta) changes only when the load is CONFIDENT (2026-12-05, user): the tracker is firm and has an element, and the track is full (the width stop, or ElementCounter.CAPACITY elements)
     * or an aim lock is held (the driver's target lock, a Hive Dash). Before, it followed every flicker (113 servo moves in the 20:48 run). A launch request still fixes it at the gate.
     */
    public static boolean LOAD_TYPE_CONFIDENT_ONLY = true;
    /**
     * PRE-READY (2026-12-05, user): when the load is confident and the track is full, the arm goes to the load's launch-ready angle by itself (MixedSalvo.launchReadyDeg, at most 141 deg) instead of
     * at the launch request. It goes back to the HOLD PRE_READY_RELEASE_SEC after that is no longer true (the load gone), unless a launch or another job takes the arm. TeleOp with the load keeper only.
     * PRE_READY_ON_AIM_LOCK (false from 2026-12-07, user: "build only when full"): true brings back the move for an aim lock held with a firm part load. It is off because the intake runs on during an aim lock,
     * and an element that arrives while the arm is forward ends up BEHIND the arm (it missed the salvo and went alone with the next: 2026-12-05 22:00, launches 4/5 and 11/12). On a full track the intake is stopped,
     * so nothing can arrive. A mixed part load makes the launch-ready move after the request instead (READY_MOVE_ENABLED, about 1 s).
     * OFF since 2026-12-09 (user): the arm stays at the HOLD on a full track. In the TeleOp of 2026-12-09 19:01 two of three full four-pollen salvos were asked
     * during the pre-ready move (about 1.1 s, with 0.3 s of settling at 85 deg) and started 0.81 and 0.84 s after A, against 0.19 s for one from the HOLD with the
     * fast approach (its sweep about 0.15 s longer). A full pollen load now launches from the HOLD with the fast approach; a mixed load makes its launch-ready
     * move after the request (READY_MOVE_ENABLED), while the start is held for the aim when A comes before ALIGNED. The arm staying still also keeps the track
     * readings still (arm moves took answers back). True brings the move back, with the full hold and the carried load.
     */
    public static boolean PRE_READY_ENABLED = false;
    public static boolean PRE_READY_ON_AIM_LOCK = false;
    public static double PRE_READY_TOL_DEG = 4.0;
    public static double PRE_READY_RELEASE_SEC = 0.6;
    /** After a flywheel jam is freed (FLY_JAM_*), the elements the salvo did not launch are ejected by an automatic eject (requestEject). The operator's launch, if one is queued, goes instead.
     *  Ran twice in the TeleOp of 2026-12-05 21:29 (hub clock), after a jam freed at the first try: the eject's sweep ran to its end with 2 and 3 elements held. */
    public static boolean FLY_JAM_AUTO_EJECT = true;
    /**
     * The EJECT (gamepad 2 LB + A, requestEject) is never held back by the flywheel: with the flywheel lost, in open loop or given up on a jam it goes at once, and otherwise it waits for the band at most
     * EJECT_SPINUP_MAX_SEC and then goes at whatever speed there is. Its own timeout is EJECT_TIMEOUT_SEC (a flywheel jam release in progress delays it).
     */
    public static double EJECT_SPINUP_MAX_SEC = 1.5;
    public static double EJECT_TIMEOUT_SEC = 6.0;
    public static double LAUNCH_GATE_MAX_SEC = 0.8;
    /** The gate's wait only runs while the tracker is NOT frozen by an arm move (a stale tracker is no answer); this is the most it waits in all. */
    public static double LAUNCH_GATE_HARD_SEC = 2.5;
    /**
     * FLYWHEEL JAM RECOVERY (2026-12-05, TeamCode TeleOp only): a flywheel that is driven at full power and reads under FLY_JAM_SPEED for FLY_JAM_DETECT_SEC, just after it was at speed (an element wedged in the wheel; the
     * 20:48 run lost 4 launches and ended in a false ENCODER LOST), stops the salvo (the arm stays where it is), and frees the wheel with Flywheel.startJamRelease (coast, then reverse). If the speed has not come back
     * FLY_JAM_VERIFY_SEC after the release, one more try with a longer and stronger reverse; then it gives up with a notice (the operator's reject, LB + B).
     */
    public static boolean FLY_JAM_RECOVERY_ENABLED = true;
    /**
     * The FEED WHEEL STOPS WHILE THE TRACK IS FULL (2026-12-07, user; built, NOT run): a full stack of four was squeezed forward by the wheel, which drove the first element partway up the feed ramp until it touched the
     * flywheel and was launched by itself (TeleOp 2026-12-07 22:36 and 23:5x; the detection also read 4 as 3 as the element moved). Full is the one rule (isFullNow, FULL_BY_FIT) or the load keeper's width stop; the wheel
     * runs again FEED_WHEEL_FULL_RELEASE_SEC after the track stopped being full (a launch emptying it, a reject). The wheel still runs backward while the intake runs OUT. False: it runs as before.
     * Since 2026-12-08 (user; built, NOT run) "stops" means a gentle push toward the hold at FeedWheel.FULL_POWER 0.25 (0 = stand still): standing still left one element at CS1 behind a four-pollen sweep (10 of 41 and
     * 9 of 16 such salvos in the 2026-12-08 tuner runs).
     */
    public static boolean FEED_WHEEL_STOPS_WHEN_FULL = true;
    public static double FEED_WHEEL_FULL_RELEASE_SEC = 1.0;
    /**
     * (2026-12-08, user; built, NOT run) Once the track is full the wheel stays gentle until the load actually leaves: a salvo (or a mixed salvo) runs, a reject, the operator's outtake or a load keeper's clear,
     * or the track reads empty for FEED_WHEEL_FULL_RELEASE_SEC. Why: in the 01:34 TeleOp of 2026-12-08 the arm's ready move on a full track (to about 84 deg) made CS1 read empty, "full" ended, and one second later
     * the wheel ran at full power again and squeezed the stack (8 times in 150 s). False: released after FEED_WHEEL_FULL_RELEASE_SEC of not full, as before.
     */
    public static boolean FEED_WHEEL_FULL_UNTIL_LAUNCH = true;
    /**
     * (2026-12-08 late, user: "run the feed wheel at the slow speed only when we are moving the pusher to the ready position ... this way we would be stopped most of the time and only move when we need to,
     * when full"; built, NOT run) On a FULL track (the hold above: FEED_WHEEL_STOPS_WHEN_FULL with the FEED_WHEEL_FULL_UNTIL_LAUNCH latch) the wheel STANDS STILL, and runs at FeedWheel.FULL_POWER (slow) only
     * while the arm moves FORWARD to a ready position (the pre-ready move, or a launch's ready move). Not full: the normal speed. The latch ends when a salvo starts, so the wheel runs at its normal speed through
     * the sweep (standing still into the sweep, for up to 1.0 s after "full" ended, is what left a pollen at CS1 behind four-pollen sweeps on 2026-12-08 00:30 and 01:11). False: slow for the whole full hold.
     */
    public static boolean FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE = true;
    /**
     * (2026-12-08 late, user: the wheel did not turn while the intake ran; built, NOT run) The full-track hold of the wheel also ends when the intake runs IN on a track that is not full: the intake and the
     * wheel follow the same "full". In the TeleOp of 2026-12-08 02:01 the intake ran again 8 times while the latch still held the wheel still (three pollen held, no launch). False: as before.
     */
    public static boolean FEED_WHEEL_RUNS_WITH_INTAKE = true;
    /**
     * THE FIFTH ELEMENT (2026-12-07, user; built, NOT run): with the track full, an element that blocks the beam break is a fifth one the robot would carry or jam with. The intake runs OUT until the beam has been clear
     * BEAM_FIFTH_CLEAR_SEC (at least BEAM_FIFTH_MIN_OUT_SEC, at most BEAM_FIFTH_MAX_OUT_SEC), and the feed wheel STANDS STILL the whole time (it would pull the load out with it). Only in the TeleOp (the load keeper's opmode), with the
     * track full for BEAM_FIFTH_SETTLE_SEC already (so the fourth element passing the beam as the track fills is not taken for a fifth), no salvo, launch, reject or clear running, and not while the operator holds the
     * intake IN. A block counts when the beam thread's merged count rises (a pass of 30 to 45 ms) or the beam stays blocked BEAM_FIFTH_BLOCK_MS. BEAM_FIFTH_OUTTAKE_ENABLED false: nothing of this.
     */
    public static boolean BEAM_FIFTH_OUTTAKE_ENABLED = true;
    public static double BEAM_FIFTH_SETTLE_SEC = 0.6;
    public static double BEAM_FIFTH_BLOCK_MS = 150.0;
    public static double BEAM_FIFTH_MIN_OUT_SEC = 0.5;
    public static double BEAM_FIFTH_CLEAR_SEC = 0.25;
    public static double BEAM_FIFTH_MAX_OUT_SEC = 1.5;
    public static double BEAM_FIFTH_COOLDOWN_SEC = 0.5;
    /**
     * THE DRIVER'S COUNT (2026-12-07, user; built, NOT run): the number on the competition screen is the length of the load the tracker holds (its P/N/u letters), not the raw CS1 to CS4 sensor count that read 4
     * elements as 1 to 3 in the TeleOp of 2026-12-07 22:52. It is firm while the tracker is steady and firm; "~" and yellow while the tracker is frozen by a salvo, a reject or longer than DRIVER_COUNT_STALE_SEC, or
     * is still settling. Without the tracker the sensor letters are shown as "~".
     */
    public static double DRIVER_COUNT_STALE_SEC = 4.0;
    public static double FLY_JAM_SPEED = 150.0;
    public static double FLY_JAM_DETECT_SEC = 0.30;
    /**
     * A jam also needs this motor current, amps (0 = no current condition, as before 2026-12-07). A wheel that is really stopped at full power draws the stall current; a wheel that still spins while its
     * ENCODER has stopped reading (the same speed reading of 0) draws little, and reversing it is wrong: that case is left to the flywheel's own encoder-lost test (Flywheel.LOST_DETECT_SEC). From the four
     * jams in the logs of 2026-12-05 (21:29 and 21:57): 9.0 to 10.3 A once stopped (6.8 to 7.8 while still slowing down); at full power above 800 ticks/s the highest reading in those runs was 6.9 A and at
     * 1400 ticks/s 4.6 A. Code review 2026-12-07, not run on the robot.
     */
    public static double FLY_JAM_MIN_AMPS = 6.0;
    public static double FLY_JAM_UP_SPEED = 800.0;
    public static double FLY_JAM_UP_WINDOW_SEC = 2.5;
    /**
     * The release of 2026-12-07 (built, NOT run), from the TeleOp of 22:36 whose jam was not cleared: the arm stayed pressed against the load at 250 deg past the HOLD while the wheel was reversed at -0.35 for 0.5 s and
     * then -0.56 for 0.8 s, and the wheel stayed locked (3.5 to 5.6 A, a stall is 9 to 10 A). So: the arm backs FLY_JAM_ARM_BACKOFF_DEG away first (0 = it stays), the wheel coasts FLY_JAM_COAST_SEC while it does,
     * and the reverse is stronger (-0.6, then 1.6 times that, limited to -1). Not cleared: the wheel is held OFF (Flywheel.setJamHold) instead of being driven again into the element and then into ENCODER LOST.
     */
    public static double FLY_JAM_REVERSE_POWER = -0.60;
    public static double FLY_JAM_REVERSE_SEC = 0.7;
    public static double FLY_JAM_ARM_BACKOFF_DEG = 40.0;
    /** The arm is only backed off when it is at least this many degrees past the HOLD (an arm at the hold has nothing pressing). */
    public static double FLY_JAM_ARM_BACKOFF_MIN_DEG = 20.0;
    public static double FLY_JAM_COAST_SEC = 0.8;
    /** How long after a release the speed must be back to half the setpoint. 2.5 s since 2026-12-07 (0.9 before): in the 22:52 run the wheel was freed by the first reverse but was still at 480 to 660 ticks/s 0.9 s after (it spins up from a negative speed), so two tries and "not cleared" were declared on a free wheel; the next launch at 78 s reached the speed. */
    public static double FLY_JAM_VERIFY_SEC = 2.5;
    public static int FLY_JAM_MAX_TRIES = 2;
    /**
     * NO REVERSE (2026-12-08 late, user: "we do not need to spin the flywheel backwards, just moving to the nectar position and backing up the pusher is enough ... we do not waste time spinning down and then
     * back up the flywheel"; built, NOT run): the first try of a jam release moves the flywheel position servo to NECTAR (the wider gap) and backs the arm off FLY_JAM_ARM_BACKOFF_DEG, and the wheel stays driven
     * at its speed: no coast, no reverse. Cleared when the speed is back to half the setpoint within FLY_JAM_NO_REVERSE_VERIFY_SEC; the servo stays at NECTAR until then (and the automatic eject, at NECTAR,
     * follows). Not cleared: the second try is the reverse release as before (coast, then reverse at 1.6 times FLY_JAM_REVERSE_POWER). The jam at 184 s in the TeleOp of 2026-12-08 02:13 took 2.6 s from the jam to
     * cleared with the reverse (the wheel came back from -360 ticks/s). False: the reverse release as the first try, as before.
     */
    public static boolean FLY_JAM_NO_REVERSE = true;
    public static double FLY_JAM_NO_REVERSE_VERIFY_SEC = 1.5;
    /**
     * LAUNCH-READY MOVE for a mixed load (2026-12-05, ported from the Mixed Salvo Test; in the TeleOp builds from the 21:29 run that evening, hub clock; the log has no line of its own for the move): while the launch waits for the flywheel, the arm goes forward to MixedSalvo.launchReadyDeg of the load (the first element's
     * predicted exit less READY_MARGIN_DEG 70 (30 until 2026-12-07), at most Pusher.LAUNCH_READY_DEG, never backward) so the salvo starts with the first element nearly at the flywheel. Only for a mixed load; every other salvo starts from the HOLD as before.
     */
    public static boolean READY_MOVE_ENABLED = true;
    /**
     * READY RECHECK (user, 2026-12-13, after Q57; built, NOT run; the competition TeleOp only, setReadyRecheckAllowed): once the arm has settled at the launch-ready angle of a mixed load fixed at the press
     * (not an assumed load), the track is read again until it reads the same letters RECHECK_STEADY_LOOPS loops in a row (at most RECHECK_MAX_SEC). At the HOLD rest (-25 deg) CS4 sees the arm, so an element
     * under it is not counted (Q57 salvo 10: PPNN planned as PNN, the 2nd pollen went at the nectar settings). MORE elements, all definite (P/N) and still mixed: the salvo is re-planned from the new reading.
     * Anything else (same count, fewer, a ? or an arm letter, one kind only, or no steady reading in time): the plan stays, logged.
     */
    public static boolean RECHECK_AFTER_READY = true;
    public static int RECHECK_STEADY_LOOPS = 3;
    public static double RECHECK_MAX_SEC = 0.3;
    /**
     * FIRM HOLD MOVE (2026-12-05, ported from the Mixed Salvo Test): after a mixed salvo that finished (not one that stalled) the arm goes back to the nearest HOLD, and again, up to FIRM_HOLD_TRIES times, until it rests within FIRM_HOLD_TOL_DEG of it;
     * the pusher check waits for that. After a pusher check that left the arm more than the tolerance off the HOLD with the track empty (the check's own return rests 5 to 21 deg past it, 18:31 run) the same move is made. TeleOp only (setLoadKeeperAllowed).
     * FIRM_HOLD_AFTER_EVERY_SALVO also does it after an ordinary one-sweep salvo.
     */
    public static boolean FIRM_HOLD_ENABLED = true;
    public static boolean FIRM_HOLD_AFTER_CHECK = true;
    public static boolean FIRM_HOLD_AFTER_EVERY_SALVO = false;
    public static double FIRM_HOLD_TOL_DEG = 2.0;   // 2.0 from 2026-12-05 (user): the 20:48 run retried 5 of 43 at 1.5, tighter than the pusher's own HOLD deadband (2.0)
    public static int FIRM_HOLD_TRIES = 3;
    /** Ticks/s added to the launch speed (map or grid, and the operator's trim) for a NECTAR load. 100 from the Launch Grid Tuner run of 2026-12-05 (14:29): spots 1 to 6 gave +60, +120, +100, +100, +100, +100 over pollen (3, 7, 2, 2, 3, 2 nectar salvos), so one flat value; a per-spot table only if later spots disagree. */
    public static double NECTAR_SPEED_DELTA = 100.0;
    /**
     * NECTAR DELTA BY DISTANCE (2026-12-09 late, user: "we need the distance based nectar in teleOp"; built, not run): where the opmode allows it (setNectarDeltaByDistance; the competition TeleOp), a nectar
     * load (and the nectar elements of a mixed salvo) adds NECTAR_DELTA_A + NECTAR_DELTA_PER_IN x the distance to the cell instead of the flat NECTAR_SPEED_DELTA. The fit of the Launch Grid Tuner's nectar
     * results of 2026-12-09 23:08 (rear, 10 spots, rms 10 ticks/s, spot 203 by the wall at +180 left out), the same as LaunchGridTuner's start; the audience run of 23:38 scored at it untrimmed at 8 spots.
     * About +80 at 28 in, +100 at 37 in, +120 at 46 in, +140 at 55 in, +160 at 64 in. Kept between NECTAR_DELTA_MIN and NECTAR_DELTA_MAX.
     */
    public static double NECTAR_DELTA_A = 18.5, NECTAR_DELTA_PER_IN = 2.21, NECTAR_DELTA_MIN = 60.0, NECTAR_DELTA_MAX = 200.0;
    /** True: while a launch is queued or a salvo runs, and for BURST_LOG_AFTER_SEC after it, the log writes a sample row on every loop (see RunLog.setBurst). */
    public static boolean BURST_LOG_SALVOS = true;
    public static double BURST_LOG_AFTER_SEC = 0.6;
    /** While the track reads empty, a COUNTER EMPTY line is logged this often: the four colour shifts from the stored empty baselines (tools/logs/baseline_health.py reads them). 0 turns it off. */
    public static double HEALTH_LOG_SEC = 1.0;
    /**
     * PUSHER LOCK (2026-11-04, changed 2026-11-05): while the opmode REQUESTS it ({@link #setPusherLockWanted}: the TeleOp asks during a target lock or a Hive Dash, never because of a count or
     * FULL, and whatever the count says, even 0) and the arm is at HOLD, move the arm Pusher.LAUNCH_READY_DEG (141; 156 as a first guess on 2026-11-19, moved back 15 deg the same day; 90 until 2026-11-19: right behind the stack at the feed ramp) forward so the pollen cannot roll back out; the element count
     * is frozen and the intake is OFF while locked (it used to run OUT). A launch goes from the lock (400 less the ready angle), a reject unlocks first, and the operator forcing the intake IN (right trigger) unlocks it.
     * When the request has ended for LOCK_RELEASE_DELAY_SEC the arm goes back to HOLD. The autos ask for the same position once per salvo with requestLaunchReady (the TeleOp does not since 2026-11-21: LAUNCH_READY_IN_TELEOP false). The 90 deg
     * lock of the autos' preload (preparePusherForLaunch, Pusher.startLock()) has no callers since 2026-12-07 and is kept in the code. False turns the whole lock off.
     */
    /** The pusher lock master switch. It was off from 2026-11-06 (user: the intake is always IN, so the arm must not lock across the entrance) and is ON again since 2026-11-19 (see the comment on the value). False: no lock. */
    public static boolean PUSHER_LOCK_ENABLED = true;   // TRUE again 2026-11-19 (user): the lock now parks the arm at the LAUNCH-READY position (Pusher.LAUNCH_READY_DEG, 141), right behind the stack at the feed ramp; it ran in the autos at the Novi Qualifier, and the TeleOp does not ask for it since 2026-11-21 (TeleOpCompetition.LAUNCH_READY_IN_TELEOP false)
    /**
     * AUTOS (2026-11-05, user): the flower gather keeps the intake running IN, whatever the count says, from the ram until the flower salvo is done ({@link #forceIntakeIn}), so pollen still
     * coming off the ramp keep coming in while the robot backs off, turns and aims. False: the old behavior (the intake is requested at the ram and the automatic stop at 4 can end it).
     * A robot that takes in more than it can launch holds the rest for the TeleOp (the user decided against an automatic second salvo).
     */
    public static boolean FLOWER_INTAKE_THROUGH_SALVO = true;
    /** How long the lock request must have been over before the arm is sent back to HOLD (so a quick release and re-press does not move the arm twice). */
    public static double LOCK_RELEASE_DELAY_SEC = 0.5;
    public static double FLYWHEEL_STOP_DELAY_SEC = 0.5;
    public static double NOTICE_SEC = 4.0;
    /** Rule 6: stop the intake when the element counter reports a full robot. */
    public static boolean AUTO_STOP_INTAKE_AT_FULL = true;
    /**
     * (2026-11-14, user) THE ACTIONS ON "FULL": the robot is FULL when ENTRY_CAPACITY (4: pollen, the pusher at HOLD) elements have entered, counted by CS5, since the last salvo or reject. The counter on CS1 to
     * CS4 does not work when the track is over-full, so the CS5 entry count is the one acted on. This is the master switch; only an opmode that asks ({@link #setEntryFullActionsAllowed}: TeleOp - Competition) gets them,
     * and only the always-IN intake changes: FULL STOPS the intake (FULL_STOPS_INTAKE), a fifth element under CS5 sends it OUT until the sensor reads empty again (FULL_CLEARS_FIFTH), FULL locks the pusher across
     * the entrance so nothing falls out (FULL_LOCKS_PUSHER), and the TeleOp's auto-launch is armed (TeleOpCompetition.AUTO_LAUNCH_WHEN_FULL). A salvo, a reject, or the counter reading 0 for a while ends FULL.
     */
    public static boolean ENTRY_FULL_ACTIONS = true;
    public static boolean FULL_STOPS_INTAKE = true;
    public static boolean FULL_CLEARS_FIFTH = true;
    public static boolean FULL_LOCKS_PUSHER = false;   // FALSE 2026-11-19 (user): nothing locks the pusher because of a count or FULL; only a target lock or a Hive Dash does (the launch-ready position)
    /**
     * THE FULL SEQUENCE (2026-11-15, user): 0. the intake runs on IN for FULL_IN_HOLD_SEC (the 4th element in first); 1. the intake runs OUT for FULL_PRE_OUT_SEC (a short reverse to clear the entrance); 2. it STOPS, and only then does the pusher move to the lock position (the intake stays
     * stopped while the arm moves); 3. once LOCKED the intake runs OUT (FULL_LOCKED_INTAKE_OUT: the entrance is kept clear while the robot is full; false: it stays stopped and runs OUT only to clear a fifth element
     * under CS5, FULL_CLEARS_FIFTH). If the lock is refused the intake goes back IN after step 1 (a stopped intake with the arm open lets the elements roll out). A salvo, a reject or the operator's right trigger ends it.
     */
    public static double FULL_PRE_OUT_SEC = 0.1;
    /**
     * Before the short OUT the intake keeps running IN for this long after FULL is declared (2026-11-15, user: 0.1 s) so the 4th element, counted at the RISE of its bump (about 50 ms in), is in first: a single element is above
     * the threshold for 80 to 120 ms (median, study and TeleOps), so 60 to 100 ms of its pass is left after the count.
     */
    public static double FULL_IN_HOLD_SEC = 0.1;
    public static boolean FULL_LOCKED_INTAKE_OUT = true;
    /**
     * (2026-11-16) A pusher lock that FAILED (the arm stopped outside the lock position) is tried again at most this many times in all; after that the lock is refused (for FULL: the intake goes
     * back IN, as for any refused lock) until a salvo, a reject or a new lock request. It was tried again on the next loop without a limit, so an arm that could not reach the lock kept
     * pushing at the stack. 0: no limit, as before.
     */
    public static int LOCK_MAX_TRIES = 2;
    /** A FIFTH element is UNDER CS5 when the proximity stays this many counts above the empty level for FIFTH_DWELL_SEC (the empty noise is 0.5, a passing element +8 to +44), or when an entry is counted while FULL. */
    public static double FIFTH_DWELL_COUNTS = 8.0;
    public static double FIFTH_DWELL_SEC = 0.3;
    /** The same two levels when the count is by COLOR (EntryCounter.COUNT_BY_COLOR, 2026-12-03), in counts of the summed green, blue and red over the empty level: the count's own rise and re-arm. */
    public static double FIFTH_DWELL_COLOR = 60.0;
    public static double FIFTH_CLEAR_COLOR = 30.0;
    /** The fifth-element watch is ARMED only after the sensor has read within FIFTH_CLEAR_COUNTS of empty for this long since FULL (an element resting under CS5 after the intake stopped is one of the four, not a fifth: the 15:12 TeleOp pushed held elements out). */
    public static double FIFTH_ARM_EMPTY_SEC = 0.5;
    /** The clearing ends when the proximity has been within FIFTH_CLEAR_COUNTS of the empty level for FIFTH_CLEAR_HOLD_SEC (after at least FIFTH_MIN_OUT_SEC of OUT); it gives up after FIFTH_CLEAR_MAX_SEC and waits FIFTH_RETRY_SEC. */
    public static double FIFTH_CLEAR_COUNTS = 3.0;
    public static double FIFTH_CLEAR_HOLD_SEC = 0.3;
    public static double FIFTH_MIN_OUT_SEC = 0.6;
    public static double FIFTH_CLEAR_MAX_SEC = 3.0;
    public static double FIFTH_RETRY_SEC = 2.0;
    /** Elements the track holds with the pusher at HOLD (pollen only): 4. */
    public static int ENTRY_CAPACITY = 4;
    /**
     * (2026-11-17, user: the CS5 entry count is the count the robot relies on; the counter on CS1 to CS4 undercounts, which is the worse error on this robot; specs/element-counting.md, target T3.)
     * true: "full" for {@link #isFull()} (the autos' jostle ends on it), for the FULL warning, for the intake stop of the non-always-on mode and the number added to the launched total all come
     * from the CS5 entry count ALONE. With CS5 missing or not answering the robot is never full by it (a jostle then ends on its deadline): there is no fall-back to the counter.
     * false: those four use the counter on CS1 to CS4 as before (the switch back if the entry count misbehaves on the robot). The counter still tells the kinds, the opponent's nectar and
     * whether the track reads empty for a pusher check, either way.
     */
    public static boolean COUNT_BY_ENTRIES = false;   // FALSE from 2026-12-06 (user: "drop using CS5 as a way to count since it is so poor"; built, NOT run on the robot). Since the intake rework CS5 misses elements at its new place:
    // in the Launch Grid Tuner runs of 2026-12-05 the color rule reached 4 in 13 of the 115 pollen loads that lit all four track sensors, read 0 in 65 of 74 nectar loads, and in the TeleOps its load order was 1 to 3 short of
    // the launched load in 24 of 24 launches. CS5 is not read at all from the same day (EntryCounter.CS5_PRESENT false, the user: its cs5 columns are empty and there are no CS5 ENTRY or CS5 KIND lines). Full, the driver screen's count, the autos' jostle end and the launched total come from the counter on CS1 to CS4; only the "is anything aboard"
    // gate of the dashes and the auto-launch takes the higher of the two counts (getHeldEstimate), which is the slot count while CS5 is off.
    /** The CS5 held count an AUTO starts with (2026-11-17): the 4 preloaded pollen of rule G304, which CS5 never saw come in. 0 = start empty (practice without a preload). */
    public static int AUTO_PRELOAD_HELD = 4;
    /** CS5 can only say FULL when the counter on CS1 to CS4 also holds at least this many (a check against false peaks while the robot is nearly empty); 0 turns it off; ignored while the counter is not reading. */
    public static int ENTRY_FULL_MIN_COUNTER = 0;
    /** The entry count goes back to 0 when the counter has read 0 for this long, so false peaks never pile up into a phantom FULL. */
    public static double ENTRY_ZERO_RESET_SEC = 0.0;
    /**
     * MASTER SWITCH (OFF 2026-11-19 to 2026-11-21, user, ON again since: CS4 was replaced; the next sentences describe the OFF state): CS4 no longer saw the pusher arm the way the check expects (its empty view reads about 3 cm and the arm barely changes it; the pusher check lost the arm in 5 of
     * 6 starts), so there is NO pusher check and NO calibration sweep, and the robot relies on the pusher's zero set at INIT (the arm at HOLD, the robot placed right). False: no check after a salvo, none at Start, the
     * operator's calibration sweep (left bumper + Y) refuses with a notice, and the two zero warnings (PUSHER ZERO NOT VERIFIED / UNCERTAIN) are not raised. With the check off, a salvo that leaves the arm past HOLD
     * is followed by the re-home to HOLD by the encoder (REHOME_AFTER_SKIPPED_CHECK), as after a skipped check, so the intake keeps its room. True: the checks below work as before.
     */
    public static boolean PUSHER_CHECK_ENABLED = true;   // ON again 2026-11-21 (user): CS4 was replaced and its baseline re-measured; the new sensor classes the arm PUSHER_ARM at 331 to 341 deg forward and 294 to 321 back (center about 322 to 327)
    /** After a salvo, when the robot is empty and idle, check the pusher's zero against CS4 and correct a belt slip (see PusherCheck). Needs PUSHER_CHECK_ENABLED. */
    public static boolean AUTO_PUSHER_CHECK = true;
    /** Also check right after Start when the zero has not been verified since the app started (a power cycle, an install, or a zero set by hand). */
    public static boolean AUTO_STARTUP_CHECK = true;
    /** The check waits this long after the salvo for the arm to rest and the count to read 0, then gives up. */
    public static double CHECK_WAIT_SEC = 2.0;
    public static double CHECK_SETTLE_SEC = 0.4;
    /** After a pusher check, the sensors are kept out of the element count this long (the arm leaving their view reads as an element). */
    public static double CHECK_COUNT_HOLDOFF_SEC = 0.8;
    /**
     * (2026-11-18, user) When the pusher check is skipped because the robot did not read empty, the arm is left resting past HOLD (the 2026-11-18 20:58 TeleOp: after a salvo it rested 70 deg past HOLD, CS4 read it as an element for 14 s,
     * the check gave up, and the next load went in against an arm 73 deg past HOLD: the first element parked under CS5 and the salvo from there left one behind). With this on, the arm is then REVERSED to the nearest HOLD behind it (the same
     * reverse as unlocking the lock; never forward, which would sweep the elements into the flywheel). Only when the arm rests more than the HOLD tolerance and at most REHOME_MAX_PAST_DEG past a HOLD, with the robot idle and no lock.
     */
    public static boolean REHOME_AFTER_SKIPPED_CHECK = true;
    public static double REHOME_MAX_PAST_DEG = 130.0;
    /** With auto target on, the target cell switches only when the other cell is this much closer (so it does not flip-flop midway). */
    public static double AUTO_TARGET_HYSTERESIS_IN = 6.0;
    /** The arm is "near CS4" (an unclassified reading there is the arm, not an element) from this far behind HOLD to this far past it, degrees. Measured loosely: see robot_design/sensors.md. */
    public static double ARM_NEAR_BEHIND_DEG = 70.0;
    /**
     * While the arm is within this many degrees ahead of HOLD, CS4's "other" reading is taken as the edge of the arm, not an element. A salvo
     * leaves the arm resting 40 to 60 deg past HOLD, where CS4 reads "other": with 25 here that phantom counted as 1 element in an empty robot (so
     * the post-salvo pusher check was skipped and the manual sweep refused), or as a false 4th element. Pollen and nectar still count.
     */
    public static double ARM_NEAR_AHEAD_DEG = 70.0;

    public final Intake intake;
    public final Flywheel flywheel;
    public final Pusher pusher;
    public final Ramp ramp;
    /** Counts and identifies the elements with CS1 to CS4; null if those sensors are not in the configuration. */
    public final ElementCounter counter;
    /** Counts the elements as they enter, from CS5's proximity (SHADOW MODE, 2026-11-14: logged only, nothing depends on it); null without CS5 in the configuration. */
    public final EntryCounter entries;
    /** The digital beam break in the reworked intake's second stage (2026-12-03): read, counted and logged only; null when it is switched off or not in the hub configuration. */
    public BeamBreak beamBreak;
    /**
     * The FEED WHEEL (2026-12-05, user: it must run in every opmode that has the mechanisms): null when it is switched off or not in the configuration. update() runs it with the intake, IN while the intake runs
     * IN, backwards while it runs OUT, toward the hold also while it is stopped (FeedWheel.RUN_WHEN_INTAKE_STOPPED true), through a locked pusher too (FeedWheel.STOP_WHEN_PUSHER_LOCKED false), and {@link #setFeedWheelEnabled} (the Intake Count Study's D-pad) can stop it.
     */
    public FeedWheel feedWheel;
    private boolean feedWheelEnabled = true;
    /**
     * The BEAM BREAK THREAD in a match opmode (2026-12-06, user; built, NOT run on the robot; LOGGED ONLY, nothing acts on it): the beam break read on its own thread every BEAM_THREAD_POLL_MS, each block logged
     * (BEAM THREAD blocked / clear lines) and counted with blocks under BeamBreak.THREAD_MERGE_GAP_MS apart as one element (columns beam_thr and beam_thr_raw, the SALVO started line). The once-per-loop read above
     * was right in 4 of 32 labelled loads (a pass blocks the beam for 30 to 45 ms and the loop is 35 to 45 ms). Only an opmode that asks runs it ({@link #setBeamThreadAllowed}: TeleOp - Competition). 15 ms (user, 2026-12-06), not the tests'
     * 3 ms: in the Mixed Salvo Tests the loop went from 24 ms to 56 ms while the 3 ms thread ran (about 2 ms of loop time per beam read), so by that figure 15 ms costs the loop about 16 % and 8 ms about 36 %. Replayed on the
     * labelled loads (a real pass blocks 18 ms at the shortest, 30 to 45 ms mostly), 4 to 15 ms count alike (72 to 73 % of loads right with the merge, no real pass unseen); 25 ms misses 1.2 % of the passes, 35 ms 6.6 %.
     * BEAM_THREAD_PAUSE_IN_SALVO stops the reads while a salvo runs (the hub is the pusher's and the flywheel's then), so an element that enters during a salvo is not counted.
     */
    public static boolean BEAM_THREAD_ENABLED = true;
    /**
     * FULL BY FIT (2026-12-07, user: one rule for full; built, NOT run on the robot). The robot is full when ONE MORE POLLEN WOULD NOT FIT: the width of the load (a pollen MixedSalvo.W_POLLEN_DEG, a nectar
     * W_NECTAR_DEG, anything not known to be nectar counted as a pollen, the narrower one, so doubt delays full) plus one pollen passes LoadKeeper.TRACK_CAPACITY_DEG ({@link LoadKeeper#fitsNoMore}). It is not
     * "four elements": NPN and NNN are full with three (specs/load.md). The load is the load tracker's where it runs (the competition TeleOp) and the track sensors' steady reading elsewhere. Two answers come from
     * the one rule, because the user ruled that calling full too early is the worse mistake:
     * - {@link #isFullNow}: the rule on the steady load. For what can be undone: the TeleOp's intake stop (the load keeper), the pre-ready move, the load type, the screen.
     * - {@link #isFull}: the rule has held without a break for FULL_CONFIRM_SEC (1.0 s, the time the four-sensor rule waited since 2026-11-04: a sliding pack lights all four sensors for 0.5 to 1 s), and it
     *   lets go only after FULL_RELEASE_SEC without it. For what cannot be undone: the end of a gather in an auto, the "Full" warning, the intake stop of the modes without "intake always on", the lock when full.
     *   Without the load tracker this one reads the sensors as they are each loop, so a salvo ends it as before.
     * Before, three rules: all four track sensors lit (isFull: the screen, the autos), the width (the load keeper's intake stop) and either (the pre-ready move). False here brings those back.
     */
    public static boolean FULL_BY_FIT = true;
    public static double FULL_CONFIRM_SEC = 1.0;
    public static double FULL_RELEASE_SEC = 0.3;
    /**
     * An arm move RESTARTS the confirmation of full (2026-12-07, user; built, NOT run on the robot; with the load tracker only, so the autos are as before): while the arm moves, and until the rule has held for
     * FULL_CONFIRM_SEC with the arm still afterwards, {@link #isFull} is false ({@link #isFullNow} is not touched). In the four TeleOp runs of 2026-12-05 21:29 to 2026-12-06 01:00, 17 of the 29 times the tracker took
     * an answer back came with an arm move (the pre-ready move, the nectar wait, the firm hold), on answers that had stood 1 to 11 s: 10 of 56 moves changed the answer (4 of 12 with four elements). With the arm still
     * the answer settles with time (taken back later: 9 % held 0.25 s, 5 % held 0.5 s, 1 of 70 held 1.0 s, none of 51 held 1.5 s), so the wait is right but it has to start after the move. false: as before.
     */
    public static boolean FULL_RECONFIRM_AFTER_ARM_MOVE = true;
    /**
     * FULL HOLD AT READY (2026-12-08 late, user; built, NOT run): once the track is full and the arm is at (or on its way to) the pre-ready position, "full" stays decided, with the load it had, until the load
     * leaves (a launch is asked for, a salvo, a reject, the operator's outtake or a load keeper's clear), the arm leaves the ready position for another job, or the track reads FULL_HOLD_DROP fewer elements
     * than it held. Why: the arm's move to the ready angle carries the stack forward, so the last pollen leaves CS1 and the load reads one fewer; "full" ended, the intake started again, the pre-ready released
     * 0.6 s later, the arm went back, the pollen was under CS1 again and the track was full again: 9 times in a row, every 3.3 s, in the TeleOp of 2026-12-08 02:01 (8 times at 01:34, 4 at 23:15 the night before,
     * when the turning feed wheel often carried the pollen along). The pre-ready keeps the held load's ready angle meanwhile. False: as before.
     */
    public static boolean FULL_HOLD_AT_READY = true;
    public static int FULL_HOLD_DROP = 2;
    /**
     * LOAD CARRIED THROUGH THE READY MOVE (2026-12-08, user; built, NOT run): while FULL_HOLD_AT_READY holds, the LOAD it held (the tracker's answer when the hold began, before the arm's move) is also the load
     * of the launch, the tally and the driver's count, as long as what the tracker reads at the ready angle is that load with the back element(s) missing (fewer than FULL_HOLD_DROP of them, the front ones the same).
     * Why: the move to the ready angle carries the stack forward and CS1 reads empty, so a load of 4 pollen read 3 at the ready angle: in the TeleOp of 2026-12-08 02:27 all eight such salvos said "PPP" and
     * LAUNCHED 3, while all four sensors read pollen at the HOLD, the beam thread counted 4 and the exit check found 4 exits (tools/logs/exit_check.py). The arm's own move can neither add nor remove an element.
     * A reading that differs otherwise (another kind, or FULL_HOLD_DROP fewer) is believed as before. For a mixed load it also keeps the back element in the plan (PPPN read PPP at the ready angle would have
     * gone out as a one-sweep pollen salvo, a nectar at the pollen position). Log line `LOAD CARRIED`. False: the reading at the ready angle, as before.
     */
    public static boolean CARRY_LOAD_AT_READY = true;
    /** The drop of FULL_HOLD_DROP must last this long, with the arm still, to end the hold (the count lags the letters during a move: at 02:13 it read 0 and 2 of 4 for a loop at a time while the arm moved). */
    public static double FULL_HOLD_DROP_SEC = 0.5;
    /**
     * TRACK RAW log lines (2026-12-07, user: "we need the raw data to make determinations"; built, NOT run on the robot): in every opmode with the track sensors, one line at every change of the slot text and one every
     * TRACK_RAW_STANDING_SEC while a sensor reads OTHER or is lit but shown empty, with each sensor's letter, colour shift, alpha, distance, colour shares and "lit" (ElementCounter.rawDetail), the load string and the
     * arm angle. Before, a TeleOp log held only the letters, and the shift, alpha and distance of an EMPTY track once a second (COUNTER EMPTY): nothing about an occupied sensor. One sensor is read per 40 ms, so there are
     * at most about 25 lines a second, during a salvo. Logged only; false turns it off.
     */
    public static boolean TRACK_RAW_LOG = true;
    public static double TRACK_RAW_STANDING_SEC = 1.0;
    /**
     * TRACK READ log lines (2026-12-07, user: gather the raw values in the competition TeleOp, so that any way of working out the load can be tried on the logs afterwards; built, NOT run on the robot): one short line for
     * EVERY read of a track sensor, in every opmode with the mechanisms: "TR", the sensor, its slot letter, the colour shares and the alpha in thousandths, the distance, the arm angle (as the column pusher_deg) and a
     * mark for a read in a sweep (ElementCounter.readLine). About 25 lines a second, about 45 bytes each; no extra sensor read. The TRACK RAW lines above stay (the PC tools read them). false turns it off.
     * THE SWEEP (ElementCounter.SWEEP_READING): while a salvo or a reject runs, and during the arm's ready move before a launch (the pre-ready move, and a position move while a launch is queued), the counter reads a
     * sensor on every loop, CS4 on every second read, and CS4 measures its colour every 25 ms: the load slides past CS4 then, which is a second look at what was held. Since 2026-12-08 (user; built, NOT run) CS4 is
     * read on EVERY loop of a sweep by one burst read and one of CS1 to CS3 on every second loop as well (ElementCounter.CS4_BURST_READ, CS4_EVERY_LOOP_IN_SWEEP): two TR lines in such a loop, CS4's marked "b".
     */
    public static boolean TRACK_READ_LOG = true;
    public static double BEAM_THREAD_POLL_MS = 15.0;
    public static boolean BEAM_THREAD_PAUSE_IN_SALVO = true;
    public static double BEAM_THREAD_STATS_SEC = 30.0;
    public BeamThread beamThread;
    private boolean beamThreadAllowed = false, beamThreadAnnounced = false;
    private int beamThrAtLastSalvo = 0, beamThrRawAtLastSalvo = 0;
    private final ElapsedTime beamThreadStatsClock = new ElapsedTime();
    /**
     * The CS1 FULL FLAG in a match opmode (2026-12-06, user; built, NOT run on the robot; LOGGED ONLY): {@link Cs1FullFlag} as the Mixed Salvo Test runs it (CS1 reading an element for Cs1FullFlag.DWELL_SEC, with the
     * feed wheel, means the track is full), so a driving run shows whether it holds while the robot moves. CS1 is not judged while a launch is queued or runs, during a reject, a clear or an outtake, while the arm moves or
     * is forward of CS1_FLAG_MAX_ARM_DEG (the pre-ready position), nor for CS1_FLAG_IGNORE_AFTER_SEC after any of those. At each salvo the flags since the last one are judged against the launched load's WIDTH (the track
     * sensors' reading, not a truth: full = one more pollen does not fit, LoadKeeper.TRACK_CAPACITY_DEG) in a CS1 FULL CHECK line. Columns cs1_occ, cs1_raw, cs1_full, cs1_conf. Only an opmode that asks gets it
     * ({@link #setFullFlagLogAllowed}: TeleOp - Competition).
     */
    public static double CS1_FLAG_IGNORE_AFTER_SEC = 1.5, CS1_FLAG_MAX_ARM_DEG = 45.0;
    private final Cs1FullFlag cs1Flag = new Cs1FullFlag();
    private boolean cs1FlagAllowed = false, cs1FlagAnnounced = false;
    private final ElapsedTime cs1BusyClock = new ElapsedTime();
    /**
     * The DRIVE HOLD of a mixed salvo ends when the LAST ELEMENT HAS LEFT (2026-12-06, user; built, NOT run on the robot): {@link #isLaunchSweep} goes false when the arm has passed the last element's predicted exit plus
     * MixedSalvo.MARGIN_DEG, not when the arm's last move has ended (it finishes its travel 0.33 to 0.37 s later, the 00:38 Mixed Salvo Test of 2026-12-06). A one-sweep salvo is unchanged: its hold already ends at 360 deg
     * of the 400 deg sweep, and its load is often not known. False: the hold lasts the whole mixed salvo, as before.
     */
    public static boolean DRIVE_HOLD_ENDS_AT_LAST_ELEMENT = true;
    private int beamAtLastSalvo = 0;
    /** Checks the pusher's zero against CS4 after a salvo; null without the pusher or the counter. */
    private final PusherCheck pusherCheck;

    private boolean intakeRequested = false;
    private boolean manualOuttake = false;
    private boolean fullNow = false;
    private boolean fullFast = false, fullSure = false, fullFitPending = false, fullFastLogged = false, fullSureLogged = false, fullRestartLogged = false;   // FULL_BY_FIT
    private String fullLetters = "";
    private final ElapsedTime fullFitClock = new ElapsedTime(), fullNotFitClock = new ElapsedTime();
    private int salvosDone = 0;
    private boolean flywheelLostSeen = false;
    private boolean manualCalibration = false;   // the operator's pusher calibration sweep is running: the intake is held off
    private double dashSpotX = Double.NaN, dashSpotY = Double.NaN;   // the Hive Dash's launch spot (NaN: none), for the 2-D launch grid
    private double dashDistanceIn = 0.0;       // > 0 during a Hive Dash: the launch speed is worked out for this distance (the launch spot) from the start of the dash, not for where the robot is now
    private double fixedDistanceIn = 0.0;      // > 0 in the backup mode: the launch distance is this, whatever the pose says
    private boolean manualIntake = false;
    private boolean forcedIntakeIn = false;   // an auto holds the intake IN whatever the count says (forceIntakeIn)
    private boolean intakeAlwaysOn = false;
    private boolean launchQueued = false;
    /**
     * FRESH BATTERY READS FOR THE FLYWHEEL'S SEED while a launch waits (user, 2026-12-12 after Q13 at States; built, NOT run): the seed (the power that holds the target) used the log's once-a-second
     * reading, which when taken during a spin-up at full power reads low (Q13 102 s: 10.81 V against about 12.4 V), so the wheel was driven too hard and sat above the band until the reading refreshed
     * (12 of 55 ABOVE holds 12-08..12-12 had a stale reading). Now a fresh read (RunLog.readBatteryNow, one hub call) when a launch is queued and every FRESH_VOLTS_PERIOD_SEC while it waits; during
     * a salvo the last fresh value is kept (the pulses use their own, cd626d0). Every opmode through Mechanisms (tuners, TeleOp, autos alike). false: the once-a-second reading always.
     */
    public static boolean FRESH_VOLTS_WHILE_QUEUED = true;
    public static double FRESH_VOLTS_PERIOD_SEC = 0.25;
    private long freshVoltsAtNs = 0L;
    private double freshVolts = Double.NaN;
    private boolean freshVoltsLogged = false;

    /** The battery volts for the flywheel's seed: fresh while a launch waits or a salvo runs (FRESH_VOLTS_WHILE_QUEUED), else the log's once-a-second reading. */
    private double seedVolts() {
        boolean waiting = launchQueued && !salvoActive;
        if (!FRESH_VOLTS_WHILE_QUEUED || !(waiting || salvoActive)) {
            freshVolts = Double.NaN;
            freshVoltsLogged = false;
            return RunLog.batteryVolts();
        }
        long now = System.nanoTime();
        if (waiting && (Double.isNaN(freshVolts) || now - freshVoltsAtNs >= (long) (FRESH_VOLTS_PERIOD_SEC * 1e9))) {
            double before = RunLog.batteryVolts();
            double v = RunLog.readBatteryNow();
            if (v >= 5.0) {
                freshVolts = v;
                freshVoltsAtNs = now;
                if (!freshVoltsLogged) {
                    freshVoltsLogged = true;
                    RunLog.event(String.format(Locale.US, "SEED VOLTS fresh %.2f V while the launch waits (the once-a-second reading %.2f V)", v, before));
                }
            }
        }
        return Double.isNaN(freshVolts) ? RunLog.batteryVolts() : freshVolts;
    }
    private boolean bandWaitLogged = false;
    private enum LockState { NONE, LOCKING, LOCKED, UNLOCKING }

    private LockState lockState = LockState.NONE;
    private boolean pendingRejectAfterUnlock = false;
    private boolean unlockForIntake = false;     // the unlock in progress was the operator forcing the intake IN
    private boolean intakeStoppedByFull = false;     // the automatic stop at full cleared the intake request (the toggle is off until it is pressed again)
    private boolean lockOnceForLaunch = false;      // requestLaunchReady: the request ends when the next salvo starts
    private boolean lockWanted = false;              // the opmode asks for the pusher lock (a target lock or a Hive Dash is on)
    private final ElapsedTime lockWantedOffClock = new ElapsedTime();   // since when the request has been off
    private final ElapsedTime lockClock = new ElapsedTime();
    private final ElapsedTime burstTimer = new ElapsedTime();
    private final ElapsedTime healthTimer = new ElapsedTime();
    private boolean baselinesLogged = false;
    private boolean salvoActive = false;
    private boolean rejectActive = false;
    private boolean spinRequested = false;
    private boolean autoStopAfterSalvo = true;   // the competition TeleOp turns this off and keeps the flywheel running
    private boolean stopScheduled = false;
    private boolean stowPending = false;
    private boolean useLaunchMap = true;
    private final LoadKeeper keeper = new LoadKeeper();
    private boolean gatePending = false, gateLogged = false;
    private double gateActiveSec = 0.0, gateLastT = Double.NaN;
    private String sumGateCheck = "";
    private boolean pollenFastLaunch = false;
    private boolean aimApproach = false;           // AIM_WAIT_APPROACH: this held launch sent the arm forward
    private boolean approachReturnPending = false; // a dropped held launch or a load fixed again: the arm goes back to the HOLD once it is still
    private boolean startHeld = false;          // requestLaunchHeld: the launch is queued (gate, servo, flywheel, ready move go on) but the salvo does not start until releaseLaunchStart
    private final ElapsedTime startHeldClock = new ElapsedTime();
    private long beamBlocks = 0L;                // every beam break block seen (both beam reads), for re-deciding a held launch's load
    private long beamBlocksAtSalvoStart = -1L;   // EMPTY PRESS GUARD: beamBlocks when the last salvo started
    private double lastSalvoDoneT = Double.NaN;  // EMPTY PRESS GUARD: when the last salvo finished (RunLog seconds)
    private boolean lastSalvoClean = false;      // EMPTY PRESS GUARD: it finished without a give-up, a failed mixed salvo or a NOT COMPLETED
    private boolean emptyGuardAllowed = false;
    private long decidedAtBlocks = -1L;          // beamBlocks when the held launch's load was fixed (-1 = not fixed yet)   // this launch was decided by the pollen-only flag (POLLEN_FAST_APPROACH)
    private final PollenOnlyFlag pollenFlag = new PollenOnlyFlag();   // POLLEN_ONLY_FAST: is everything held pollen? fed by every track sensor read
    private PollenOnlyFlag.State pollenFlagShown = null;               // the last state logged (POLLEN FLAG lines)
    private int pollenBeamSeen = -1, pollenBeamThrSeen = -1;           // beam break counts already given to the flag
    private String sumFlag = "";                                       // the flag at the press, for the LAUNCH SUMMARY
    private String sumFlagStart = "";                                  // the flag at the salvo's start (2026-12-11), for the LAUNCH SUMMARY
    private boolean pollenVetoShown = false;                           // the autos: the last veto state logged (POLLEN FLAG VETO lines, 2026-12-11)
    private boolean aimLockHeld = false;   // the driver's target lock or a Hive Dash is on (set by the TeleOp every loop)
    private boolean preReadyActive = false, preReadyMoving = false, trackerFrozenNow = false;
    private boolean preReadyForward = false;   // the pre-ready move under way goes TO the ready angle (false: the release back to the HOLD)
    private boolean feedWheelSlowLogged = false;
    private final ElapsedTime preOffClock = new ElapsedTime();
    // the launch summary (one line per launch, at its end)
    private boolean sumPending = false;
    private int sumNo = 0;
    private String sumKind = "", sumLoad = "", sumKinds = "", sumSensors = "", sumOrder = "", sumStackBefore = "", sumServo = "";
    private double sumGateSec = Double.NaN, sumSetpoint = 0.0, sumReqToStart = 0.0;
    private int sumHeldBefore = 0;
    private final ElapsedTime sumReqClock = new ElapsedTime(), sumStartClock = new ElapsedTime();
    private final ElapsedTime gateClock = new ElapsedTime();   // the launch gate's wait; the launch timeout (the flywheel band wait) starts when the gate is over
    private enum FlyJam { NONE, RELEASING, VERIFY, GAVE_UP }
    private FlyJam flyJam = FlyJam.NONE;
    private boolean flyJamNectarTry = false;   // FLY_JAM_NO_REVERSE: the try under way is the servo-to-NECTAR one (the servo is held at NECTAR)
    private double feedWheelFullSeenT = -1e9;
    private boolean feedWheelHeldLogged = false;
    private boolean feedWheelFullLatched = false;
    private boolean fullHeldAtReady = false;   // FULL_HOLD_AT_READY
    private String fullHeldLetters = "", fullHeldDecided = "";
    private String carriedLoad = "", carriedKinds = "";   // CARRY_LOAD_AT_READY: the load held when the full hold at ready began (decided letters P/N/?, and the tracker's kinds P/N/u); kept into the launch it ends with
    private String carriedUsed = "";   // the carried load the launch gate took for this launch ("" = none): the salvo's tally and summary use it
    private int carriedShown = 0;   // the carried load's count for the FULL warning, from the gate until the salvo is over (0 = none)
    private double fullHoldDropSinceT = -1.0;   // FEED_WHEEL_FULL_UNTIL_LAUNCH: full was seen and the load has not left yet
    private double feedWheelEmptySinceT = -1e9;
    private boolean fifthOut = false;
    private double fifthOutStartT, fifthClearSinceT = -1.0, fifthEligibleSinceT = -1.0, fifthEndT = -1e9, fifthBlockedSinceT = -1.0;
    private int fifthSeenCount = 0, fifthEvents = 0;
    private String driverLoad = "";
    private boolean driverFirm = false;
    private double driverFirmT = -1e9;
    private int flyJamTries = 0;
    private double flyJamUpT = -1e9;
    private final ElapsedTime flyJamClock = new ElapsedTime();
    private boolean flyJamWindow = false, flyJamLowAmpsLogged = false;
    private final ElapsedTime flyJamWindowClock = new ElapsedTime();
    private final LoadTracker tracker = new LoadTracker();   // what the track holds, in order, with a confidence per element (2026-12-05; replaces the instant letters in the TeleOp)
    private boolean trackerOn = false;
    private String queuedMixed = null;                 // the steady mixed load at the moment the launch was requested (the arm's own move through the track disturbs the sensors after that)
    private boolean mixedUsableNow = false, readyMoving = false, readyTried = false, lastSalvoMixed = false, lastMixedFailed = false;
    private boolean readyRecheckAllowed = false, recheckPending = false;
    private String recheckLetters = "";
    private int recheckSame = 0;
    private final ElapsedTime recheckClock = new ElapsedTime();
    private boolean firmHold = false, firmCheckAfter = false;
    private int firmTries = 0;
    private boolean keeperAllowed = false;
    /**
     * MANUAL LOAD CONTROL (2026-12-09 late, user: "get rid of the 5th element outtake and only rely on manual control from the drive team ... the pusher to stay in the hold position until the launch
     * button is commanded ... the intake to always run unless we are doing a manual outtake ... the feed wheel would run forward when the intake runs forward and should be stopped when the intake is
     * outtaking"; built, not run). Set by the competition TeleOp (TeleOpCompetition.MANUAL_LOAD_CONTROL); the autos never set it. While on:
     * - no fifth-element outtake (BEAM_FIFTH_OUTTAKE_ENABLED is not acted on);
     * - the load keeper does nothing (no nectar wait position, no intake stop by width or by the full rule, no automatic clear of a fourth element);
     * - the intake is IN unless the operator's outtake (left trigger), a reject or an eject runs it OUT (a manual calibration sweep still stops it while it runs);
     * - the feed wheel runs forward exactly while the intake runs IN and stands still otherwise (no full-track stop or slow bias, no backward run);
     * - the arm stays at HOLD until a launch is commanded: no nectar wait position and no pre-ready move. The pusher checks (after a salvo, at Start) and the operator's calibration sweep stay (user,
     *   2026-12-09 late: "I do want the pusher check and calibrations to still happen"), as do the firm HOLD move after a mixed salvo and the reject.
     */
    private boolean manualLoadControl = false;
    /** See NECTAR_DELTA_A (the competition TeleOp sets it; the autos keep the flat NECTAR_SPEED_DELTA). */
    private boolean nectarDeltaByDistance = false;
    // the partial salvo (requestPartialLaunch, 2026-12-10): 0 idle, 1 waiting for the flywheel's band, 2 the arm forward past the n-th element's exit, 3 the arm back to the HOLD
    private int partialStage = 0, partialN = 0;
    private boolean partialHomed = false;
    private boolean pollenReadyActive = false;   // requestPollenReadyNow moved the arm ahead; cleared when a salvo or a partial forward move starts
    private boolean partialOutLogged = false;   // the partial salvo's one move back to the HOLD (or its note) is done
    private double partialHoldTicks = 0.0, partialT0 = 0.0, partialStageT0 = 0.0;
    /** The load the next launch assumes (setAssumedLoad), or null: the sensors decide. */
    private String assumedLoad = null;
    /** setAssumedLoad(letters, true): the sensors' reading is still to be checked against it. */
    private boolean assumedCheck = false;
    /** The queued mixed load came from setAssumedLoad: its launch-ready move uses the mixed salvo's fast move (the 02:24 run: the default move took 0.74 s for 51 deg). */
    private boolean queuedFromAssumed = false;
    /** setNextLaunchWithin: the next launch also waits until the filtered speed is within this many ticks/s BELOW the setpoint (NaN = the band only). */
    private double nextLaunchWithin = Double.NaN;
    /** setNextLaunchApproach: the next launch sends the arm ahead while it waits for the flywheel (one-shot). */
    private boolean nextLaunchApproach = false;

    /**
     * The next launch (an all-pollen load) sends the arm forward to the launch-ready angle (Pusher.LAUNCH_READY_DEG, 141: the autos' launch-ready with a full preload until that day) WHILE it waits for
     * the flywheel, and the salvo then sweeps from there (2026-12-10, Daryl's preload: the arm sat at the HOLD for 1.18 s of spin-up, then swept 408 deg in 1.24 s). One-shot; nothing happens for a nectar or mixed load.
     */
    public void setNextLaunchApproach() {
        nextLaunchApproach = true;
        RunLog.event("LAUNCH APPROACH for the next launch: the arm goes ahead while the flywheel spins up");
    }

    // launchUntilOut (2026-12-10): the HOLD a salvo started from, whether its rearmost element is a nectar (a mixed load ending in N), and the one log line
    private double salvoHoldTicks = 0.0;
    private boolean salvoLastNectar = false, salvoOutLogged = false;
    private int salvoSerial = 0;   // counts salvo starts: launchUntilOut only ends early for a salvo it asked for

    /**
     * True while a salvo runs and the arm has passed the rearmost element's predicted exit (MixedSalvo.C_POLLEN_DEG or C_NECTAR_DEG + OFFSET_DEG: the element resting on the arm, whatever the count) plus
     * marginDeg: the last element is out, the arm only finishes its sweep (user, 2026-12-10).
     */
    public boolean isLastElementOut(double marginDeg) {
        if (!salvoActive || pusher == null) return false;
        double past = (pusher.getUnwrappedTicks() - salvoHoldTicks) * 360.0 / Pusher.TICKS_PER_REV;
        double release = (salvoLastNectar ? MixedSalvo.C_NECTAR_DEG : MixedSalvo.C_POLLEN_DEG) + MixedSalvo.OFFSET_DEG + marginDeg;
        boolean out = past >= release;
        String also = "";
        if (out && salvoLastNectar && NECTAR_OUT_BY_CS4 && past < NECTAR_OUT_MAX_DEG && counter != null && counter.isValid()) {
            // a last nectar can leave late (Daryl 19:48: a hang-up at 190-206 deg, still at CS4 at 346 deg where the predicted rule had moved on): wait until CS4 no longer sees a nectar
            char cs4 = counter.slotsCompact().charAt(3);
            if (cs4 == 'B' || cs4 == 'R') {
                if (!salvoNectarWaitLogged) {
                    salvoNectarWaitLogged = true;
                    RunLog.event(String.format(Locale.US, "SALVO last nectar still at CS4 at %.0f deg past the HOLD (predicted out at %.0f): the auto waits until CS4 no longer sees it, at most to %.0f deg", past, release, NECTAR_OUT_MAX_DEG));
                }
                return false;
            }
            also = salvoNectarWaitLogged ? ", and CS4 no longer sees it" : ", CS4 agrees";
        } else if (out && salvoLastNectar && NECTAR_OUT_BY_CS4 && past >= NECTAR_OUT_MAX_DEG && salvoNectarWaitLogged) {
            also = String.format(Locale.US, ", the arm at the %.0f deg limit (CS4 may still read it)", NECTAR_OUT_MAX_DEG);
        }
        if (out && !salvoOutLogged) {
            salvoOutLogged = true;
            RunLog.event(String.format(Locale.US, "SALVO last element out: the arm is %.0f deg past the HOLD, past the rearmost %s's predicted exit + %.0f (%.0f)%s; the auto moves on while the arm finishes",
                    past, salvoLastNectar ? "nectar" : "pollen", marginDeg, release, also));
        }
        return out;
    }

    /** launchUntilOut with a nectar last (a mixed load ending in N; user, 2026-12-10 after the Daryl run of 19:48): the step also waits until CS4 no longer reads a nectar, at most until the arm is
     *  NECTAR_OUT_MAX_DEG past the HOLD (the mixed salvo's last move ends at 380). Built, not run. */
    public static boolean NECTAR_OUT_BY_CS4 = true;
    public static double NECTAR_OUT_MAX_DEG = 375.0;
    private boolean salvoNectarWaitLogged = false;

    /** Action: launch as launch() does, and finish as soon as the last element is out (isLastElementOut), not when the arm has finished its sweep; a launch that never starts or stops short ends as launch() does. */
    public Action launchUntilOut(double marginDeg) {
        return new Action() {
            private boolean started = false;
            private int serialBefore;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    serialBefore = salvoSerial;   // a salvo still finishing from an earlier early release is not this one (review, 2026-12-10)
                    requestLaunch();
                }
                if (salvoSerial > serialBefore && isLastElementOut(marginDeg)) return false;
                return launchQueued || salvoActive;
            }
        };
    }

    /** False: no pusher check after a salvo, the encoder re-home instead (setPusherCheckAfterSalvo). */
    private boolean checkAfterSalvo = true;

    /**
     * Sends the arm NOW to the launch-ready angle of the assumed load (setAssumedLoad; MixedSalvo.launchReadyDeg, the mixed salvo's fast move), ahead of the launch (2026-12-10, Daryl: started during the drive
     * to the rear spot, as late as the predicted arrival allows; the 02:41 run spent 0.51 s on this move after the aim). The launch then finds the arm there ("the arm stays"). Refused (false) unless an
     * assumed mixed load is set, the arm rests at a HOLD and nothing else runs.
     */
    public boolean requestAssumedReadyNow(String why) {
        if (assumedLoad != null && assumedCheck && pusher != null && pusher.isStopped() && !launchQueued && !salvoActive && partialStage == 0) checkAssumedLoad("before the early ready move");
        String no = assumedLoad == null || !isMixedLetters(assumedLoad) ? "no assumed mixed load" : pusher == null || !pusher.isCalibrated() ? "the pusher is missing or not calibrated"
                : pusher.isStalled() ? "the pusher is faulted" : launchQueued || salvoActive || rejectActive || partialStage != 0 ? "the robot is busy"
                : pusherCheck != null && pusherCheck.isActive() ? "a pusher check runs" : !pusher.isStopped() ? "the pusher is moving" : null;
        double now = pusher == null ? Double.NaN : pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
        if (no == null && (now > EARLY_READY_HOLD_TOL_DEG || now < -EARLY_READY_SHORT_TOL_DEG)) no = String.format(Locale.US, "the arm rests %.1f deg from the HOLD", now);
        if (no != null) {
            RunLog.event("EARLY LAUNCH READY refused (" + no + "): " + why);
            return false;
        }
        double ready = MixedSalvo.launchReadyDeg(loadFromLetters(assumedLoad));
        pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
        RunLog.event(String.format(Locale.US, "EARLY LAUNCH READY: the arm goes from %.1f to %.0f deg past the HOLD for the assumed load %s (%s)", now, ready, assumedLoad, why));
        return true;
    }

    /**
     * Sends the arm NOW from the HOLD to readyDeg past it (Daryl: 110, about 15 deg short of where the arm first touched a four-pollen stack in the 12-07 ready moves, 125 to 138; the TeleOp's
     * four-pollen value is MixedSalvo.launchReadyDeg(PPPP) = 85 by READY_MAX_DEG), the mixed salvo's fast move, for an all-pollen salvo (user, 2026-12-10, Daryl's garden and wall flower salvos: the arm stays at the HOLD while the robot intakes and moves as LATE as the predicted launch allows). The plain salvo then
     * sweeps from there. Refused (false) when the track reads a nectar, the arm is not at a HOLD, or anything else runs.
     */
    public boolean requestPollenReadyNow(double readyDeg, String why) {
        String no = pusher == null || !pusher.isCalibrated() ? "the pusher is missing or not calibrated" : pusher.isStalled() ? "the pusher is faulted"
                : launchQueued || salvoActive || rejectActive || partialStage != 0 ? "the robot is busy" : pusherCheck != null && pusherCheck.isActive() ? "a pusher check runs"
                : !pusher.isStopped() ? "the pusher is moving" : counter != null && counter.isValid() && counter.hasNectar() ? "the track reads a nectar (" + counter.sensedLetters() + ")" : null;
        double now = pusher == null ? Double.NaN : pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
        if (no == null && (now > EARLY_READY_HOLD_TOL_DEG || now < -EARLY_READY_SHORT_TOL_DEG)) no = String.format(Locale.US, "the arm rests %.1f deg from the HOLD", now);
        if (no != null) {
            RunLog.event("POLLEN LAUNCH READY refused (" + no + "): " + why);
            return false;
        }
        double ready = Double.isNaN(readyDeg) ? MixedSalvo.launchReadyDeg(fourPollen()) : readyDeg;
        pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
        RunLog.event(String.format(Locale.US, "POLLEN LAUNCH READY: the arm goes from %.1f to %.0f deg past the HOLD (%s; %s)", now, ready, heldText(), why));
        pollenReadyActive = true;   // the arm is ahead on purpose: a partial salvo does not bring it back to the HOLD first
        return true;
    }

    /**
     * False: after a salvo the arm is re-homed by the encoder instead of the pusher check (2026-12-10, Daryl after the mixed salvo: the check's CS4 look missed the arm by 1 deg, its search sweep was still
     * moving when the wall flower's pollen came in, and it stopped with the arm 170 deg from the HOLD, in the middle of the track). True by default; the TeleOp never changes it.
     */
    public void setPusherCheckAfterSalvo(boolean on) {
        checkAfterSalvo = on;
        RunLog.event("PUSHER CHECK after a salvo " + (on ? "ON" : "OFF (the encoder re-homes the arm instead)"));
    }
    /** The longest the setNextLaunchWithin wait holds a launch (from the request); after it the band alone decides, well inside LAUNCH_TIMEOUT_SEC, so the launch is never dropped by it. */
    /** The early ready moves (requestAssumedReadyNow, requestPollenReadyNow) accept an arm resting this far from the HOLD (review, 2026-12-10: the 02:41 arm rested 8.8 deg off after an OK check, outside Pusher.HOLD_TOLERANCE_DEG 8); the move targets an angle from the nearest HOLD anyway. */
    public static double EARLY_READY_HOLD_TOL_DEG = 40.0;   // 15 until 2026-12-11 (user): Supremo's 23:38 and 23:50 runs rested 15.9 and 34.6 deg ahead after the preload; the early move was refused and the partial salvo spent ~0.5 s going back to the HOLD first (1.20 and 1.43 s against 0.64 to 0.85 s); built, not run
    /** ... and this far SHORT of the HOLD (the encoder re-home rests short of it: median -7.4 deg, 42 % beyond -8 in the logs since 2026-12-05; time review 2026-12-10). */
    public static double EARLY_READY_SHORT_TOL_DEG = 30.0;
    public static double NEXT_LAUNCH_WITHIN_MAX_SEC = 2.0;

    /**
     * The next launch is released only when the flywheel is also within ticksBelow of its setpoint (2026-12-10, Daryl's preload: the salvo started at the band's bottom edge while the flywheel was still
     * spinning up, 1352 of 1396, and 2 of 4 missed). Used once (cleared when that salvo starts); the launch's own longest band wait still applies.
     */
    public void setNextLaunchWithin(double ticksBelow) {
        nextLaunchWithin = ticksBelow;
        RunLog.event(String.format(Locale.US, "LAUNCH SPEED for the next launch: released only within %.0f ticks/s of the setpoint", ticksBelow));
    }
    /** The partial salvo: the longest wait for the flywheel's band, and the longest a move may take, before it goes on / gives up. */
    public static double PARTIAL_BAND_WAIT_SEC = 1.5, PARTIAL_MOVE_MAX_SEC = 2.0;
    // the intake jam kick (scheduleIntakeKick, 2026-12-10): a brief full-speed reverse at a set time, whatever else the intake is doing
    private long kickStartNs = 0L, kickEndNs = 0L, kickCheckNs = 0L;
    private boolean kickPending = false, kickActive = false, kickCheckPending = false;
    private double kickPower = -1.0;
    private String kickWhy = "";
    private MixedSalvo mixed;                      // built when the pusher, the flywheel and the position servo are all there
    private boolean mixedAllowed = false, mixedActive = false;
    private boolean seededAllowed = false, seededLogged = false;
    private String lawOverrideSet = null;   // the flywheel override this class set for the launch law (another one is a bring-up test's own)
    private boolean sweepBoost = false;            // the one-sweep record may set the boost (seeded band only); false = it only logs
    private Pose2d exitPose = null;                // this loop's pose, for the EXIT lines
    private ElementTracker sweepElements;          // boost windows and the per-element speed log of a one-sweep salvo (seeded band only)
    private String steadyLetters = "", pendingLetters = "";
    private final ElapsedTime lettersClock = new ElapsedTime();
    private double mixedPollenSp = 0.0, mixedNectarSp = 0.0;
    private int mixedSalvos = 0;
    private boolean forcedNectar = false;      // the eject (requestEject): the next salvo is launched as a nectar load, one sweep, whatever the sensors read
    private boolean nectarLoad = false;        // the load decided by the counter while idle: true = nectar (position and speed delta)
    /**
     * The load type goes back to POLLEN when a launch ends and when an eject is over (user, 2026-12-12 after Q13 at States; built, NOT run): competition TeleOp only (the load keeper allowed). Nothing set it
     * back before: after a nectar or mixed launch the flywheel stayed at the nectar speed until a confident read (aim lock held or full), so a pollen press then waited for the heavy wheel to coast down
     * (Q13 118.6 s: 1555 against 1431 for 12.5 s, 0.94 s held). Replay of 558 presses 12-08..12-12 (estimate): 5 stale presses, 3.4 s gained; about 3 nectar presses lose 0.4-0.5 s each; net about +2 s.
     * Risk: a nectar unseen between CS3 and CS4 is no longer kept at NECTAR by the old type (KEEP_NECTAR_ON_EMPTY_READ). The confident rule still raises it to NECTAR. false: the type stays, as before.
     */
    public static boolean RESET_TYPE_AT_LAUNCH_END = true;

    private void resetLoadTypeToPollen(String why) {
        if (!RESET_TYPE_AT_LAUNCH_END || !keeperAllowed || !nectarLoad || (assumedLoad != null && !assumedLoad.isEmpty())) return;
        nectarLoad = false;
        RunLog.event("LOAD TYPE -> POLLEN (" + why + "; RESET_TYPE_AT_LAUNCH_END)");
    }
    private boolean speedSetByOpMode = false;   // an opmode like the Launch Grid Tuner works the speed out itself: no "launch map empty" warning
    private double manualSetpoint = 1350.0;   // ticks/s; used while the launch map is empty, tuned with the operator's D-pad
    private double speedTrim = 0.0;            // ticks/s added to the launch map's speed, nudged with the operator's D-pad
    private HiveTarget openCell = HiveTarget.BLUE_REAR;
    private boolean blueAlliance = true;
    private boolean autoTarget = false;

    private final ElapsedTime launchTimer = new ElapsedTime();
    private final ElapsedTime stopTimer = new ElapsedTime();
    private final ElapsedTime noticeTimer = new ElapsedTime();
    private String notice = "";
    private final List<String> warnings = new ArrayList<>();
    private double lastDistance = Double.NaN;
    private LaunchGridMap.Result gridNow = null;
    private HiveTarget gridCell = null;        // the cell and spot of the last update, for getGridResult() (null before the first update)
    private double gridX = 0.0, gridY = 0.0;
    private boolean gridSpeedUsed = false;
    private boolean launchMaps1D = false;   // the 1-D maps in place of the grid's spots (setLaunchMaps1D; the TeleOp only, 2026-12-08)
    private boolean launchGridOn = false;   // the TeleOp turns it on at Start (2026-11-18, user) and the shown autos call setLaunchGrid(true) from Start (Solo, Daryl, Blaser's Gambit): the speed and the aim come from the 2-D launch grid where it has data, else from the 1-D launch map and the formula aim
    private double lastSetpoint = 0.0;

    // for the run log
    private final List<String> prevWarnings = new ArrayList<>();
    private int prevCount = -1;
    private String trackRawLast = "";
    private long trackReadSeq = -1L;
    private boolean cs4RateProblemLogged = false;
    private boolean cs4BurstProblemLogged = false;
    private final ElapsedTime trackRawClock = new ElapsedTime();
    private Pusher.State prevPusherState = null;
    private Intake.Mode prevIntakeMode = null;
    private boolean prevManualOuttake = false;
    private boolean checkPending = false;
    /** The arm is being reversed to HOLD after a skipped pusher check (REHOME_AFTER_SKIPPED_CHECK). */
    private boolean rehoming = false;
    private boolean startupCheckConsidered = false;
    private final ElapsedTime checkTimer = new ElapsedTime();

    // overrides: the operator or driver switches off an automatic behavior that depends on a sensor that has failed
    private boolean counterOverride = false;   // ignore the element counter: no 4-element stop, no element warnings
    private boolean poseOverride = false;      // ignore the pose: the ramp stows without waiting to be clear of a flower
    private double salvoMinSpeed = Double.NaN;
    private long entriesAtLastSalvo = 0L;           // CS5 entries when the last salvo started
    private boolean entriesStartLogged = false, entriesBaselineLogged = false, entriesHealthy = true;
    private String entriesNoteLogged = "";
    private final java.util.ArrayDeque<long[]> intakeOutIntervals = new java.util.ArrayDeque<>();   // recent stretches with the intake OUT: {start, end} in Clock.nanoTime(), for judging an entry by the time of its PEAK
    private long intakeOutStartNs = 0L;
    private String lockRefusalLogged = "";
    private String wantedRefusalLogged = "";   // the last refusal logged for a target-lock / Hive Dash request, so a refusal is logged once per reason
    private int lockFailures = 0;   // pusher locks that failed since the last salvo, reject, lock or change of the lock request (LOCK_MAX_TRIES)
    /**
     * The flywheel position servo (2026-11-16, user): the autos HOLD THE POLLEN POSITION; since 2026-12-05 the competition TeleOp also moves it, to the NECTAR position for a nectar and by the mixed salvo (a nectar jams at the pollen position and a pollen misses from the nectar position). Null when the servo is
     * not in the configuration. Without a command the servo has no signal and sags after an opmode ends, so every opmode that launches commands POLLEN: the autos and the tuners when built (INIT), the TeleOp at Start ({@link #holdFlywheelPollenAtStart}, nothing moves in its INIT: G403), and any opmode on its first update.
     */
    public final FlywheelPosition flywheelPosition;
    private boolean entryFullActionsAllowed = false;   // an opmode opts in (the competition TeleOp); the tuners and the autos keep their own rules
    private boolean clearingFifth = false;
    private boolean fifthArmed = false;
    private long fifthArmEmptyStartNs = 0L;
    private long fifthDwellStartNs = 0L, fifthClearStartNs = 0L, fifthClearOkStartNs = 0L, fifthRetryUntilNs = 0L;
    private int launchedTotal = 0;                  // elements launched since the opmode started (the entry count, or the counter's, at each salvo start)
    private final ArrayList<long[]> load = new ArrayList<>();             // the load order: {entry number (0 = not seen coming in by CS5 in this opmode), kind letter} per held element, the first one in first
    private final ArrayList<long[]> loadBeforeSalvo = new ArrayList<>();  // the load a salvo started with, put back by salvoNotCompleted
    private String entriesColorFaultLogged = "";
    private int heldByEntries = 0;               // CS5 entries since the track was last emptied (a salvo, a reject, or the counter reading 0 for ENTRY_ZERO_RESET_SEC)
    private int heldBeforeSalvo = 0, launchedBySalvo = 0;   // what the last salvo's start took off the entry count and added to launchedTotal (put back if the pusher gives up on it)
    private int entriesRestartsLogged = 0;
    private boolean entryFull = false;
    private long entryFullStartNs = 0L;
    private final ElapsedTime counterZeroClock = new ElapsedTime();
    private final ElapsedTime entriesStatsTimer = new ElapsedTime();
    private final ElapsedTime entriesStartedClock = new ElapsedTime();

    public Mechanisms(Intake intake, Flywheel flywheel, Pusher pusher, Ramp ramp) {
        this(intake, flywheel, pusher, ramp, null);
    }

    public Mechanisms(Intake intake, Flywheel flywheel, Pusher pusher, Ramp ramp, ElementCounter counter) {
        this(intake, flywheel, pusher, ramp, counter, null);
    }

    public Mechanisms(Intake intake, Flywheel flywheel, Pusher pusher, Ramp ramp, ElementCounter counter, EntryCounter entries) {
        this(intake, flywheel, pusher, ramp, counter, entries, null);
    }

    public Mechanisms(Intake intake, Flywheel flywheel, Pusher pusher, Ramp ramp, ElementCounter counter, EntryCounter entries, FlywheelPosition flywheelPosition) {
        this.flywheelPosition = flywheelPosition;
        this.entries = entries;
        this.intake = intake;
        this.flywheel = flywheel;
        this.pusher = pusher;
        this.ramp = ramp;
        this.counter = counter;
        this.pusherCheck = pusher != null && counter != null ? new PusherCheck(pusher, counter) : null;
        this.mixed = pusher != null && flywheel != null && flywheelPosition != null ? new MixedSalvo(pusher, flywheel, flywheelPosition) : null;
        if (this.mixed != null) this.mixed.setCounter(counter);
        this.sweepElements = flywheel != null ? new ElementTracker(flywheel) : null;
        if (sweepElements != null) sweepElements.setExitContext(this::exitContext);
        if (mixed != null) mixed.elementTracker().setExitContext(this::exitContext);
    }

    /** Starts the firm HOLD move: the arm goes to the nearest HOLD, and again until it rests within the tolerance; with checkAfter the pusher check is wanted when it is firm. */
    private void beginFirmHold(boolean checkAfter, String why) {
        firmHold = true;
        firmCheckAfter = checkAfter;
        firmTries = 0;
        RunLog.event(String.format(Locale.US, "FIRM HOLD (%s): the arm goes from %.1f deg past a HOLD to the nearest HOLD%s", why, pusher.getAnglePastHoldDeg(), checkAfter ? "; the pusher check follows" : ""));
        pusher.startPositionMove(pusher.getNearestRestTicks());
    }

    /** True lets a load the track sensors read as mixed be launched by {@link MixedSalvo} (the competition TeleOp); false, the default, launches every load in one sweep as before. */
    public void setMixedSalvoAllowed(boolean allowed) {
        mixedAllowed = allowed;
    }

    /** True lets {@link #SEEDED_BAND_IN_TELEOP} select the seeded band control law for the flywheel (the competition TeleOp); false, the default, leaves the law to the opmode. */
    public void setSeededBandAllowed(boolean allowed) {
        seededAllowed = allowed;
    }

    /**
     * THE NECTAR CARRY (the KAOS auto, 2026-12-12, user; built, NOT run): HOLD runs the intake IN at a small power scale so the elements stay in the intake's mouth (the arm blocks the track,
     * {@link #requestCarryBlock}); RELEASE runs it OUT at a small power scale to set them down gently; NONE gives the intake back to the usual rules at full power. While a carry mode is on it wins over
     * the usual rules (only the jam kick and a reject win over it) and the feed wheel stands still.
     */
    public enum CarryMode { NONE, HOLD, RELEASE }
    private CarryMode carryMode = CarryMode.NONE;
    private double carryScale = 1.0;
    private double intakeScaleSet = 1.0;   // the intake power scale last set (Intake starts at 1.0)

    public void setCarryMode(CarryMode mode, double powerScale, String why) {
        carryMode = mode == null ? CarryMode.NONE : mode;
        carryScale = carryMode == CarryMode.NONE ? 1.0 : Math.max(0.0, Math.min(1.0, powerScale));
        RunLog.event(String.format(Locale.US, "CARRY %s at a power scale of %.2f (%s; %s)", carryMode, carryScale, why, heldText()));
    }

    public CarryMode getCarryMode() {
        return carryMode;
    }

    /**
     * The carry's block (the KAOS auto): sends the arm from its rest spot to blockDeg past it, where it closes the track's entrance, so the elements the intake holds stay in its mouth. Refused (false)
     * when the pusher is missing, faulted, moving or busy. Unlike {@link #requestPollenReadyNow} it does not look at what the track reads (the elements are not on the track).
     */
    public boolean requestCarryBlock(double blockDeg, String why) {
        String no = pusher == null || !pusher.isCalibrated() ? "the pusher is missing or not calibrated" : pusher.isStalled() ? "the pusher is faulted"
                : launchQueued || salvoActive || rejectActive || partialStage != 0 ? "the robot is busy" : pusherCheck != null && pusherCheck.isActive() ? "a pusher check runs"
                : !pusher.isStopped() ? "the pusher is moving" : null;
        if (no != null) return false;
        return armToPastHold(blockDeg, "CARRY BLOCK", why);
    }

    /**
     * The arm to deg past the nearest HOLD (the frame's 0, NOT the -25 rest spot; 2026-12-13: the carry block was measured from the rest spot, so 90 stopped at 65 past HOLD), a position move. Refused
     * (false) when the pusher is missing, faulted, moving or busy; the caller retries. Used by the carry block (KAOS Pass) and the open track of Supremo's quick blind pick (S_QP_ARM_DEG).
     */
    public boolean requestArmPastHold(double deg, String why) {
        String no = pusher == null || !pusher.isCalibrated() ? "the pusher is missing or not calibrated" : pusher.isStalled() ? "the pusher is faulted"
                : launchQueued || salvoActive || rejectActive || partialStage != 0 ? "the robot is busy" : pusherCheck != null && pusherCheck.isActive() ? "a pusher check runs"
                : !pusher.isStopped() ? "the pusher is moving" : null;
        if (no != null) return false;
        return armToPastHold(deg, "ARM MOVE", why);
    }

    private boolean armToPastHold(double deg, String tag, String why) {
        double now = (pusher.getUnwrappedTicks() - pusher.getNearestHoldTicks()) * 360.0 / Pusher.TICKS_PER_REV;
        pusher.startPositionMove(pusher.getNearestHoldTicks() + deg * Pusher.TICKS_PER_REV / 360.0, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
        RunLog.event(String.format(Locale.US, "%s: the arm goes from %.1f to %.0f deg past the HOLD (%s; %s)", tag, now, deg, heldText(), why));
        return true;
    }

    /** The carry's end: the arm back (reversing) to the rest spot it left, so the next gather finds the track open. Refused (false) when the pusher is missing, faulted, moving or busy. */
    public boolean requestCarryUnblock(String why) {
        String no = pusher == null || !pusher.isCalibrated() ? "the pusher is missing or not calibrated" : pusher.isStalled() ? "the pusher is faulted"
                : launchQueued || salvoActive || rejectActive || partialStage != 0 ? "the robot is busy" : !pusher.isStopped() ? "the pusher is moving" : null;
        if (no != null) return false;
        double now = pusher.getAnglePastRestDeg();
        pusher.startPositionMove(pusher.getNearestRestTicks(), MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
        RunLog.event(String.format(Locale.US, "CARRY UNBLOCK: the arm goes back from %.1f deg to the rest spot (%s)", now, why));
        return true;
    }

    /**
     * THE INTAKE JAM KICK (2026-12-10, user; built, NOT run): in delaySec from now the intake runs OUT at power (full speed, -1.0) for kickSec, then goes back to whatever it was doing (IN in the
     * autos). It wins over the always-IN intake and the flower's forced IN; under manual load control the feed wheel stands still while it runs. The intake current is logged when it is
     * scheduled, when it starts and checkAfterSec after it ends (to learn what a jam reads and whether the kick freed it). The auto drives on meanwhile: nothing waits for it.
     */
    public void scheduleIntakeKick(double delaySec, double kickSec, double power, double checkAfterSec, String why) {
        long now = Clock.nanoTime();
        kickStartNs = now + (long) (delaySec * 1e9);
        kickEndNs = kickStartNs + (long) (kickSec * 1e9);
        kickCheckNs = kickEndNs + (long) (checkAfterSec * 1e9);
        kickPower = power;
        kickPending = true;
        kickActive = false;
        kickCheckPending = true;
        kickWhy = why;
        RunLog.event(String.format(Locale.US, "INTAKE KICK scheduled (%s): in %.2f s, OUT at %.2f for %.2f s; intake %.2f A now (%s)", why, delaySec, power, kickSec, intakeAmpsNow(), heldText()));
    }

    /**
     * THE PARTIAL SALVO (2026-12-10, user: Daryl launches "just 2 pollen" from the flower and keeps 2 for a mixed salvo; built, NOT run): with the flywheel at its (pollen) speed, the arm moves forward
     * just past the predicted exit of the n-th element of a four-pollen load (MixedSalvo.predictedExitDeg + MARGIN_DEG, the mixed salvo's group stop and its fast moves), then goes BACK to the HOLD it
     * started from. The arm only pushes forward, so the elements behind the n-th stay at the front of the track and the back of the track is free for what comes in next. Refused unless the arm rests at a
     * HOLD and nothing else runs. The intake and the feed wheel go on as they are.
     */
    public void requestPartialLaunch(int n) {
        String why = flywheel == null || pusher == null ? "needs the flywheel and the pusher" : !pusher.isCalibrated() ? "the pusher is not calibrated" : pusher.isStalled() ? "the pusher is faulted"
                : partialStage != 0 ? "a partial salvo is already running" : launchQueued || salvoActive || rejectActive ? "the robot is busy" : n < 1 || n > 3 ? "n must be 1 to 3" : null;
        if (why != null) {
            RunLog.event("PARTIAL SALVO refused (" + why + ")");
            return;
        }
        if (pusherCheck != null && pusherCheck.isActive()) pusherCheck.abort("a partial salvo was requested");
        partialN = n;
        partialHomed = false;
        partialStage = 1;
        partialT0 = RunLog.seconds();
        partialStageT0 = partialT0;
        RunLog.event(String.format(Locale.US, "PARTIAL SALVO of %d requested: flywheel %.0f of %.0f ticks/s, arm %.1f deg past the HOLD (%s)", n, flywheel.getFilteredVelocity(), lastSetpoint, pusher.getAnglePastHoldDeg(), heldText()));
    }

    /** True once the partial salvo's forward move has the arm past the n-th element's predicted exit + marginDeg: the n are out, the arm only stops and goes back (time review, 2026-12-10). */
    public boolean isPartialOut(double marginDeg) {
        if (partialStage != 2 || pusher == null) return partialStage == 3;
        double past = (pusher.getUnwrappedTicks() - partialHoldTicks) * 360.0 / Pusher.TICKS_PER_REV;
        double release = MixedSalvo.predictedExitDeg(fourPollen(), partialN - 1) + marginDeg;
        boolean out = past >= release;
        if (out && !partialOutLogged) {
            partialOutLogged = true;
            RunLog.event(String.format(Locale.US, "PARTIAL SALVO element %d out: the arm is %.0f deg past the HOLD, past its predicted exit + %.0f (%.0f); the auto moves on while the arm stops and goes back", partialN, past, marginDeg, release));
        }
        return out;
    }

    /** As launchPartial(n), ending as soon as the n-th element is out (isPartialOut), not when the forward move has stopped. NaN: launchPartial(n). */
    public Action launchPartial(int n, double releaseMarginDeg) {
        if (Double.isNaN(releaseMarginDeg)) return launchPartial(n);
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestPartialLaunch(n);
                }
                if (isPartialOut(releaseMarginDeg)) return false;
                return partialStage == 1 || partialStage == 2;
            }
        };
    }

    /** True while a partial salvo runs (requestPartialLaunch). */
    public boolean isPartialActive() {
        return partialStage != 0;
    }

    /** Action: a partial salvo of n elements; finishes when the forward move is done (the 2 out): the arm goes back to the HOLD (the mixed salvo's fast move) while the robot drives on (user, 2026-12-10). */
    public Action launchPartial(int n) {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestPartialLaunch(n);
                }
                return partialStage == 1 || partialStage == 2;
            }
        };
    }

    /**
     * The next launch assumes this load (first out first, for example "PPNN") instead of the track sensors' reading (2026-12-10, Daryl's mixed salvo after the partial salvo and the nectar pickup):
     * a mixed load is launched as a MIXED SALVO in that order. Used once; null clears it.
     */
    public void setAssumedLoad(String letters) {   // set it early (Daryl: before the nectar swoop): the load type follows its first element from then on
        setAssumedLoad(letters, false);
    }

    /**
     * As setAssumedLoad, and with checkWithSensors the track sensors' steady reading REPLACES the assumption when it is clear (user, 2026-12-10: "trust the sensors"): read once, just before the arm
     * leaves the HOLD for the launch (requestAssumedReadyNow, or the launch itself), as the arm's own move disturbs the sensors after that. A mixed reading is launched in the order read, all pollen as a
     * pollen sweep, all nectar as a nectar sweep; an empty, unknown or changing reading keeps the assumption.
     */
    public void setAssumedLoad(String letters, boolean checkWithSensors) {
        assumedLoad = letters;
        assumedCheck = checkWithSensors && letters != null;
        RunLog.event("ASSUMED LOAD for the next launch: " + (letters == null ? "none (the sensors decide)" : letters + (assumedCheck ? ", CHECKED against the track sensors before the launch" : "")));
    }

    /** setAssumedLoad with the sensor check: reads the sensors once and makes the assumed load what they read when the reading is clear. */
    private void checkAssumedLoad(String when) {
        if (!assumedCheck || assumedLoad == null) return;
        assumedCheck = false;
        boolean valid = counter != null && counter.isValid();
        String sensed = valid ? counter.sensedLetters() : "";
        boolean steady = valid && (trackerOn ? tracker.isSteady() : sensed.equals(steadyLetters));
        String read = steady ? steadyLetters : "";
        String why;
        String use;
        if (!valid) {
            use = assumedLoad;
            why = "no valid track sensors: the ASSUMPTION is kept";
        } else if (!steady) {
            use = assumedLoad;
            why = "the reading is changing (steady " + (steadyLetters.isEmpty() ? "-" : steadyLetters) + ", now " + (sensed.isEmpty() ? "-" : sensed) + "): the ASSUMPTION is kept";
        } else if (read.isEmpty() || !read.matches("[PN]+")) {
            use = assumedLoad;
            why = "the reading " + (read.isEmpty() ? "is empty" : read + " is not all P/N") + ": the ASSUMPTION is kept";
        } else {
            use = read;
            why = read.equals(assumedLoad) ? "the sensors AGREE" : "the sensors DISAGREE: their reading is used" + (isMixedLetters(read) ? " (a mixed salvo in that order)" : read.indexOf('N') < 0 ? " (a pollen sweep)" : " (a nectar sweep)");
        }
        RunLog.event(String.format(Locale.US, "LOAD CHECK %s: assumed %s, sensors read %s (stack %s) -> %s; %s", when, assumedLoad, sensed.isEmpty() ? "-" : sensed, valid ? counter.slotsCompact() : "-", use, why));
        assumedLoad = use;
    }

    private void updatePartial() {
        if (partialStage == 0 || pusher == null) return;
        double now = RunLog.seconds();
        if (partialStage == 1) {
            boolean inBand = flywheel != null && flywheel.isInLaunchBand();
            if (!pusher.isStopped()) return;
            double past = pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
            if (!partialHomed && !pollenReadyActive && past > Pusher.HOLD_TOLERANCE_DEG && past <= REHOME_MAX_PAST_DEG) {   // only PAST the HOLD: short of it the forward target (from the nearest HOLD) is right as it is (time review)
                // the arm rests off the HOLD (a pusher check left it there): back to the HOLD first, so the forward move counts from where the elements really are (review, 2026-12-10)
                partialHomed = true;
                pusher.startPositionMove(pusher.getNearestRestTicks(), MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER, MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
                RunLog.event(String.format(Locale.US, "PARTIAL SALVO: the arm rests %.1f deg from the HOLD; back to the HOLD first", past));
                return;
            }
            if (!partialHomed && !pollenReadyActive && past > REHOME_MAX_PAST_DEG) {
                partialHomed = true;
                RunLog.event(String.format(Locale.US, "PARTIAL SALVO: the arm rests %.0f deg past the HOLD, too far to reverse (more than %.0f); the forward move counts from the nearest HOLD", past, REHOME_MAX_PAST_DEG));
            }
            if (inBand || now - partialStageT0 >= PARTIAL_BAND_WAIT_SEC) {
                partialHoldTicks = pusher.getNearestHoldTicks();
                pollenReadyActive = false;
                partialOutLogged = false;
                double deg = MixedSalvo.predictedExitDeg(fourPollen(), partialN - 1) + MixedSalvo.MARGIN_DEG;
                pusher.startPositionMove(partialHoldTicks + deg * Pusher.TICKS_PER_REV / 360.0, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                        MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
                partialStage = 2;
                partialStageT0 = now;
                RunLog.event(String.format(Locale.US, "PARTIAL SALVO forward to %.0f deg past the HOLD (element %d's predicted exit + %.0f): flywheel %.0f of %.0f ticks/s%s", deg, partialN, MixedSalvo.MARGIN_DEG,
                        flywheel.getFilteredVelocity(), lastSetpoint, inBand ? "" : " (NOT in the band: waited " + PARTIAL_BAND_WAIT_SEC + " s)"));
            }
        } else if (partialStage == 2) {
            boolean late = now - partialStageT0 >= PARTIAL_MOVE_MAX_SEC;
            if (!pusher.isPositionMoveActive() || late) {
                RunLog.event(String.format(Locale.US, "PARTIAL SALVO %s at %.1f deg past the HOLD after %.2f s; back to the HOLD", late ? "move TIMED OUT" : "forward done",
                        (pusher.getUnwrappedTicks() - partialHoldTicks) * 360.0 / Pusher.TICKS_PER_REV, now - partialStageT0));
                pusher.startPositionMove(partialHoldTicks, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER, MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
                partialStage = 3;
                partialStageT0 = now;
            }
        } else if (partialStage == 3) {
            boolean late = now - partialStageT0 >= PARTIAL_MOVE_MAX_SEC;
            if (!pusher.isPositionMoveActive() || late) {
                partialStage = 0;
                launchedTotal += partialN;
                RunLog.event(String.format(Locale.US, "PARTIAL SALVO done%s: %d launched, the arm %.1f deg from the HOLD, %.2f s in all (%s)", late ? " (the return TIMED OUT)" : "", partialN,
                        pusher.getAnglePastHoldDeg(), now - partialT0, heldText()));
            }
        }
    }

    /** The intake current as of its last refresh (0 while it is off; NaN without an intake). */
    public double intakeAmpsNow() {
        return intake != null ? intake.getCachedCurrentAmps() : Double.NaN;
    }

    /** See NECTAR_DELTA_A (2026-12-09 late). */
    public void setNectarDeltaByDistance(boolean on) {
        nectarDeltaByDistance = on;
        RunLog.event(on ? String.format(Locale.US, "SETUP nectar speed by distance: +%.1f + %.2f x distance (in), kept between %.0f and %.0f ticks/s (about +%.0f at 30 in, +%.0f at 45 in, +%.0f at 60 in)",
                NECTAR_DELTA_A, NECTAR_DELTA_PER_IN, NECTAR_DELTA_MIN, NECTAR_DELTA_MAX, nectarDeltaAt(30.0), nectarDeltaAt(45.0), nectarDeltaAt(60.0))
                : String.format(Locale.US, "SETUP nectar speed: flat +%.0f ticks/s", NECTAR_SPEED_DELTA));
    }

    /** The ticks/s a nectar adds to the pollen speed at this distance to the cell: the distance fit where allowed, else the flat NECTAR_SPEED_DELTA. */
    public double nectarDeltaAt(double distanceIn) {
        if (!nectarDeltaByDistance || Double.isNaN(distanceIn) || distanceIn <= 0.0) return NECTAR_SPEED_DELTA;
        return Math.max(NECTAR_DELTA_MIN, Math.min(NECTAR_DELTA_MAX, NECTAR_DELTA_A + NECTAR_DELTA_PER_IN * distanceIn));
    }

    /** See manualLoadControl (the competition TeleOp, 2026-12-09 late). */
    public void setManualLoadControl(boolean on) {
        manualLoadControl = on;
        RunLog.event("SETUP manual load control " + (on ? "ON: no fifth-element outtake, no load keeper actions, intake IN unless the operator outtakes, the feed wheel forward only with the intake IN, "
                + "the arm at HOLD until a launch (no nectar wait, no pre-ready; the pusher checks stay)" : "off"));
    }

    public boolean isManualLoadControl() {
        return manualLoadControl;
    }

    /**
     * True lets {@link LoadKeeper} act (the competition TeleOp, 2026-12-05): the arm waits 30 deg forward of the HOLD while a nectar is in the track, the intake stops when the track is full by width, and a fourth element that
     * does not fit is cleared by itself. False, the default, leaves all three out (autos, tuners).
     */
    public void setLoadKeeperAllowed(boolean allowed) {
        keeperAllowed = allowed;
    }

    /** True re-reads a mixed load after the launch-ready move (RECHECK_AFTER_READY; the competition TeleOp asks). */
    public void setReadyRecheckAllowed(boolean allowed) {
        readyRecheckAllowed = allowed;
    }

    /** True runs the beam break thread and logs its count (BEAM_THREAD_ENABLED is the master switch; the competition TeleOp asks). Nothing acts on it. */
    public void setBeamThreadAllowed(boolean allowed) {
        beamThreadAllowed = allowed;
    }

    /** True logs the CS1 full flag (see CS1_FLAG_IGNORE_AFTER_SEC; the competition TeleOp asks). Nothing acts on it. */
    public void setFullFlagLogAllowed(boolean allowed) {
        cs1FlagAllowed = allowed;
    }

    /** True while a mixed salvo runs (its arm moves stop at the type changes, so the pusher is not moving all the time). */
    public boolean isMixedSalvoActive() {
        return mixedActive;
    }

    /** The load string the track sensors have read steadily, first out first (P, N, ?, A), for the screen and the log. */
    public String getSteadyLoadLetters() {
        return steadyLetters;
    }

    /** A load string that is mixed: at least one pollen and one nectar (a ? counts as a nectar only when a definite N or P is also there), no pusher arm in it. */
    private static boolean isMixedLetters(String l) {
        if (l.length() < 2 || l.indexOf('A') >= 0) return false;
        boolean p = l.indexOf('P') >= 0, n = l.indexOf('N') >= 0;
        return p && n;
    }

    private static List<FlywheelPosition.Element> loadFromLetters(String letters) {
        return MixedSalvo.fromLetters(letters);
    }

    /** Builds whichever mechanisms the hardware configuration contains. */
    public static Mechanisms fromHardware(HardwareMap hardwareMap, Pusher.Reference pusherReference) {
        return fromHardware(hardwareMap, pusherReference, true);
    }

    /**
     * As above; with commandRampAtInit false the ramp is not commanded when built (the competition TeleOp: G403 allows no powered movement in the
     * transition, and an auto may leave the ramp stuck or deployed). Call {@link #stowRampAtStart()} at Start.
     */
    public static Mechanisms fromHardware(HardwareMap hardwareMap, Pusher.Reference pusherReference, boolean commandRampAtInit) {
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        Flywheel flywheel = hardwareMap.tryGet(DcMotorEx.class, "fly_motor_enc") != null ? new Flywheel(hardwareMap) : null;
        Pusher pusher = hardwareMap.tryGet(DcMotorEx.class, "gate") != null
                ? new Pusher(hardwareMap, pusherReference) : null;
        Ramp ramp = hardwareMap.tryGet(Servo.class, "depolLeft") != null
                && hardwareMap.tryGet(Servo.class, "depolRight") != null ? new Ramp(hardwareMap, commandRampAtInit) : null;
        ElementCounter counter = ElementCounter.tryCreate(hardwareMap);
        EntryCounter entries = EntryCounter.tryCreate(hardwareMap);   // CS5 at the intake: null while EntryCounter.CS5_PRESENT is false (off since 2026-12-06); when on, it counts and logs
        FlywheelPosition flywheelPosition = FlywheelPosition.tryCreate(hardwareMap);   // null without the servo
        if (flywheelPosition != null && commandRampAtInit) flywheelPosition.set(FlywheelPosition.Element.POLLEN);   // the autos and the tuners: held from INIT, like the ramp (the TeleOp commands it at Start)
        Mechanisms m = new Mechanisms(intake, flywheel, pusher, ramp, counter, entries, flywheelPosition);
        m.beamBreak = BeamBreak.tryCreate(hardwareMap);   // the beam break in the intake's second stage: counted and recorded only
        m.feedWheel = FeedWheel.tryCreate(hardwareMap);   // the feed wheel under CS1: runs with the intake in every opmode that uses the mechanisms
        m.beamThread = BEAM_THREAD_ENABLED && m.beamBreak != null ? BeamThread.tryCreate(hardwareMap, BEAM_THREAD_POLL_MS) : null;   // built, not started: update() starts it for an opmode that asked (setBeamThreadAllowed)
        return m;
    }

    public String describe() {
        return "intake " + (intake != null) + ", flywheel " + (flywheel != null)
                + ", pusher " + (pusher != null) + ", ramp " + (ramp != null) + ", element counter " + (counter != null) + ", flywheel position servo " + (flywheelPosition != null) + ", beam break " + (beamBreak != null) + ", feed wheel " + (feedWheel != null);
    }

    // ---- commands ----

    public void setIntakeRequested(boolean requested) {
        intakeRequested = requested;
        intakeStoppedByFull = false;
    }

    /** Flip the intake on or off (the operator's toggle). A stow leaves it on if it was toggled on. */
    public void toggleIntake() {
        intakeRequested = !intakeRequested;
        RunLog.event("COMMAND intake toggle -> " + (intakeRequested ? "ON" : "off") + " (" + heldText() + ")");
    }

    /**
     * True (TeleOp - Competition): the intake is ALWAYS IN (user, 2026-11-06), whatever the element count and the pusher lock say; only a reject and the operator's
     * {@link #setManualOuttake} (OUT) run it OUT (a pusher calibration sweep still holds it off); the toggle and AUTO_STOP_INTAKE_AT_FULL are not used. {@link #setManualIntake} (the right
     * trigger) no longer changes the intake: it unlocks a locked pusher. False (the default, as in the autos):
     * the toggle and the ramp decide, and a full robot stops the intake.
     */
    public void setIntakeAlwaysOn(boolean on) {
        intakeAlwaysOn = on;
    }

    /** Hold: the intake runs IN whatever the count says (only with {@link #setIntakeAlwaysOn}). The outtake wins if both are held. */
    public void setManualIntake(boolean requested) {
        // forcing the intake IN while the pusher is locked unlocks it, so the pollen can actually go into the rotary transport (the automatic lock stays off while it is held)
        if (requested && !manualIntake && (lockState == LockState.LOCKED || lockState == LockState.LOCKING) && pusher != null) {
            unlockForIntake = true;
            beginUnlock("the operator forced the intake IN");
        }
        manualIntake = requested;
    }

    public void setManualOuttake(boolean requested) {
        manualOuttake = requested;
        if (requested != prevManualOuttake) {
            prevManualOuttake = requested;
            RunLog.event("COMMAND manual outtake " + (requested ? "held" : "released"));
        }
    }

    /** Queue a salvo (rule 3). */
    /**
     * The driver's launch while the target lock is not yet ALIGNED (2026-12-09, user; built, NOT run): the launch is queued now, so the launch gate (or the pollen-only flag), the servo, the flywheel's band and a mixed
     * salvo's ready move all go on while the robot turns; only the salvo's start waits for {@link #releaseLaunchStart}. {@link #cancelHeldLaunch} drops it (the lock released or not aligned in time). An element that
     * breaks the beam after the load was fixed sends the load back to the gate (it would otherwise be launched with the wrong settings).
     */
    public void requestLaunchHeld() {
        if (startHeld && launchQueued) return;   // pressed again while held: the held launch stands
        boolean was = launchQueued || salvoActive;
        requestLaunch();
        if (!was && launchQueued && !salvoActive) {
            startHeld = true;
            startHeldClock.reset();
            decidedAtBlocks = gatePending ? -1L : beamBlocks;
            RunLog.event("LAUNCH START HELD until the lock is ALIGNED: the load, the servo and the flywheel get ready meanwhile");
        }
    }

    /** The lock is ALIGNED: the held launch may start (as soon as the load, the servo and the flywheel are ready). */
    public void releaseLaunchStart(String why) {
        if (!startHeld) return;
        startHeld = false;
        launchTimer.reset();   // the flywheel's band wait has its full LAUNCH_TIMEOUT_SEC from here
        RunLog.event(String.format(Locale.US, "LAUNCH START released after %.2f s: %s (%s)", startHeldClock.seconds(), why,
                gatePending ? String.format(Locale.US, "the launch gate still waits, %.2f s so far", gateClock.seconds()) : "the load was fixed " + (sumGateCheck.isEmpty() ? "at the press" : "(" + sumGateCheck + ")")));
    }

    /** Drops a held launch that has not started (the driver's lock released, or not aligned in time). */
    public void cancelHeldLaunch(String why) {
        if (!startHeld) return;
        startHeld = false;
        if (!launchQueued || salvoActive) return;
        launchQueued = false;
        gatePending = false;
        pollenFastLaunch = false;
        if (keeperAllowed && FIRM_HOLD_ENABLED && readyTried && queuedMixed != null && !pusher.isGaveUp() && !pusher.isStalled()) beginFirmHold(false, "the held launch was dropped after the arm went to the launch-ready angle");
        if (aimApproach) {
            aimApproach = false;
            approachReturnPending = true;   // the arm goes back to the HOLD once it is still
        }
        queuedMixed = null;
        RunLog.event(String.format(Locale.US, "LAUNCH dropped after %.2f s held: %s", startHeldClock.seconds(), why));
    }

    private static List<FlywheelPosition.Element> fourPollen() {
        List<FlywheelPosition.Element> four = new ArrayList<>();
        for (int k = 0; k < 4; k++) four.add(FlywheelPosition.Element.POLLEN);
        return four;
    }

    public boolean isLaunchStartHeld() {
        return startHeld;
    }

    /** A held launch whose load was fixed has seen a new element enter: the load is fixed again (the gate, or the pollen-only flag once CS1 has read it). */
    private void redecideHeldLoad(String why) {
        RunLog.event(String.format(Locale.US, "LAUNCH LOAD fixed again: %s while the start was held (%s)", why, heldText()));
        queuedMixed = null;
        pollenFastLaunch = false;
        carriedUsed = "";
        gateLogged = false;
        gateActiveSec = 0.0;
        gateLastT = Double.NaN;
        sumGateCheck = "";
        gateClock.reset();
        sumGateSec = Double.NaN;
        gatePending = LAUNCH_GATE_ENABLED && keeperAllowed && !forcedNectar && LoadTracker.ENABLED && counter != null && counter.isValid();
        decidedAtBlocks = -1L;
    }

    public void requestLaunch() {
        if (flywheel == null || pusher == null) {
            notice("Launch ignored: needs the flywheel and the pusher.");
            return;
        }
        if (pusher.isStalled()) {
            notice("Launch ignored: the pusher is faulted.");
            return;
        }
        if (pusherCheck != null && pusherCheck.isActive()) pusherCheck.abort("a launch was requested");
        if (launchQueued || salvoActive) {
            RunLog.event("COMMAND launch ignored: " + (launchQueued ? "already queued" : "salvo running"));
            return;
        }
        pollenFastLaunch = false;
        startHeld = false;
        aimApproach = false;
        if (rejectActive) {
            // the operator's way out of a jam in the other direction (there are no pusher faults): a launch cancels a running reject
            RunLog.event("COMMAND launch cancels the reject");
            rejectActive = false;
            pusher.cancelMove();
        }
        if (pendingRejectAfterUnlock) {
            // a reject waiting for the unlock is cancelled the same way (left set, it would go off at the next unlock, long after)
            RunLog.event("COMMAND launch cancels the reject waiting for the unlock");
            pendingRejectAfterUnlock = false;
        }
        launchQueued = true;
        readyTried = false;
        readyMoving = false;
        recheckPending = false;
        if (firmHold) {
            firmHold = false;
            RunLog.event("FIRM HOLD dropped: a launch was requested");
        }
        queuedMixed = null;
        queuedFromAssumed = false;
        gateLogged = false;
        gateActiveSec = 0.0;
        gateLastT = Double.NaN;
        sumGateCheck = "";
        gateClock.reset();
        sumReqClock.reset();
        sumGateSec = Double.NaN;
        carriedUsed = "";
        gatePending = LAUNCH_GATE_ENABLED && keeperAllowed && !forcedNectar && LoadTracker.ENABLED && counter != null && counter.isValid();
        sumFlag = counter != null && counter.isValid() ? pollenFlag.describe(RunLog.seconds()) : "";
        if (gatePending && pollenFastUsable() && pollenFlag.state(RunLog.seconds()) == PollenOnlyFlag.State.ALL_POLLEN) {
            gatePending = false;
            resolvePollenOnly("at the press");
        } else if (gatePending) {
            RunLog.event(String.format(Locale.US, "LAUNCH GATE: the load is fixed when the tracker is firm (now %s, kinds %s, %s, %d element(s) not firm), at most %.1f s of running tracker", tracker.decided().isEmpty() ? "-" : tracker.decided(), tracker.kinds().isEmpty() ? "-" : tracker.kinds(), tracker.isSteady() ? "count settled" : "count NOT settled", tracker.unfirmCount(), LAUNCH_GATE_MAX_SEC));
        } else if (assumedLoad != null) {
            // an auto's assumed load (setAssumedLoad, 2026-12-10): the order is known; with the sensor check, the sensors' clear reading replaces it (checked here unless it was before the early ready move)
            checkAssumedLoad("at the launch");
            if (assumedLoad.matches("P+") || assumedLoad.matches("N+")) {
                nectarLoad = assumedLoad.charAt(0) == 'N';
                RunLog.event("LOAD " + assumedLoad + " is one kind: one sweep at the " + (nectarLoad ? "NECTAR" : "POLLEN") + " position and speed");
            } else if (mixedUsableAtLaunch() && isMixedLetters(assumedLoad)) {   // computed now, not the copy update() refreshes: the aim can end and the launch be asked in the same loop as setMixedSalvoAllowed(true) (review, 2026-12-10)
                queuedMixed = assumedLoad;
                queuedFromAssumed = true;
                nectarLoad = assumedLoad.charAt(0) != 'P';
                RunLog.event("MIXED SALVO of the load " + assumedLoad + " (the sensors read " + (counter != null && counter.isValid() ? counter.sensedLetters() : "-") + ")");
            } else {
                RunLog.event("ASSUMED LOAD " + assumedLoad + " not used: " + (mixedUsableAtLaunch() ? "it is not mixed" : "mixed salvos are not usable here (setMixedSalvoAllowed, nectar mode, the servo)"));
            }
            assumedLoad = null;
        } else if (!forcedNectar && mixedUsableNow && isMixedLetters(steadyLetters)) {
            if (counter != null && counter.isValid() && (trackerOn ? tracker.isSteady() : counter.sensedLetters().equals(steadyLetters))) queuedMixed = steadyLetters;
            else RunLog.event("MIXED SALVO not used: the sensors' reading is changing (steady " + steadyLetters + ", now " + (counter != null && counter.isValid() ? (trackerOn ? "tracker count not settled, sensors " : "") + counter.sensedLetters() : "NOT READ") + "): launched in one sweep as before");
        }
        bandWaitLogged = false;
        launchTimer.reset();
        RunLog.event(String.format(Locale.US, "COMMAND launch queued: flywheel %.0f of %.0f ticks/s, %s",
                flywheel.getFilteredVelocity(), lastSetpoint, heldText()));
    }

    // ---- the pusher lock ----

    public boolean isPusherLocked() {
        return lockState == LockState.LOCKED;
    }

    // the preload (2026-12-10, user; Daryl): the feed wheel still until the next salvo begins, and the next salvo's load assumed instead of counted. Built, not run.
    private boolean feedWheelStillUntilSalvo = false;
    private String nextSalvoLoad = null;

    /** Stops the feed wheel until the next salvo begins (the preload: the wheel pushed the 4 pollen against the arm at the ready angle). */
    public void holdFeedWheelUntilSalvo(String why) {
        feedWheelStillUntilSalvo = true;
        RunLog.event("FEED WHEEL stands still until the next salvo begins (" + why + ")");
    }

    /** Ends {@link #holdFeedWheelUntilSalvo} early (Supremo's gather full guard letting go, 2026-12-11; built, not run). */
    public void releaseFeedWheelHold(String why) {
        if (!feedWheelStillUntilSalvo) return;
        feedWheelStillUntilSalvo = false;
        RunLog.event("FEED WHEEL hold ended before the salvo (" + why + ")");
    }

    /** The next salvo's load, ASSUMED (pollen letters, first out first, for example "PPPP"): its count and predicted exits, whatever the track sensors read. Used once; null or "" clears it. */
    public void setNextSalvoLoad(String letters, String why) {
        nextSalvoLoad = letters == null || letters.isEmpty() ? null : letters.toUpperCase(Locale.US);
        if (nextSalvoLoad != null && !nextSalvoLoad.matches("P+")) {
            RunLog.event("NEXT SALVO LOAD " + nextSalvoLoad + " refused: pollen only (the sensors decide)");
            nextSalvoLoad = null;
            return;
        }
        RunLog.event("NEXT SALVO LOAD " + (nextSalvoLoad == null ? "none (the sensors decide)" : nextSalvoLoad + " ASSUMED, not counted (" + why + ")"));
    }

    /** False stops the feed wheel whatever the intake does (the Intake Count Study's D-pad); true (the default) lets it follow the intake. */
    public void setFeedWheelEnabled(boolean on) {
        feedWheelEnabled = on;
    }

    /**
     * Ask for the pusher lock (the TeleOp: a target lock or a Hive Dash is on, only with TeleOpCompetition.LAUNCH_READY_IN_TELEOP; the autos ask through requestLaunchReady) or let it go. The lock goes to the launch-ready angle
     * (Pusher.LAUNCH_READY_DEG, 141) from wherever the arm rests, whatever the count says (even 0), unless wantedLockRefusal says otherwise (a salvo, a launch or a reject, a jam or a fault); when the request has been off for
     * LOCK_RELEASE_DELAY_SEC the arm goes back to HOLD (a salvo releases it by itself). Call every loop.
     */
    public void setPusherLockWanted(boolean wanted) {
        if (wanted != lockWanted) {
            lockWanted = wanted;
            wantedRefusalLogged = "";
            lockFailures = 0;   // a new request (or its end): the lock may be tried again
            lockWantedOffClock.reset();
            RunLog.event("PUSHER LOCK request " + (wanted ? "ON (target lock or Hive Dash)" : "off") + " (" + heldText() + ", lock " + lockCode() + ")");
        }
    }

    /** For the sample rows: - / locking / LOCKED / unlocking. */
    private String lockCode() {
        return lockState == LockState.NONE ? "-" : lockState == LockState.LOCKED ? "LOCKED" : lockState.name().toLowerCase(Locale.US);
    }

    private String lockText() {
        if (pusher == null) return "no pusher";
        switch (lockState) {
            case LOCKING: return "locking (the arm is moving across the entrance)";
            case LOCKED: return "LOCKED: the arm blocks the entrance, the count is frozen, the intake is off; a launch goes from here, a reject unlocks first";
            case UNLOCKING: return "unlocking";
            default: return PUSHER_LOCK_ENABLED ? "off (locks during a target lock or a Hive Dash)" : "off (the lock is disabled)";
        }
    }

    /** Why the arm cannot be moved to the lock now, or null. */
    private String lockRefusal(boolean fromRestingArm) {
        if (pusher == null || !pusher.isCalibrated()) return "the pusher is missing or not calibrated";
        if (counter == null) return "there is no element counter";
        if (partialStage != 0 || launchQueued || salvoActive || rejectActive || manualOuttake || manualCalibration || rehoming) return "the robot is busy";
        if (pusher.isStalled()) return "the pusher is faulted";
        // a move that gave up (a jam, or the timeout) leaves the arm where it stuck: a lock seek from there goes into the same jam, and with the count put back after a salvo that gave up
        // (salvoNotCompleted) FULL would start one after another; the next salvo or reject clears it
        if (pusher.isGaveUp()) return "the pusher gave up on its last move (a jam or the timeout): launch or reject first";
        if (LOCK_MAX_TRIES > 0 && lockFailures >= LOCK_MAX_TRIES) return "the lock failed " + lockFailures + " times: no more tries until a salvo, a reject or a new lock request";
        if (pusherCheck != null && (pusherCheck.isActive() || checkPending)) return "a pusher check is running or wanted";
        if (fromRestingArm) {
            // after a salvo the arm rests about 40 to 60 deg PAST a HOLD (SALVO_DEG 400 less a turn) until a pusher check parks it, and with the intake always IN the check is skipped ("did not read empty"):
            // the lock for FULL goes forward from wherever the arm rests (the 15:12 TeleOp: the lock never started because atHold() was false after every salvo)
            if (!pusher.isStopped()) return "the arm is moving";
            double past = pusher.getAnglePastHoldDeg();
            if (past < Math.min(0.0, Pusher.HOLD_REST_OFFSET_DEG) - Pusher.HOLD_TOLERANCE_DEG || past > Pusher.LAUNCH_READY_DEG + 40.0) return "the arm rests " + String.format(Locale.US, "%.0f", past) + " deg past a HOLD (the lock goes forward from -" + Pusher.HOLD_TOLERANCE_DEG + " to " + (Pusher.LAUNCH_READY_DEG + 40.0) + ")";
        } else if (!pusher.atHold()) {
            return "the arm is not at HOLD (it is " + String.format(Locale.US, "%.0f", pusher.getAnglePastHoldDeg()) + " deg past it)";
        }
        return null;
    }

    /** The pusher check was skipped because the robot did not read empty: reverse the arm to the HOLD behind it when it rests past HOLD (see REHOME_AFTER_SKIPPED_CHECK). */
    /** Mixed salvos usable right now (the same test update() makes for mixedUsableNow, computed at the call). */
    private boolean mixedUsableAtLaunch() {
        return MIXED_SALVO_ENABLED && mixedAllowed && mixed != null && NECTAR_MODE && useLaunchMap && !speedSetByOpMode && flywheelPosition != null && flywheelPosition.isConfigured();
    }

    private void startRehomeAfterSkippedCheck() {
        if (!REHOME_AFTER_SKIPPED_CHECK || pusher == null || !pusher.isCalibrated()) return;
        if (launchQueued || salvoActive || rejectActive || manualOuttake || manualCalibration || counterOverride) return;
        if (lockState != LockState.NONE || pusher.isStalled() || pusher.isGaveUp() || !pusher.isStopped()) return;
        double past = pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG); startUnlock reverses to it
        if (past <= Pusher.HOLD_TOLERANCE_DEG) return;   // at HOLD, or short of it (a reverse cannot help)
        if (past > REHOME_MAX_PAST_DEG) {
            RunLog.event(String.format(Locale.US, "PUSHER RE-HOME not done: the arm rests %.0f deg past HOLD, more than %.0f (a reverse that far could push elements out)", past, REHOME_MAX_PAST_DEG));
            return;
        }
        RunLog.event(String.format(Locale.US, "PUSHER RE-HOME: the check was skipped and the arm rests %.1f deg past HOLD (%s): reversing to HOLD", past, heldText()));
        pusher.startUnlock();
        rehoming = pusher.getState() == Pusher.State.SEEK;
        RunLog.event("PUSHER RE-HOME " + pusher.getLastCommand());
    }

    /**
     * Why the launch-ready lock asked for by a target lock or a Hive Dash cannot start now, or null (2026-11-19, user): ONLY a salvo (or a launch or reject, which are the same job), a jam or a fault, or a jog
     * of the pusher by hand. The arm's position, a pusher check, a re-home, a seek or a return in progress do not: they are stopped and the arm goes to the launch-ready position (stopPusherWorkForLock).
     */
    /**
     * (a) THE PUSHER CHECK STOPS FOR AN ELEMENT (2026-12-08, user; built, NOT run): a check (its look or its sweep) is aborted IN PLACE (the arm stays where it is, PusherCheck.abortInPlace) as soon as
     * CHECK_ABORT_KIND_READS reads on any track sensor have classified a pollen or a nectar since the check began, or the beam break has seen an element since then (CHECK_ABORT_ON_BEAM). The count could not
     * do it: the count is ignored while the check sweeps (the arm reads as an element), and the plain abort sent the arm forward to HOLD. The Hat Trick of 2026-12-08 19:11 (hub clock): the check after the preload
     * swept while the garden pollen came in (beam break 21.69 and 21.89 s, PP.. at 22.42 s); 2 reads, because two single pollen reads with the arm near CS4 were seen in 37 sweeps (12-05 to 12-08).
     */
    public static boolean CHECK_ABORT_ON_ELEMENT = true, CHECK_ABORT_ON_BEAM = true;
    public static int CHECK_ABORT_KIND_READS = 2;
    /**
     * (b) NO LAUNCH-READY LAP OVER A LOAD (2026-12-08, user; built, NOT run): the launch-ready lock is refused while a track sensor reads a pollen or a nectar and its forward move would carry the arm past
     * LOCK_GUARD_EXIT_DEG (the earliest exit of a lone element, 320 deg past a HOLD): that move would push the elements ahead of the arm into the flywheel. The arm stays where it is and the salvo launches them.
     * The Hat Trick of 2026-12-08 19:11: the arm rested 200 deg past a HOLD after the sweep, the lock seek went 233 deg forward with ..PP on the track, and both garden pollen left at 24.7 s on the way to the
     * launch spot. The normal lock from the HOLD (132 deg forward) does not pass 320 and is not affected.
     */
    public static boolean LOCK_GUARD_WITH_ELEMENTS = true;
    public static double LOCK_GUARD_EXIT_DEG = 320.0;
    private boolean checkWasActive = false;
    private long checkKindReadsAtStart = 0L;
    private int checkBeamAtStart = 0;

    /** (b): why the launch-ready lock would push the load out, or null. */
    private String lockLapRefusal() {
        if (!LOCK_GUARD_WITH_ELEMENTS || pusher == null || counter == null || !counter.isValid()) return null;
        String letters = counter.sensedLetters();
        if (letters == null || (letters.indexOf('P') < 0 && letters.indexOf('N') < 0)) return null;
        double travel = pusher.lockTravelDeg(Pusher.LAUNCH_READY_DEG);
        if (!pusher.forwardMovePassesDeg(travel, LOCK_GUARD_EXIT_DEG)) return null;
        return String.format(Locale.US, "the track reads %s and the lock's forward move (%.0f deg from %.1f deg past the HOLD) would pass the exit (%.0f deg): it would launch them; the arm stays and the salvo launches them",
                letters, travel, pusher.getAnglePastHoldDeg(), LOCK_GUARD_EXIT_DEG);
    }

    private String wantedLockRefusal() {
        if (pusher == null || !pusher.isCalibrated()) return "the pusher is missing or not calibrated";
        if (counter == null) return "there is no element counter";
        String lap = lockLapRefusal();
        if (lap != null) return lap;
        if (salvoActive || launchQueued || rejectActive) return "a salvo, a queued launch or a reject is running";
        if (manualCalibration) return "the pusher is being calibrated by hand";
        if (pendingRejectAfterUnlock) return "a reject is waiting for the unlock";
        if (pusher.isStalled()) return "the pusher is faulted";
        if (pusher.isGaveUp() || pusher.isJamUnresolved()) return "the pusher jammed or gave up on its last move: launch or reject first";
        if (LOCK_MAX_TRIES > 0 && lockFailures >= LOCK_MAX_TRIES) return "the lock failed " + lockFailures + " times: no more tries until a salvo, a reject or a new lock request";
        return null;
    }

    /** Stops what the pusher is doing (a pusher check, a re-home, a wait for the check) before the launch-ready lock takes it over. */
    private void stopPusherWorkForLock() {
        if (pusherCheck != null && pusherCheck.isActive()) pusherCheck.abort("the launch-ready lock is wanted (a target lock or a Hive Dash is on)");
        if (checkPending) {
            checkPending = false;
            RunLog.event("PUSHER CHECK cancelled: the launch-ready lock is wanted (a target lock or a Hive Dash is on)");
        }
        if (rehoming) {
            rehoming = false;
            RunLog.event("PUSHER RE-HOME stopped: the launch-ready lock is wanted");
        }
        pusher.cancelMove();
    }

    private void beginLock(String why) {
        counter.setFrozen(true);
        pusher.startLockNearest(Pusher.LAUNCH_READY_DEG);
        lockState = LockState.LOCKING;
        lockClock.reset();
        RunLog.event("PUSHER LOCK (" + why + "): " + heldText() + " | " + pusher.getLastCommand());
    }

    private void beginUnlock(String why) {
        pusher.startUnlock();
        lockState = LockState.UNLOCKING;
        lockClock.reset();
        RunLog.event("PUSHER UNLOCK (" + why + "): " + pusher.getLastCommand());
    }

    /** A salvo starts from the lock (400 deg less the lock angle: 259 from the launch-ready 141; the 90 deg preload lock, 310 deg, has no caller since 2026-12-07): the count follows the sensors again as the arm sweeps. */
    private void releaseLockForSalvo() {
        if (lockState == LockState.NONE) return;
        RunLog.event("PUSHER LOCK released by the salvo (the arm is " + String.format(Locale.US, "%.1f", pusher.getAnglePastHoldDeg()) + " deg past HOLD)");
        lockState = LockState.NONE;
        // the salvo can start before an unlock in progress has been seen to finish, so what that unlock was for is dropped here (or it would act at the next unlock)
        pendingRejectAfterUnlock = false;
        unlockForIntake = false;
        if (counter != null) counter.setFrozen(false);
        lockClock.reset();
    }

    private void updateLock(boolean full) {
        if (pusher == null || counter == null) return;
        if (!full && lockState == LockState.NONE) intakeStoppedByFull = false;
        switch (lockState) {
            case NONE:
                if (lockForFull() && !manualIntake && fullPreOutDone()) {   // no counter condition: the counter on CS1 to CS4 does not see every element (user, 2026-11-15)
                    String why = lockRefusal(true);
                    if (why == null) {
                        lockRefusalLogged = "";
                        beginLock("the robot is FULL (CS5 entry count)");
                    } else if (!why.equals(lockRefusalLogged)) {
                        lockRefusalLogged = why;
                        RunLog.event("PUSHER LOCK for FULL refused: " + why + " (the intake stays IN until the pusher is locked)");
                    }
                } else if (PUSHER_LOCK_ENABLED && lockWanted) {   // 2026-11-19 (user): no count condition, and nothing but a salvo or a jam keeps it off: the arm's position and a move in progress do not
                    String why = wantedLockRefusal();
                    if (why == null) {
                        wantedRefusalLogged = "";
                        stopPusherWorkForLock();
                        beginLock("a target lock or a Hive Dash is on");
                    } else if (!why.equals(wantedRefusalLogged)) {
                        wantedRefusalLogged = why;
                        RunLog.event("PUSHER LOCK for the target lock / Hive Dash refused: " + why);
                    }
                }
                break;
            case LOCKING:
                if (pusher.isStalled() || (pusher.getState() == Pusher.State.HOLD && pusher.isStopped())) {
                    if (pusher.isLocked()) {
                        RunLog.event(String.format(Locale.US, "PUSHER LOCKED at %.1f deg past HOLD after %.2f s (%s)", pusher.getAnglePastHoldDeg(), lockClock.seconds(), pusher.getLastResult()));
                        lockState = LockState.LOCKED;
                        lockClock.reset();
                        lockFailures = 0;
                    } else {
                        lockFailures++;
                        RunLog.event(String.format(Locale.US, "PUSHER LOCK FAILED (%d of at most %s): the arm rests at %.1f deg past HOLD (%s); the lock is off (the automatic lock tries again when the conditions hold, up to the limit)",
                                lockFailures, LOCK_MAX_TRIES > 0 ? String.valueOf(LOCK_MAX_TRIES) : "any number", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                        lockState = LockState.NONE;
                        counter.setFrozen(false);
                        lockClock.reset();
                    }
                }
                break;
            case LOCKED:
                // the request is over (the target lock was released or the dash ended without a launch): back to HOLD so the intake can take more. A queued launch or a salvo releases the lock itself.
                if (!lockWanted && !lockForFull() && lockWantedOffClock.seconds() >= LOCK_RELEASE_DELAY_SEC && !launchQueued && !salvoActive && !rejectActive) {
                    beginUnlock("the target lock or Hive Dash ended without a launch");
                }
                break;
            case UNLOCKING:
                if (PUSHER_LOCK_ENABLED && lockWanted && !lockForFull() && wantedLockRefusal() == null) {   // the request came back while the arm was reversing to HOLD: back to the launch-ready position
                    stopPusherWorkForLock();
                    beginLock("a target lock or a Hive Dash is on again, while the arm was unlocking");
                    unlockForIntake = false;
                    break;
                }
                if (pusher.isStalled() || (pusher.getState() == Pusher.State.HOLD && pusher.isStopped())) {
                    RunLog.event(String.format(Locale.US, "PUSHER UNLOCKED: the arm is %.1f deg past HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                    lockState = LockState.NONE;
                    counter.setFrozen(false, unlockForIntake);
                    lockClock.reset();
                    unlockForIntake = false;
                    if (pendingRejectAfterUnlock) {
                        pendingRejectAfterUnlock = false;
                        requestReject();
                    }
                }
                break;
            default:
                break;
        }
    }

    /** The TeleOp tells every loop whether an aim lock is held (the driver's target lock or a Hive Dash): the load type and the pre-ready position wait for it or for a full track. */
    public void setAimLockHeld(boolean held) {
        aimLockHeld = held;
    }

    /** The launch gate is over (the tracker is firm, or the wait ran out): fixes the load of this launch from the tracker. A settled count with both kinds is a mixed salvo (servo and speed follow each element).
     * Anything else is one sweep, at the NECTAR position and speed if any nectar was seen (the tracker, or the sensors while the count is unsettled), else at the pollen position.
     */
    /** CARRY_LOAD_AT_READY: the carried value when {@code now} is it with fewer than FULL_HOLD_DROP back elements missing (the front ones the same), else null. */
    private String carriedFor(String carried, String now) {
        if (!CARRY_LOAD_AT_READY || carried == null || carried.isEmpty() || now == null) return null;
        int missing = carried.length() - now.length();
        return missing > 0 && missing < FULL_HOLD_DROP && carried.startsWith(now) ? carried : null;
    }

    /**
     * KEEP NECTAR ON AN EMPTY READ (2026-12-08, user; built, NOT run): when the launch gate reads NO load (the tracker empty, no nectar seen) and the load type decided before the launch is NECTAR, the one sweep stays at the
     * NECTAR position and speed instead of the pollen ones. TeleOp 2026-12-08 19:25 (hub clock), the jam at 167.3 s: one nectar held at the nectar wait (arm 30 deg, LOAD TYPE NECTAR, servo NECTAR), the track read empty for a moment
     * as the nectar sat between CS3 and CS4, the launch at 165.1 s fixed the load as "-" and swept at the pollen position and 1396 ticks/s, and the nectar stalled the wheel. A sweep of an empty track at the nectar settings costs nothing.
     * false: an empty read sweeps at the pollen settings, as before.
     */
    public static boolean KEEP_NECTAR_ON_EMPTY_READ = true;
    /**
     * A REFUSED MIXED SALVO WITH A NECTAR SWEEPS AT THE NECTAR SETTINGS (2026-12-08, user; built, NOT run): a mixed salvo is refused when the arm already rests near or past the first element's exit (after a salvo stopped by
     * MixedSalvo.CS4_CREEP_FAIL_STOPS the arm rests where the creep ended, about 135 deg). Its one sweep used the FIRST element's type, so a PNNN went at the pollen position and the nectars met the pollen gap. Now a refused load
     * with any nectar sweeps at the NECTAR position and speed (the servo moves first). false: the first element's type, as before.
     */
    public static boolean REFUSED_MIXED_AT_NECTAR = true;
    /**
     * A VETOED POLLEN-ONLY FLAG FORBIDS A POLLEN SWEEP (2026-12-11, user; built, NOT run): while the pollen-only flag is VETO (it latched a non-pollen read since the last clean salvo), a ONE-SWEEP launch never goes at the
     * pollen position and speed: just before the start it becomes a NECTAR sweep (the servo moves first, the flywheel comes to the nectar band). A mixed salvo is left as it is; the launch still happens (autos always launch).
     * The review of 743 salvos (2026-12-05 to 12-11): all 10 one-sweeps at POLLEN with a nectar aboard jammed, and the flag was already VETO in all 9 with raw reads; replayed, 9 fixed, 1 cheap regression (a PPP at nectar
     * settings after an unfinished salvo), 525 unchanged. The flag is also cleared after a reject and after an eject (the track has been emptied). false: the type follows the reading at the decision, as before.
     */
    public static boolean VETO_FORBIDS_POLLEN = true;
    /**
     * AN EJECT PRESSED WHILE A LAUNCH IS QUEUED TAKES THE LAUNCH OVER (2026-12-11, user; built, NOT run): the queued launch becomes the eject (one full sweep at the nectar position and speed) instead of the press being ignored.
     * TeleOp 2026-12-11 18:10 (hub clock), the flywheel jam at 125 s: the operator pressed eject 4 times while a launch fixed as "P" waited with an opponent nectar on the track. false: ignored while queued, as before.
     */
    public static boolean EJECT_TAKES_QUEUED_LAUNCH = true;
    /**
     * AUTO-EJECT OF AN OPPONENT NECTAR (user, 2026-12-12; built, NOT run): in the competition TeleOp only (setAutoEjectAllowed), a SURE opponent nectar on CS2 or CS3 (SureNectar: 0 false fires in the
     * replay of 107 logs; a miss is fine, the operator still ejects by hand with LB + B) starts the eject by itself: the flywheel servo to NECTAR, the flywheel's target AUTO_EJECT_SPEED (500 ticks/s) with
     * no wait for it (it only coasts down: the speed it reaches is whatever it is, user), the sweep as soon as the servo is there. A queued launch is taken over (as EJECT_TAKES_QUEUED_LAUNCH); a salvo,
     * a reject or an eject already under way is left alone. The whole track goes. The opponent's colour is the alliance's other colour, or the other colour of the auto's ALLIANCE CHECK
     * (setOwnNectarColour). false: the sure detection is still worked out and logged (SURE NECTAR lines), nothing acts on it.
     */
    public static boolean AUTO_EJECT_OPPONENT = true;
    public static double AUTO_EJECT_SPEED = 500.0;
    private boolean autoEjectAllowed = false;
    private boolean slowEject = false;            // the eject under way is the auto-eject: target AUTO_EJECT_SPEED, no band wait
    private String autoEjectText = "";
    private Boolean ownNectarBlue = null;          // null = our nectar is the alliance's colour; else the colour the auto's alliance check saw
    private final SureNectar sureBlue = new SureNectar(true), sureRed = new SureNectar(false);
    /**
     * The OPPONENT NECTAR warning only from the sure-nectar rule (user, 2026-12-12 after Q13 at States; built, NOT run): it was raised by ONE colour read at any sensor, and in the TeleOps of
     * 2026-12-10 to 12-12 it fired 115 times with only the 12-12 12:02-12:03 eject tests holding a real opponent nectar (Q13: CS4 read the arm and our nectar, no opponent held). Now it shows for
     * OPPONENT_WARN_SEC after a SURE opponent fire (CS2 + CS3; 0 false fires in the study, but it catches only about 1 in 5 reds and 3 in 4 blues). false: the single-read warning as before.
     */
    public static boolean OPPONENT_WARN_SURE_ONLY = true;
    public static double OPPONENT_WARN_SEC = 3.0;
    private double opponentSureUntilSec = Double.NEGATIVE_INFINITY;
    private int opponentSureCs = 0;
    private long sureSeq = -1L;
    private boolean nectarCheckOpen = false;      // the auto's alliance check window (startNectarCheck .. the next salvo's start)
    private String nectarCheckLabel = "";
    private int nectarCheckBlue = 0, nectarCheckRed = 0;

    /** The competition TeleOp: a sure opponent nectar starts the eject by itself (AUTO_EJECT_OPPONENT). Off by default (autos, tuners). */
    public void setAutoEjectAllowed(boolean allowed) {
        autoEjectAllowed = allowed;
        RunLog.event("AUTO EJECT of a sure opponent nectar " + (allowed && AUTO_EJECT_OPPONENT ? "ON (CS2, CS3; flywheel to " + Math.round(AUTO_EJECT_SPEED) + " ticks/s, no wait)" : "off"));
    }

    /** Our nectar's colour as the auto's alliance check saw it (null = the alliance's colour). */
    public void setOwnNectarColour(Boolean blue, String why) {
        ownNectarBlue = blue;
        RunLog.event("OWN NECTAR COLOUR " + (blue == null ? "follows the alliance (" + (blueAlliance ? "BLUE" : "RED") + ")" : (blue ? "BLUE" : "RED")) + ": " + why);
    }

    /** True when our nectar is blue (the alliance's colour unless the auto's alliance check said otherwise). */
    public boolean ownNectarIsBlue() {
        return ownNectarBlue != null ? ownNectarBlue : blueAlliance;
    }

    /**
     * The autos' ALLIANCE CHECK (user, 2026-12-12; built, not run): from now until the next salvo starts, a SURE nectar (either colour, the same rule) is taken as one picked up at our own nectar
     * spot, so its colour is our alliance's. The answer goes to PoseStorage for the TeleOp: one colour = that colour; both or none = no answer.
     */
    public void startNectarCheck(String label) {
        nectarCheckOpen = true;
        nectarCheckLabel = label;
        nectarCheckBlue = 0;
        nectarCheckRed = 0;
        PoseStorage.saveNectarCheck("", "the " + label + " check is open");
        RunLog.event("ALLIANCE CHECK open: " + label + " (a sure nectar until the next salvo is taken as our colour; the alliance is " + (blueAlliance ? "BLUE" : "RED") + ")");
    }

    private void closeNectarCheck(String why) {
        if (!nectarCheckOpen) return;
        nectarCheckOpen = false;
        String colour = nectarCheckBlue > 0 && nectarCheckRed == 0 ? "B" : nectarCheckRed > 0 && nectarCheckBlue == 0 ? "R" : "";
        String detail = String.format(Locale.US, "%s: sure blue %d, sure red %d -> %s (alliance %s)", nectarCheckLabel, nectarCheckBlue, nectarCheckRed,
                colour.isEmpty() ? "no answer" : colour.equals("B") ? "BLUE" : "RED", blueAlliance ? "BLUE" : "RED");
        PoseStorage.saveNectarCheck(colour, detail);
        RunLog.event("ALLIANCE CHECK closed (" + why + "): " + detail + (colour.isEmpty() ? "" : (colour.equals("B") == blueAlliance ? ", AGREES with the alliance" : ", DISAGREES with the alliance")));
    }

    /** Feeds the sure-nectar rule with the reads the counter just made; logs a fire; counts it for the alliance check; starts the auto-eject. */
    private void updateSureNectar() {
        if (counter == null || !counter.isValid() || counter.readSeq() == sureSeq) return;
        sureSeq = counter.readSeq();
        double arm = pusher != null && pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN;
        boolean busy = salvoActive || rejectActive || rehoming || (pusherCheck != null && pusherCheck.isActive());
        double now = RunLog.seconds();
        for (int k = 0; k < counter.readsMade(); k++) {
            int s = counter.readMadeSensor(k);
            double r = counter.lastShare(s, 0), g = counter.lastShare(s, 1), b = counter.lastShare(s, 2), a = counter.lastAlpha(s);
            boolean sweepRead = busy || counter.madeInSweep(k);
            for (SureNectar sn : new SureNectar[] {sureBlue, sureRed}) {
                if (!sn.read(now, s, r, g, b, a, arm, sweepRead)) continue;
                boolean opponent = sn.isBlue() != ownNectarIsBlue();
                String ev = String.format(Locale.US, "CS%d %d reads %.2f s, last r %.3f g %.3f b %.3f, arm %.1f deg", s + 1, sn.lastCount(), sn.lastSpan(), r, g, b, arm);
                RunLog.event(String.format(Locale.US, "SURE NECTAR %s (%s): %s | %s, %s", sn.isBlue() ? "BLUE" : "RED", opponent ? "OPPONENT" : "ours", ev, heldText(),
                        launchQueued ? "launch queued" : "idle"));
                if (nectarCheckOpen) {
                    if (sn.isBlue()) nectarCheckBlue++;
                    else nectarCheckRed++;
                }
                if (opponent) {
                    opponentSureUntilSec = now + OPPONENT_WARN_SEC;
                    opponentSureCs = s + 1;
                }
                if (opponent && autoEjectAllowed && AUTO_EJECT_OPPONENT) startAutoEject(s + 1, sn.isBlue(), ev);
            }
        }
    }

    private void startAutoEject(int cs, boolean blueNectar, String evidence) {
        String why = salvoActive ? "a salvo is running" : rejectActive ? "a reject is running" : forcedNectar ? "an eject is already under way"
                : pusherCheck != null && pusherCheck.isActive() ? "a pusher check runs" : null;
        if (why != null) {
            RunLog.event("AUTO EJECT not started (" + why + "): sure opponent nectar at CS" + cs);
            return;
        }
        slowEject = true;
        autoEjectText = "AUTO EJECT: " + (blueNectar ? "BLUE" : "RED") + " AT CS" + cs;
        RunLog.event(String.format(Locale.US, "AUTO EJECT: sure opponent %s nectar at CS%d (%s); the flywheel to %.0f ticks/s with no wait, the sweep once the servo is at NECTAR (%s)",
                blueNectar ? "BLUE" : "RED", cs, evidence, AUTO_EJECT_SPEED, heldText()));
        requestEject();
        if (!forcedNectar) {
            slowEject = false;
            autoEjectText = "";
            RunLog.event("AUTO EJECT refused by the eject (see the line above)");
        }
    }

    /** POLLEN_ONLY_FAST may decide this launch: the TeleOp's gate opmodes, the track sensors read, not an eject or an operator count override. */
    private boolean pollenFastUsable() {
        return POLLEN_ONLY_FAST && PollenOnlyFlag.ENABLED && keeperAllowed && !forcedNectar && !counterOverride && counter != null && counter.isValid();
    }

    /**
     * The flag said ALL-POLLEN: one sweep at the pollen position and speed, no mixed salvo, whatever the count. A carried load (CARRY_LOAD_AT_READY) is still taken for the tally and the summary
     * when the tracker reads it less a back element (as the gate does); the sweep does not depend on it.
     */
    private void resolvePollenOnly(String when) {
        queuedMixed = null;
        nectarLoad = false;   // the servo follows it (POLLEN); the start waits for its travel if it was at NECTAR
        String carried = carriedFor(carriedLoad, tracker.decided());
        carriedUsed = carried != null && carried.indexOf('N') < 0 ? carried : "";
        if (!carriedUsed.isEmpty()) carriedShown = carriedUsed.length();
        carriedLoad = "";
        carriedKinds = "";
        sumGateSec = gateClock.seconds();
        sumGateCheck = "POLLEN-ONLY FAST (no gate)";
        pollenFastLaunch = true;
        String sensors = counter != null && counter.isValid() ? counter.sensedLetters() : "";
        RunLog.event(String.format(Locale.US, "POLLEN ONLY %s: %s -> one sweep at the pollen position and speed at once, no count and no launch gate (tracker %s, kinds %s, sensors read %s, stack %s)",
                when, pollenFlag.describe(RunLog.seconds()), tracker.decided().isEmpty() ? "-" : tracker.decided(), tracker.kinds().isEmpty() ? "-" : tracker.kinds(), sensors.isEmpty() ? "-" : sensors,
                counter != null && counter.isValid() ? counter.slotsCompact() : "-"));
    }

    /** Gives the pollen-only flag the reads of this loop and the beam break's new blocks, and logs its changes (POLLEN FLAG lines). Called right after the counter's update. */
    private void updatePollenFlag() {
        if (counter == null || !counter.isValid()) return;
        double now = RunLog.seconds();
        int beam = beamBreak != null ? beamBreak.count() : -1;
        int beamThr = beamThread != null && beamThreadAllowed && beamThreadAnnounced ? beamThread.mergedCount() : -1;
        boolean block = (pollenBeamSeen >= 0 && beam > pollenBeamSeen) || (pollenBeamThrSeen >= 0 && beamThr > pollenBeamThrSeen);
        pollenBeamSeen = beam;
        pollenBeamThrSeen = beamThr;
        if (block) {
            pollenFlag.onBeamBlock(now);
            beamBlocks++;
        }
        double arm = pusher != null && pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN;
        for (int k = 0; k < counter.readsMade(); k++) {
            int i = counter.readMadeSensor(k);
            pollenFlag.feed(i, counter.readSlot(i), counter.colorShift(i), arm);
        }
        PollenOnlyFlag.State st = pollenFlag.state(now);
        boolean vetoNow = st == PollenOnlyFlag.State.VETO;
        if (!keeperAllowed && vetoNow != pollenVetoShown) {
            // the autos (2026-12-11): the TeleOp's POLLEN FLAG lines are not written here, so the veto that VETO_FORBIDS_POLLEN uses is logged when it latches and when it ends
            pollenVetoShown = vetoNow;
            RunLog.event("POLLEN FLAG " + (vetoNow ? "VETO latched (auto): " : "veto ended (auto): ") + pollenFlag.describe(now) + " | stack " + counter.slotsCompact());
        }
        if (keeperAllowed && st != pollenFlagShown && !salvoActive) {
            pollenFlagShown = st;
            RunLog.event("POLLEN FLAG " + pollenFlag.describe(now) + " | stack " + counter.slotsCompact());
        }
    }

    private void resolveLaunchLoad(boolean firm) {
        String d = tracker.decided();
        String carried = carriedFor(carriedLoad, d);
        carriedUsed = "";
        if (carried != null) {
            RunLog.event(String.format(Locale.US, "LOAD CARRIED: the tracker reads %s at the ready angle; the load held before the move, %s, is the load of this launch (the move carries the stack forward and CS1 reads empty; the arm's own move adds or removes nothing)", d.isEmpty() ? "-" : d, carried));
            d = carried;
            carriedUsed = carried;
            carriedShown = carried.length();
        } else if (!carriedLoad.isEmpty() && !carriedLoad.equals(d)) {
            RunLog.event(String.format(Locale.US, "LOAD NOT CARRIED: the tracker reads %s, which is not the held %s less a back element: the reading is the load", d.isEmpty() ? "-" : d, carriedLoad));
        }
        carriedLoad = "";
        carriedKinds = "";
        boolean steady = tracker.isSteady();
        String sensors = counter != null && counter.isValid() ? counter.sensedLetters() : "";
        boolean disagree = tracker.disagreesWithSensors();
        boolean anyNectar = d.indexOf('N') >= 0 || tracker.hasNectar() || ((!steady || disagree) && sensors.indexOf('N') >= 0);
        sumGateCheck = disagree ? "DISAGREE (tracker " + (d.isEmpty() ? "-" : d) + ", sensors " + (sensors.isEmpty() ? "-" : sensors) + ")" : "agree";
        if (disagree) RunLog.event(String.format(Locale.US, "WARNING LAUNCH GATE: the tracker (%s, kinds %s) and the sensors (%s) still disagree at the launch", d.isEmpty() ? "-" : d, tracker.kinds().isEmpty() ? "-" : tracker.kinds(), sensors.isEmpty() ? "-" : sensors));
        String how;
        if (steady && !disagree && mixedUsableNow && isMixedLetters(d)) {
            queuedMixed = d;
            nectarLoad = d.charAt(0) != 'P';
            how = "MIXED SALVO of " + d;
        } else {
            queuedMixed = null;
            // KEEP_NECTAR_ON_EMPTY_READ: the track reads nothing at the launch, but the type decided before it was NECTAR: keep it (a held nectar can sit between CS3 and CS4 and read empty)
            boolean keepNectar = KEEP_NECTAR_ON_EMPTY_READ && !anyNectar && d.isEmpty() && nectarLoad;
            nectarLoad = anyNectar || keepNectar;
            how = (nectarLoad ? "one sweep at the NECTAR position and speed" : "one sweep at the pollen position and speed")
                    + (keepNectar ? " (the track reads empty; the type decided before the launch, NECTAR, is kept: a held nectar can sit between the sensors)" : steady && !disagree ? "" : disagree ? " (the tracker and the sensors disagree: the safe side)" : " (the count did not settle: the safe side)");
        }
        sumGateSec = gateClock.seconds();
        RunLog.event(String.format(Locale.US, "LAUNCH GATE %s after %.2f s: load %s (kinds %s, sensors read %s, stack %s) -> %s", firm ? "FIRM" : "TIMED OUT", gateClock.seconds(), d.isEmpty() ? "-" : d, tracker.kinds().isEmpty() ? "-" : tracker.kinds(),
                sensors.isEmpty() ? "-" : sensors, counter != null && counter.isValid() ? counter.slotsCompact() : "-", how));
    }

    /**
     * The fifth element (FIFTH_OUTTAKE_ENABLED): true while the intake should run OUT for it. Called every loop from the intake decision.
     */
    private boolean updateFifthOuttake() {
        double now = RunLog.seconds();
        int beamCount = beamThread != null && beamThreadAllowed && beamThreadAnnounced ? beamThread.mergedCount() : beamBreak != null ? beamBreak.count() : 0;
        boolean beamBlocked = beamBreak != null && beamBreak.isBlocked();
        boolean busy = partialStage != 0 || salvoActive || launchQueued || rejectActive || manualIntake || manualOuttake || manualCalibration || (keeperAllowed && keeper.isClearing()) || preReadyMoving || readyMoving || (pusher != null && !pusher.isStopped());
        boolean full = isFullNow() || (keeperAllowed && keeper.isWidthFull());
        boolean possible = BEAM_FIFTH_OUTTAKE_ENABLED && !manualLoadControl && keeperAllowed && beamBreak != null && !busy && full;
        if (!possible && !fifthOut) {
            fifthEligibleSinceT = -1.0;
            fifthSeenCount = beamCount;
            fifthBlockedSinceT = -1.0;
            return false;
        }
        if (beamBlocked) {
            if (fifthBlockedSinceT < 0.0) fifthBlockedSinceT = now;
        } else {
            fifthBlockedSinceT = -1.0;
        }
        if (!fifthOut) {
            if (fifthEligibleSinceT < 0.0) fifthEligibleSinceT = now;
            if (now - fifthEligibleSinceT < BEAM_FIFTH_SETTLE_SEC || now - fifthEndT < BEAM_FIFTH_COOLDOWN_SEC) {
                fifthSeenCount = beamCount;   // what passes while the track fills or just after an outtake does not count
                return false;
            }
            boolean newPass = beamCount > fifthSeenCount;
            boolean held = fifthBlockedSinceT >= 0.0 && (now - fifthBlockedSinceT) * 1000.0 >= BEAM_FIFTH_BLOCK_MS;
            if (!newPass && !held) return false;
            fifthOut = true;
            fifthOutStartT = now;
            fifthClearSinceT = -1.0;
            fifthEvents++;
            RunLog.event(String.format(Locale.US, "FIFTH ELEMENT #%d: the beam break %s with the track full (load %s, %s): the intake runs OUT and the feed wheel stands still", fifthEvents,
                    newPass ? "saw a pass (count " + fifthSeenCount + " -> " + beamCount + ")" : String.format(Locale.US, "has been blocked %.0f ms", (now - fifthBlockedSinceT) * 1000.0), driverLoad.isEmpty() ? "-" : driverLoad, heldText()));
            return true;
        }
        // running: until the beam has been clear a moment (at least BEAM_FIFTH_MIN_OUT_SEC, at most BEAM_FIFTH_MAX_OUT_SEC), or the situation changed
        if (beamBlocked) fifthClearSinceT = -1.0;
        else if (fifthClearSinceT < 0.0) fifthClearSinceT = now;
        boolean done = now - fifthOutStartT >= BEAM_FIFTH_MAX_OUT_SEC
                || (now - fifthOutStartT >= BEAM_FIFTH_MIN_OUT_SEC && fifthClearSinceT >= 0.0 && now - fifthClearSinceT >= BEAM_FIFTH_CLEAR_SEC)
                || busy || !full || !BEAM_FIFTH_OUTTAKE_ENABLED;
        if (done) {
            fifthOut = false;
            fifthEndT = now;
            fifthSeenCount = beamCount;
            fifthEligibleSinceT = now - BEAM_FIFTH_SETTLE_SEC;   // the track is still full: the next one counts after the cooldown
            RunLog.event(String.format(Locale.US, "FIFTH ELEMENT OUT done after %.2f s (%s; beam %s)", now - fifthOutStartT,
                    busy ? "something else started" : !full ? "the track is no longer full" : now - fifthOutStartT >= BEAM_FIFTH_MAX_OUT_SEC ? "the longest time" : "the beam is clear", beamBlocked ? "still blocked" : "clear"));
            return false;
        }
        return true;
    }

    /**
     * True while the feed wheel must stand still because the track is full (FEED_WHEEL_STOPS_WHEN_FULL): the one rule for full (isFullNow) or the load keeper's width stop. Latched: it ends only after the track
     * has not been full for FEED_WHEEL_FULL_RELEASE_SEC, so a count that shrinks for a moment (the detection of 4 reading 3) does not start the wheel that squeezes the stack. Never during a salvo's sweep or a reject.
     */
    /** True while the feed wheel stands still: the track is full (the hold) and the arm is not moving to a ready position (FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE). */
    private boolean feedWheelStill() {
        return FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE && feedWheelHeldForFull() && !feedWheelSlow();
    }

    /** True while the feed wheel runs slow: with FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE, while the track is full and the arm moves forward to a ready position; else for the whole full-track hold (feedWheelHeldForFull). */
    private boolean feedWheelSlow() {
        if (!FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE) return feedWheelHeldForFull();
        boolean slow = ((preReadyMoving && preReadyForward) || readyMoving || (aimApproach && pusher != null && pusher.isApproachRunning())) && feedWheelHeldForFull();
        if (slow != feedWheelSlowLogged) {
            feedWheelSlowLogged = slow;
            RunLog.event(slow ? String.format(Locale.US, "FEED WHEEL at %.2f: the arm moves to the ready position (%s, %s)", feedWheelBiasPower(), readyMoving ? "a launch's ready move" : aimApproach ? "the aim-wait approach" : "the pre-ready move", heldText())
                    : "FEED WHEEL ready move over: " + (feedWheelHeldForFull() ? "the track is full, the wheel stands still" : "the normal speed") + " (" + heldText() + ")");
        }
        return slow;
    }

    /** The wheel's power during the full-track bias: READY_MOVE_POWER while it runs only in the ready move (FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE), else FULL_POWER for the whole hold. */
    private double feedWheelBiasPower() {
        return FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE ? FeedWheel.READY_MOVE_POWER : FeedWheel.FULL_POWER;
    }

    private boolean feedWheelHeldForFull() {
        if (!FEED_WHEEL_STOPS_WHEN_FULL) return false;
        double now = RunLog.seconds();
        boolean full = isFullNow() || (keeper != null && keeperAllowed && keeper.isWidthFull());
        boolean leaving = salvoActive || mixedActive || rejectActive || manualOuttake || (keeper != null && keeperAllowed && keeper.isClearing());
        if (full) feedWheelFullSeenT = now;
        boolean held;
        String why = "";
        if (FEED_WHEEL_FULL_UNTIL_LAUNCH) {
            if (getHeldCount() != 0) feedWheelEmptySinceT = now;   // -1 (no valid counter) counts as not empty
            if (full && !leaving) feedWheelFullLatched = true;
            if (feedWheelFullLatched && leaving) {
                feedWheelFullLatched = false;
                why = salvoActive || mixedActive ? "a salvo runs" : rejectActive ? "a reject runs" : manualOuttake ? "the operator's outtake" : "a load keeper's clear";
            } else if (feedWheelFullLatched && !full && FEED_WHEEL_RUNS_WITH_INTAKE && intake != null && intake.getMode() == Intake.Mode.IN) {
                feedWheelFullLatched = false;
                why = "the track is not full and the intake runs in";
            } else if (feedWheelFullLatched && !full && now - feedWheelEmptySinceT >= FEED_WHEEL_FULL_RELEASE_SEC) {
                feedWheelFullLatched = false;
                why = String.format(Locale.US, "the track has read empty for %.1f s", FEED_WHEEL_FULL_RELEASE_SEC);
            }
            held = feedWheelFullLatched;
        } else {
            held = feedWheelFullSeenT > -1e8 && now - feedWheelFullSeenT < FEED_WHEEL_FULL_RELEASE_SEC;
            why = String.format(Locale.US, "the track has not been full for %.1f s", FEED_WHEEL_FULL_RELEASE_SEC);
        }
        if (held != feedWheelHeldLogged) {
            feedWheelHeldLogged = held;
            RunLog.event(held ? (FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE ? String.format(Locale.US, "FEED WHEEL stands still: the track is full, at %.2f only while the arm moves to the ready position (", feedWheelBiasPower()) : FeedWheel.FULL_POWER > 0.0 ? String.format(Locale.US, "FEED WHEEL gentle at %.2f: the track is full (", FeedWheel.FULL_POWER) : "FEED WHEEL stands still: the track is full (") + heldText() + ")" : String.format(Locale.US, "FEED WHEEL runs again: %s (%s)", why, heldText()));
        }
        return held;
    }

    /** One line per launch, at its end: what was decided and why, how it went, what is left. */
    private void logLaunchSummary(String outcome) {
        if (!sumPending) return;
        sumPending = false;
        resetLoadTypeToPollen("the launch is over");
        RunLog.event(String.format(Locale.US, "LAUNCH SUMMARY #%d [%s]: %s of %s (tracker kinds %s, sensors read %s, CS5 order %s, stack %s, %d held) | gate wait %s, tracker vs sensors %s | pollen-only flag at the press %s, at the start %s | request to start %.2f s | servo %s, setpoint %.0f | sweep %.2f s, lowest flywheel %.0f | after: %s | pusher %s",
                sumNo, outcome, sumKind, sumLoad.isEmpty() ? "-" : sumLoad, sumKinds.isEmpty() ? "-" : sumKinds, sumSensors.isEmpty() ? "-" : sumSensors, sumOrder.isEmpty() ? "-" : sumOrder, sumStackBefore, sumHeldBefore,
                Double.isNaN(sumGateSec) ? "none" : String.format(Locale.US, "%.2f s", sumGateSec), sumGateCheck.isEmpty() ? "-" : sumGateCheck, sumFlag.isEmpty() ? "-" : sumFlag, sumFlagStart.isEmpty() ? "-" : sumFlagStart, sumReqToStart, sumServo, sumSetpoint, sumStartClock.seconds(), salvoMinSpeed, heldText(), pusher != null ? pusher.getLastResult() : "-"));
    }

    /** Detects a flywheel wedged by an element and runs the release (see FLY_JAM_RECOVERY_ENABLED). Called every loop from the pusher events. */
    private void updateFlywheelJam() {
        if (!FLY_JAM_RECOVERY_ENABLED || !keeperAllowed || flywheel == null || flywheel.isOpenLoop()) {
            flyJam = FlyJam.NONE;
            if (flywheel != null) flywheel.setJamHold(false);
            return;
        }
        double v = flywheel.getVelocity();
        double now = Clock.nanoTime() * 1e-9;
        if (v > FLY_JAM_UP_SPEED) flyJamUpT = now;
        switch (flyJam) {
            case RELEASING:
                if (!flywheel.isJamRelease()) {
                    flyJam = FlyJam.VERIFY;
                    flyJamClock.reset();
                    RunLog.event(String.format(Locale.US, "FLYWHEEL JAM release done (try %d): the closed loop is back, speed %.0f of %.0f", flyJamTries, v, lastSetpoint));
                }
                return;
            case VERIFY:
                if (v >= lastSetpoint * 0.5) {
                    RunLog.event(String.format(Locale.US, "FLYWHEEL JAM CLEARED after %d try(ies)%s, %.1f s after the release began: the speed is %.0f of %.0f ticks/s again", flyJamTries, flyJamNectarTry ? " (the servo at NECTAR and the arm backed off, no reverse)" : "", flyJamClock.seconds(), v, lastSetpoint));
                    flyJam = FlyJam.NONE;
                    flyJamTries = 0;
                    flyJamNectarTry = false;
                    boolean somethingHeld = counter == null || !counter.isValid() || counter.count() > 0 || heldByEntries > 0;
                    if (FLY_JAM_AUTO_EJECT && somethingHeld && !launchQueued && !salvoActive && !rejectActive) {
                        RunLog.event("FLYWHEEL JAM: automatic eject of what the salvo did not launch (" + heldText() + ")");
                        requestEject();
                    }
                } else if (flyJamClock.seconds() >= (flyJamNectarTry ? FLY_JAM_NO_REVERSE_VERIFY_SEC : FLY_JAM_VERIFY_SEC)) {
                    if (flyJamTries < FLY_JAM_MAX_TRIES) {
                        flyJamTries++;
                        flyJamNectarTry = false;
                        flywheel.startJamRelease(FLY_JAM_REVERSE_POWER * 1.6, FLY_JAM_REVERSE_SEC * 1.6, Flywheel.JAM_COAST_SEC);   // the arm is already backed off
                        flyJam = FlyJam.RELEASING;
                        RunLog.event(String.format(Locale.US, "FLYWHEEL JAM still there (speed %.0f): try %d of %d, coast then reverse %.2f for %.1f s", v, flyJamTries, FLY_JAM_MAX_TRIES, Math.max(-1.0, FLY_JAM_REVERSE_POWER * 1.6), FLY_JAM_REVERSE_SEC * 1.6));
                    } else {
                        flyJam = FlyJam.GAVE_UP;
                        flyJamNectarTry = false;
                        flywheel.setJamHold(true);
                        notice("Flywheel jammed: it could not be freed and is OFF. Reject (operator LB + RB) or service it; a launch tries it again.");
                        RunLog.event("FLYWHEEL JAM NOT CLEARED: " + FLY_JAM_MAX_TRIES + " release(s) did not bring the speed back (now " + String.format(Locale.US, "%.0f", v) + "): the wheel is held OFF (no encoder-lost open loop); a reject, an eject or a new launch ends the hold and tries it again");
                    }
                }
                return;
            case GAVE_UP:
                if (v >= lastSetpoint * 0.5) {
                    RunLog.event("FLYWHEEL JAM gone by itself: the speed is back");
                    flyJam = FlyJam.NONE;
                    flyJamTries = 0;
                    flywheel.setJamHold(false);
                } else if (rejectActive || launchQueued || salvoActive) {
                    RunLog.event("FLYWHEEL JAM hold ends (" + (rejectActive ? "a reject" : launchQueued ? "a launch is queued" : "a salvo is running") + "): the wheel is driven again; a jam is judged again for the next " + FLY_JAM_UP_WINDOW_SEC + " s");
                    flywheel.setJamHold(false);
                    flyJam = FlyJam.NONE;
                    flyJamTries = 0;
                    flyJamWindow = false;
                    flyJamUpT = now;   // the stall test needs "just after it was at speed"
                }
                return;
            default:
                break;
        }
        boolean stalled = flywheel.getTargetVelocity() > 500.0 && flywheel.getLastPower() >= 0.9 && v < FLY_JAM_SPEED && now - flyJamUpT < FLY_JAM_UP_WINDOW_SEC;
        if (!stalled) {
            flyJamWindow = false;
            flyJamLowAmpsLogged = false;
            return;
        }
        if (FLY_JAM_MIN_AMPS > 0.0) flywheel.requestCurrentRead();   // a fresh current with the next flywheel update, for the test below (the display's refresh is a few times a second)
        if (!flyJamWindow) {
            flyJamWindow = true;
            flyJamWindowClock.reset();
            return;
        }
        if (flyJamWindowClock.seconds() < FLY_JAM_DETECT_SEC) return;
        if (FLY_JAM_MIN_AMPS > 0.0 && flywheel.getCurrentAmps() < FLY_JAM_MIN_AMPS) {   // no speed reading but no stall current either: the wheel is not held; it stays under watch (a current that rises is a jam after all)
            if (!flyJamLowAmpsLogged) {
                flyJamLowAmpsLogged = true;
                RunLog.event(String.format(Locale.US, "FLYWHEEL speed reads %.0f of %.0f ticks/s at power %.2f for %.2f s but the motor draws only %.2f A (a jam draws %.1f or more): NOT handled as a jam, the wheel is not reversed; if the encoder has stopped reading, the encoder-lost test takes over",
                        v, flywheel.getTargetVelocity(), flywheel.getLastPower(), flyJamWindowClock.seconds(), flywheel.getCurrentAmps(), FLY_JAM_MIN_AMPS));
            }
            return;
        }
        flyJamLowAmpsLogged = false;
        flyJamWindow = false;
        flyJamTries = 1;
        RunLog.event(String.format(Locale.US, "FLYWHEEL JAM: the speed is %.0f of %.0f ticks/s at power %.2f for %.2f s just after it was at speed (an element is wedged in the wheel; arm %.0f deg past the HOLD, %s): %s", v, flywheel.getTargetVelocity(), flywheel.getLastPower(), FLY_JAM_DETECT_SEC,
                pusher != null ? pusher.getAnglePastHoldDeg() : Double.NaN, salvoActive ? "salvo running" : "no salvo", salvoActive ? "the salvo is stopped, the arm stays" : ""));
        if (salvoActive) {
            if (mixedActive) {
                mixed.cancel("the flywheel jammed");
                mixedActive = false;
            }
            if (pusher != null) pusher.cancelMove();
            salvoActive = false;
            logLaunchSummary("FLYWHEEL JAM");
            salvoNotCompleted("the flywheel jammed");
        }
        double coastSec = Flywheel.JAM_COAST_SEC;
        if (pusher != null && FLY_JAM_ARM_BACKOFF_DEG > 0.0 && pusher.isCalibrated() && !pusher.isStalled()) {
            double armDeg = pusher.getAnglePastHoldDeg();   // from the NEAREST hold: negative past half a turn (229 deg reads -131), so the test and the target use the angle of the turn
            double armTurnDeg = armDeg < 0.0 ? armDeg + 360.0 : armDeg;
            if (armTurnDeg >= FLY_JAM_ARM_BACKOFF_MIN_DEG) {
                double backTurnDeg = Math.max(0.0, armTurnDeg - FLY_JAM_ARM_BACKOFF_DEG);
                pusher.startPositionMove(pusher.getNearestHoldTicks() + (backTurnDeg - (armDeg < 0.0 ? 360.0 : 0.0)) * Pusher.TICKS_PER_REV / 360.0);
                coastSec = Math.max(coastSec, FLY_JAM_COAST_SEC);
                RunLog.event(String.format(Locale.US, "FLYWHEEL JAM: the arm backs off from %.0f to %.0f deg past the HOLD so that it no longer presses the load against the wheel", armTurnDeg, backTurnDeg));
            }
        }
        if (FLY_JAM_NO_REVERSE && flywheelPosition != null && flywheelPosition.isConfigured()) {
            flywheelPosition.set(FlywheelPosition.Element.NECTAR);
            flyJamNectarTry = true;
            flyJam = FlyJam.VERIFY;
            flyJamClock.reset();
            RunLog.event(String.format(Locale.US, "FLYWHEEL JAM release (try 1 of %d): the flywheel servo goes to NECTAR (the wider gap) and the wheel stays driven at %.0f ticks/s (no coast, no reverse); cleared when it is back to half within %.1f s", FLY_JAM_MAX_TRIES, lastSetpoint, FLY_JAM_NO_REVERSE_VERIFY_SEC));
            return;
        }
        flywheel.startJamRelease(FLY_JAM_REVERSE_POWER, FLY_JAM_REVERSE_SEC, coastSec);
        flyJam = FlyJam.RELEASING;
        RunLog.event(String.format(Locale.US, "FLYWHEEL JAM release (try 1 of %d): the power goes off %.1f s, then reverse %.2f for %.1f s", FLY_JAM_MAX_TRIES, coastSec, FLY_JAM_REVERSE_POWER, FLY_JAM_REVERSE_SEC));
    }

    /**
     * The EJECT (gamepad 2 LB + A, the operator, 2026-12-05; first called the clear sweep): empties the track by launching it as ONE full sweep at the nectar servo position and the nectar speed from the launch map, whatever the sensors read
     * (a mixed or unknown load, a fourth element, a stuck read): the robot does not have to drive backwards for a reject. Same path as a launch: the flywheel spins up, the salvo waits for the band.
     * Refused when the nectar position and the launch map are not in use (nectar mode, the map or the position servo missing).
     */
    public void requestEject() {
        if (flywheel == null || pusher == null || flywheelPosition == null || !flywheelPosition.isConfigured() || !NECTAR_MODE || !useLaunchMap || speedSetByOpMode) {
            notice("Eject ignored: it needs the nectar position servo, nectar mode and the launch map.");
            return;
        }
        if (launchQueued && !salvoActive && EJECT_TAKES_QUEUED_LAUNCH) {
            if (forcedNectar) {
                RunLog.event("COMMAND eject ignored: the queued launch is already an eject");
                return;
            }
            // EJECT_TAKES_QUEUED_LAUNCH: the queued launch becomes the eject (one full sweep at the nectar settings); a held start and the band wait go on as before
            forcedNectar = true;
            nectarLoad = true;
            queuedMixed = null;
            queuedFromAssumed = false;
            pollenFastLaunch = false;
            gatePending = false;
            flywheelPosition.set(FlywheelPosition.Element.NECTAR);   // a ready move under way finishes first; the sweep starts from where it ends
            launchTimer.reset();
            RunLog.event("COMMAND eject takes over the queued launch: one full sweep at the nectar position and the nectar speed (track read " + (steadyLetters.isEmpty() ? "-" : steadyLetters) + ", " + heldText() + ")");
            return;
        }
        if (launchQueued || salvoActive) {
            RunLog.event("COMMAND eject ignored: " + (launchQueued ? "a launch is already queued" : "a salvo is running"));
            return;
        }
        forcedNectar = true;
        nectarLoad = true;
        flywheelPosition.set(FlywheelPosition.Element.NECTAR);
        RunLog.event("COMMAND eject: one full sweep at the nectar position and the nectar speed (track read " + (steadyLetters.isEmpty() ? "-" : steadyLetters) + ")");
        requestLaunch();
        if (!launchQueued) forcedNectar = false;
    }

    /** Start a reject (rule 4). */
    public void requestReject() {
        if (pusher == null || !pusher.isCalibrated()) {
            notice("Reject ignored: the pusher is missing or not calibrated.");
            return;
        }
        if (pusherCheck != null && pusherCheck.isActive()) pusherCheck.abort("a reject was requested");
        if (lockState != LockState.NONE) {
            // the arm is across the entrance: unlock first (a reject is a full reverse turn from a HOLD), then the reject starts by itself
            if (launchQueued) {
                RunLog.event("COMMAND reject cancels the queued launch");
                launchQueued = false;
            }
            pendingRejectAfterUnlock = true;
            if (lockState != LockState.UNLOCKING) beginUnlock("a reject was requested");
            RunLog.event("COMMAND reject waits for the pusher to unlock");
            return;
        }
        if (rejectActive || pusher.isStalled()) {
            RunLog.event("COMMAND reject ignored: " + (pusher.isStalled() ? "pusher stalled" : "reject already running"));
            return;
        }
        if (salvoActive || launchQueued) {
            // the operator's way out of a jam (there are no pusher faults): a reject cancels a queued launch or a running salvo
            RunLog.event("COMMAND reject cancels the " + (salvoActive ? "salvo" : "queued launch"));
            if (salvoActive) logLaunchSummary("cancelled by a reject");
            if (mixedActive) {
                mixed.cancel("a reject was requested");
                mixedActive = false;
            }
            salvoActive = false;
            launchQueued = false;
        }
        pusher.startReject();
        rejectActive = true;
        RunLog.event("COMMAND reject started (" + heldText() + "): " + pusher.getLastCommand());
    }

    public void requestDeploy() {
        if (ramp == null) return;
        stowPending = false;
        ramp.deploy();
        RunLog.event("COMMAND ramp deploy");
    }

    /** Request a stow (rule 5): done at once if clear of a flower, otherwise remembered until clear. */
    public void requestStow() {
        if (ramp == null) return;
        stowPending = true;
        RunLog.event("COMMAND ramp stow requested");
    }

    /**
     * Stow at once, without waiting for the pose to show the robot is clear of a flower. For an auto whose path guarantees
     * the ramp is clear when it calls this (the operator's stow, {@link #requestStow}, checks the pose instead).
     */
    public void requestStowNow() {
        if (ramp == null) return;
        stowPending = false;
        ramp.stow();
        RunLog.event("COMMAND ramp stow now (no flower check)");
    }

    /** True while a ramp exists that has not been commanded yet (built with commandRampAtInit false): its position is unknown. For the INIT screen. */
    public boolean rampPositionUnknown() {
        return ramp != null && ramp.isConfigured() && !ramp.isPositionKnown();
    }

    /** The first ramp command of a TeleOp built with commandRampAtInit false: stow, with no flower check (the position is unknown, the servos may have sagged). */
    public void stowRampAtStart() {
        if (ramp == null) return;
        stowPending = false;
        ramp.stow();
        RunLog.event("COMMAND ramp stow at Start (not commanded in INIT: the position was unknown)");
    }

    /** The first command of the flywheel position servo in the TeleOp: POLLEN (it was left alone in INIT; its position is unknown, the servo may have sagged). Until 2026-12-05 it was held there for the whole match; since then the nectar mode and the mixed salvo move it. */
    public void holdFlywheelPollenAtStart() {
        if (flywheelPosition == null) {
            RunLog.event("FLYWHEEL POSITION servo \"" + FlywheelPosition.SERVO_NAME + "\" is not in the configuration: the flywheel position is not held");
            return;
        }
        if (!flywheelPosition.isConfigured()) {
            RunLog.event("FLYWHEEL POSITION positions are not set: the servo is not commanded");
            return;
        }
        flywheelPosition.set(FlywheelPosition.Element.POLLEN);
        RunLog.event("COMMAND flywheel position POLLEN at Start (held all match)");
    }

    /** For the INIT screen: what the servo will do. */
    public String flywheelPositionText() {
        if (flywheelPosition == null) return "NO servo \"" + FlywheelPosition.SERVO_NAME + "\" in the configuration: the flywheel position is NOT held (launch aim will be off)";
        if (!flywheelPosition.isConfigured()) return "positions not set: the servo will not be commanded";
        return String.format(Locale.US, "POLLEN (servo %s at %.2f) is commanded at Start and held all match", FlywheelPosition.SERVO_NAME, FlywheelPosition.POLLEN_POSITION);
    }

    public void toggleSpin() {
        spinRequested = !spinRequested;
        RunLog.event("COMMAND flywheel spin -> " + (spinRequested ? "ON" : "off"));
        if (!spinRequested && !launchQueued && !salvoActive) stopScheduled = false;
    }

    /** Ask for the flywheel to run (or not), the same as the operator's spin toggle. */
    public void setSpinRequested(boolean requested) {
        spinRequested = requested;
        if (requested) stopScheduled = false;
    }

    /** True (the default): the flywheel stops by itself shortly after a salvo. False: it keeps running until told to stop. */
    public void setAutoStopAfterSalvo(boolean autoStop) {
        autoStopAfterSalvo = autoStop;
    }

    public void stopFlywheel() {
        if (spinRequested) RunLog.event("COMMAND flywheel stop");
        spinRequested = false;
        stopScheduled = false;
    }

    /**
     * The opmode is ending (2026-11-16): the intake, the flywheel and the pusher are switched off here, written to the hub at once, and whatever was queued or running is dropped. Call it INSTEAD
     * of a last update(): an update() works out what the mechanisms should do next, so with the always-IN intake it wrote the intake IN again, and a launch still queued could start its salvo
     * in the opmode's last loop. Do not call update() after it.
     */
    public void stopAll() {
        launchQueued = false;
        if (mixedActive && mixed != null) mixed.cancel("the opmode is ending");
        mixedActive = false;
        salvoActive = false;
        if (sweepElements != null) sweepElements.abort();
        rejectActive = false;
        pendingRejectAfterUnlock = false;
        spinRequested = false;
        stopScheduled = false;
        checkPending = false;
        if (intake != null) intake.setMode(Intake.Mode.OFF);
        if (feedWheel != null) feedWheel.stop();
        if (counter != null) counter.setSweep(false);   // CS4 back to its usual colour rate
        if (flywheel != null) flywheel.stop();
        if (pusher != null) pusher.stopNow();
        closeNectarCheck("the opmode is ending");
        RunLog.event("STOP ALL: the intake, the flywheel and the pusher are off (the opmode is ending)");
    }

    /** Clears the speed trim (the operator's guarded reset). */
    public void resetSpeedTrim() {
        speedTrim = 0.0;
        RunLog.event("COMMAND speed trim reset -> +0 ticks/s");
    }

    /** The operator's speed keys: the manual setpoint while the launch map is empty or unused, else a trim added to the map's speed. */
    public void adjustManualSetpoint(double delta) {
        if (useLaunchMap && !LaunchMap.isEmpty()) {
            speedTrim += delta;
            RunLog.event(String.format(Locale.US, "COMMAND speed trim -> %+.0f ticks/s on the launch map", speedTrim));
        } else {
            manualSetpoint = Math.max(0.0, manualSetpoint + delta);
            RunLog.event(String.format(Locale.US, "COMMAND manual setpoint -> %.0f ticks/s", manualSetpoint));
        }
    }

    /** Sets the manual setpoint outright (the launch map tuner follows its recorded points this way). Not logged: it may be called every loop. */
    public void setManualSetpoint(double ticksPerSecond) {
        manualSetpoint = Math.max(0.0, ticksPerSecond);
    }

    /** Which alliance this is, so the element counter knows which nectar is the opponent's. */
    public void setBlueAlliance(boolean blue) {
        blueAlliance = blue;
    }

    /**
     * True: the target cell is always the closer of the alliance's own two cells (set by {@link #setBlueAlliance}), with a hysteresis, so the
     * operator never picks a cell. The launch distance and the target lock both use it. False (the default, as in the autos): the cell set
     * with {@link #setOpenCell} stays.
     */
    public void setAutoTarget(boolean auto) {
        autoTarget = auto;
    }

    public void setOpenCell(HiveTarget cell) {
        if (cell != openCell) RunLog.event("OPEN CELL -> " + cell);
        openCell = cell;
    }

    public HiveTarget getOpenCell() {
        return openCell;
    }

    public void setUseLaunchMap(boolean use) {
        useLaunchMap = use;
    }

    /** True: the opmode sets the flywheel speed itself (the Launch Grid Tuner), so the "Launch map empty: using the manual setpoint" warning is not shown. */
    public void setSpeedSetByOpMode(boolean byOpMode) {
        speedSetByOpMode = byOpMode;
    }

    /** Override: ignore the element counter (a sensor failed). The intake then runs until the operator turns it off. */
    public void toggleCounterOverride() {
        counterOverride = !counterOverride;
        RunLog.event("OVERRIDE element counter " + (counterOverride ? "ON (ignored)" : "off (used again)"));
    }

    /** Override: ignore the pose (the Pinpoint is unreliable). A stow request is then carried out at once. */
    public void togglePoseOverride() {
        poseOverride = !poseOverride;
        RunLog.event("OVERRIDE pose " + (poseOverride ? "ON (ramp stows without the flower check)" : "off (flower check used again)"));
    }

    /** Override: run the flywheel open loop (its speed sensor failed). */
    public void toggleFlywheelOpenLoop() {
        if (flywheel == null) return;
        flywheel.setOpenLoop(!flywheel.isOpenLoop());
        RunLog.event("OVERRIDE flywheel open loop " + (flywheel.isOpenLoop() ? "ON (speed sensor ignored)" : "off (speed sensor used again)"));
    }

    /** True while the pose override is on (the pose cannot be trusted, so nothing should aim by it). */
    public boolean isPoseOverridden() {
        return poseOverride;
    }

    public boolean isCounterOverridden() {
        return counterOverride;
    }

    /** The active overrides as letters for the log (C counter, P pose, F flywheel open loop), or "-". */
    private String overridesCode() {
        String s = (counterOverride ? "C" : "") + (poseOverride ? "P" : "") + (flywheel != null && flywheel.isOpenLoop() ? "F" : "");
        return s.isEmpty() ? "-" : s;
    }

    /**
     * The operator's command: run a calibration sweep of the pusher now (find the arm with CS4, correct the zero, return to HOLD).
     * Pressing it again while it runs stops it. It turns the arm forward through a whole turn, so it is refused unless the track
     * reads empty and the robot is otherwise idle.
     */
    public void requestPusherCalibration() {
        if (pusherCheck == null || pusher == null) {
            notice("Pusher calibration ignored: it needs the pusher and the element counter.");
            return;
        }
        if (pusherCheck.isActive()) {
            pusherCheck.abort("the operator stopped it");
            return;
        }
        if (!PUSHER_CHECK_ENABLED) {
            notice("Pusher calibration is OFF (PUSHER_CHECK_ENABLED): CS4 cannot see the arm now, so the robot relies on the zero set at INIT.");
            RunLog.event("COMMAND pusher calibration refused: PUSHER_CHECK_ENABLED is false");
            return;
        }
        String why = null;
        if (counterOverride) why = "the element counter is overridden";
        else if (counter == null || !counter.isValid()) why = "the element counter is not reading";
        else if (counter.count() > 0) why = counter.count() + " element(s) held: the sweep would launch them (launch or reject them first)";
        else if (partialStage != 0 || launchQueued || salvoActive || rejectActive || manualOuttake) why = "the robot is busy";
        else if (intakeRequested || (ramp != null && ramp.isDeployedTarget())) why = "the intake is running (a sweep could push a new element out); turn it off first";
        if (why == null) why = pusherCheck.startRefusal();
        if (why != null) {
            notice("Pusher calibration refused: " + why);
            return;
        }
        checkPending = false;
        pusherCheck.startCalibration();
        manualCalibration = pusherCheck.isActive();
        RunLog.event("COMMAND pusher calibration sweep (the intake is held off until it ends)");
    }

    public void clearPusherStall() {
        if (pusher != null && pusher.isStalled()) RunLog.event("COMMAND cleared the pusher fault");
        if (pusher != null) pusher.clearStall();
    }

    /**
     * BACKUP MODE (one way, until the opmode ends): the pose cannot be trusted, so the launch speed comes from this fixed distance (the
     * driver is expected to drive to that spot), the target cell stops following the pose, and the warning shows. The speed trim still works.
     */
    public void enterBackupMode(double distanceIn) {
        fixedDistanceIn = distanceIn;
        autoTarget = false;
        poseOverride = true;
        RunLog.event(String.format(Locale.US, "BACKUP MODE: the launch speed is fixed for %.0f in, no pose", distanceIn));
    }

    /** The Hive Dash's launch spot (field frame; NaN clears it): the 2-D launch grid works out the speed for it while a dash runs. */
    public void setDashLaunchSpot(double x, double y) {
        dashSpotX = x;
        dashSpotY = y;
    }

    /**
     * The Hive Dash knows where it will launch from, so the flywheel goes to that speed at once instead of following the distance to the cell all the way along the route (a flywheel that was
     * sent up for a far point arrived above the launch band and the launch waited for it to coast down: 9 times, up to 0.7 s, in the 2026-11-06 log). 0 or less clears it.
     */
    public void setDashLaunchDistance(double distanceIn) {
        double next = Math.max(0.0, distanceIn);
        if ((next > 0.0) != (dashDistanceIn > 0.0)) {
            RunLog.event(next > 0.0 ? String.format(Locale.US, "DASH launch speed fixed for the launch spot, %.1f in from the cell", next) : "DASH launch speed back to the pose distance");
        }
        dashDistanceIn = next;
    }

    public boolean isBackupMode() {
        return fixedDistanceIn > 0.0;
    }

    /** How many salvos have finished this run (a cancelled or dropped one does not count). TeleOp watches it to release the target lock. */
    public int getSalvosDone() {
        return salvosDone;
    }

    /** The flywheel speed (ticks/s) the coordinator last set from the launch map, the trim and the distance (for the log). */
    public double getLastSetpoint() {
        return lastSetpoint;
    }

    public double getSpeedTrim() {
        return speedTrim;
    }

    /** True from the start of a salvo (the pusher turning) to its end (a tuner's per-salvo log reads it). */
    public boolean isSalvoActive() {
        return salvoActive;
    }

    /** The lowest flywheel speed seen since the running (or last) salvo started, ticks/s (NaN before the first). */
    public double getSalvoMinSpeed() {
        return salvoMinSpeed;
    }

    /**
     * The 2-D launch grid (the TeleOp turns it on at Start, and so do the shown autos: Solo, Daryl and Blaser's Gambit call this with true from Start): the flywheel speed here and the aim
     * (the TeleOp's target lock, the autos' AimAtCell.withGrid) come from the grid's measured spots where it has data, and from the 1-D launch map and the formula aim everywhere else. by: who changed it, for the log.
     */
    public void setLaunchGrid(boolean on, String by) {
        launchGridOn = on;
        RunLog.event("COMMAND launch speed and aim -> " + (on ? "2-D launch grid (the 1-D launch map and the formula aim where the grid has no data)" : "1-D launch map and formula aim") + " (" + by + ")");
    }

    /**
     * The TWO 1-D LAUNCH MAPS in place of the 2-D grid's data (2026-12-08, user; built, NOT run): while the grid is on, its answer comes from {@link LaunchMaps1D} (speed by distance, aim by the angle around
     * the cell) instead of {@link LaunchGridMap}'s spots. The competition TeleOp sets it (TeleOpCompetition.LAUNCH_MAPS_1D); the autos do not, so they keep the grid. A new Mechanisms starts with it off.
     */
    public void setLaunchMaps1D(boolean on, String by) {
        launchMaps1D = on;
        RunLog.event("COMMAND launch data -> " + (on ? "the two 1-D launch maps (LaunchMaps1D: speed by distance, aim by the angle around the cell; no no-shot zones)" : "the 2-D launch grid's spots (LaunchGridMap)") + " (" + by + ")");
    }

    public boolean isLaunchMaps1D() {
        return launchMaps1D;
    }

    /** The grid's answer for a cell and a spot: from the 1-D maps when they are on, else from the 2-D grid. */
    private LaunchGridMap.Result lookupLaunch(HiveTarget cell, double x, double y) {
        return launchMaps1D ? LaunchMaps1D.lookup(cell, x, y, blueAlliance) : LaunchGridMap.lookup(cell, x, y);
    }

    /** True when the 2-D launch grid is in use. */
    public boolean isGridOn() {
        return launchGridOn;
    }

    /** The 2-D launch grid's answer for the open cell from the pose of the last update (null before the first). */
    public LaunchGridMap.Result getGridResult() {
        if (gridNow == null && gridCell != null) gridNow = lookupLaunch(gridCell, gridX, gridY);   // not looked up in update() while the grid is off: done here, once per update at most
        return gridNow;
    }

    /** True when the last update took the flywheel speed from the grid (the grid is the launch method and it had a speed). */
    public boolean isGridSpeedUsed() {
        return gridSpeedUsed;
    }

    /** The distance the launch speed was last worked out for (the open cell, the dash's spot or the backup mode's fixed distance), inches. For the competition screen. */
    public double getLastDistance() {
        return lastDistance;
    }

    /**
     * What a warning is about (2026-11-16). Every warning has one of these beside its text: the text is a sentence for the log and the verbose screen and may be reworded freely, the code is
     * what other code acts on (the competition screen picks its short alert by it; it used to match the start of the sentence, so a reworded warning silently became CHECK ROBOT).
     * A new warning needs a new code here and, if it is for a match, a case in CompetitionScreen.fromMechanisms.
     */
    public enum WarningCode {
        COUNTER_OVERRIDE, COUNTER_NOT_READING, FULL, OPPONENT_NECTAR, LAUNCH_MAP_EMPTY, FLYWHEEL_ENCODER_LOST, FLYWHEEL_OPEN_LOOP, RAMP_NOT_CONFIGURED, BACKUP_MODE, STOW_WAITING,
        PUSHER_NOT_CALIBRATED, PUSHER_STALLED, PUSHER_JAMMED, PUSHER_ZERO_NOT_VERIFIED, PUSHER_ZERO_UNCERTAIN, AUTO_EJECT, NECTAR_COLOUR_FROM_AUTO
    }

    private final List<WarningCode> warningCodes = new ArrayList<>();   // the codes of the warnings list, in the same order

    private void warn(WarningCode code, String text) {
        warningCodes.add(code);
        warnings.add(text);
    }

    /** A copy of the current warnings' codes, in the order of {@link #getWarnings} (for the competition screen). */
    public List<WarningCode> getWarningCodes() {
        return new ArrayList<>(warningCodes);
    }

    /** A copy of the current warnings' texts (for the log and the verbose screen; code that acts on a warning uses {@link #getWarningCodes}). */
    public java.util.List<String> getWarnings() {
        return new ArrayList<>(warnings);
    }

    /** The notice while it is still shown (NOTICE_SEC), else an empty string. */
    public String getNotice() {
        return !notice.isEmpty() && noticeTimer.seconds() < NOTICE_SEC ? notice : "";
    }

    /**
     * NO CALLERS since 2026-12-07 (the shown autos ask for the launch-ready position with requestLaunchReady instead; the deleted Cybugs and Primary called this); kept in the code. For the autos (the user, 2026-11-06): moves the arm from HOLD to the lock position (LOCK_DEG, 90) while the flywheel spins up for the PRELOAD, so that salvo turns about 310 deg instead of 400 (median 1.08 s
     * against 1.37 s in the logs) with no time lost: the flywheel takes 1.1 s or more to reach the launch band and the arm needs about 0.6 s. Only for the preload: later salvos already start from the arm's rest
     * about 45 deg past HOLD (1.22 s), and a locked arm would block the stragglers the autos keep the intake open for. The queued salvo waits for the arm to stop, then runs from the lock. Does nothing
     * unless the arm is idle and calibrated.
     */
    public void preparePusherForLaunch() {
        if (pusher == null || !pusher.isCalibrated() || pusher.getState() != Pusher.State.HOLD) return;
        pusher.startLock();
        RunLog.event("COMMAND pusher to the lock position for the preload salvo (310 deg instead of 400): " + pusher.getLastCommand());
    }

    /**
     * AUTOS (2026-11-19, user): ask for the LAUNCH-READY position (Pusher.LAUNCH_READY_DEG, the same forward-only lock as the TeleOp's target lock) for the NEXT salvo only. The request is dropped when that salvo
     * starts (so the arm is not locked again, and the encoder re-home brings it back to HOLD with the intake open for the next pickup). Call it on the last stretch of the drive to a launch spot: the lock takes
     * 0.6 to 0.8 s and a locked arm blocks the intake. The queued launch waits for the arm to stop, then the salvo runs from the lock (about 259 deg from the launch-ready 141, 0.9 s, against 388 to 410 deg, 1.3 s, from HOLD).
     */
    public void requestLaunchReady() {
        lockOnceForLaunch = true;
        setPusherLockWanted(true);
    }

    /** The most jam back-offs per pusher move (the autos use Pusher.JAM_RETRIES_AUTO). */
    public void setJamRetries(int n) {
        if (pusher != null) pusher.setMaxJamRetries(n);
    }

    public boolean isRejectActive() {
        return rejectActive;
    }

    /** True while the pusher turns through a salvo, from its start to the next hold position (Pusher.isInLaunchSweep). */
    public boolean isLaunchSweep() {
        if (mixedActive) return !(DRIVE_HOLD_ENDS_AT_LAST_ELEMENT && mixed != null && mixed.isLastElementOut());   // the last element has left: the driver has the robot back while the arm finishes its travel
        return pusher != null && pusher.isInLaunchSweep();
    }

    public boolean isLaunchBusy() {
        return launchQueued || salvoActive;
    }

    /**
     * True while the robot is full. As set from 2026-12-06 (COUNT_BY_ENTRIES false) that is the second case below, the counter on CS1 to CS4. By the CS5 entry count (COUNT_BY_ENTRIES true, 2026-11-17 to 2026-12-06: ENTRY_CAPACITY entered since the track was last emptied; false while CS5 is missing or not answering),
     * or, with that switch off, by the counter on CS1 to CS4 (CAPACITY elements, confirmed; false when it is overridden or not reading). Unlike {@link #isEntryFull()} it does not depend on the
     * opmode acting on FULL: the autos end a jostle on it.
     */
    public boolean isFull() {
        return fullNow;
    }

    /**
     * Full by the one rule, on the steady load, without the confirmation time of {@link #isFull} (see FULL_BY_FIT): for what can be undone (the screen, the intake stop, the pre-ready move). With FULL_BY_FIT off:
     * the confirmed four-sensor full or the load keeper's width stop.
     */
    public boolean isFullNow() {
        return FULL_BY_FIT ? fullFast : (fullNow || (keeper != null && keeper.isWidthFull()));
    }

    /** How many elements the robot holds, by the count in use (COUNT_BY_ENTRIES: the CS5 entry count; else the counter on CS1 to CS4); -1 when that count is missing or not answering. For log lines. */
    public int getHeldCount() {
        if (COUNT_BY_ENTRIES) return getShownCount();
        return counter == null || !counter.isValid() ? -1 : counter.count();
    }

    // ---- per-loop update ----

    public void update(Pose2d pose) {
        exitPose = pose;
        long profiled = LoopProfiler.start();
        try {
            updateAll(pose);
        } finally {
            LoopProfiler.stop("mechanisms", profiled);   // the sections below (mech.*) are inside this one
        }
    }

    private void updateAll(Pose2d pose) {
        warnings.clear();
        warningCodes.clear();
        if (flywheelPosition != null && flywheelPosition.isConfigured() && flywheelPosition.target() == null) {
            flywheelPosition.set(FlywheelPosition.Element.POLLEN);   // the safety net: no opmode has commanded it yet
            RunLog.event("COMMAND flywheel position POLLEN (first update: nothing had commanded it)");
        }

        // the element counter reads one sensor every READ_PERIOD_MS (never more than one per loop)
        boolean full = false;
        if (counter != null) {
            if (pusher != null && pusher.isCalibrated()) {
                double angle = pusher.getAngleDeg();
                counter.setArmNear(angle <= ARM_NEAR_AHEAD_DEG || angle >= 360.0 - ARM_NEAR_BEHIND_DEG);
            }
            long profiledCounter = LoopProfiler.start();
            counter.setSweep(salvoActive || rejectActive || preReadyMoving || (launchQueued && pusher != null && pusher.isPositionMoveActive()));   // the load slides past CS4: read CS4 more often (a hub write at a change)
            counter.update();
            LoopProfiler.stop("mech.counter", profiledCounter);
            updatePollenFlag();   // one color sensor read every READ_PERIOD_MS, so the maximum is the read (in a sweep CS4's burst on every loop, and a second read on every second loop)
            if (TRACK_READ_LOG && counter.readSeq() != trackReadSeq) {   // a line for the read just made
                trackReadSeq = counter.readSeq();
                for (String line : counter.readLines(pusher != null && pusher.isCalibrated() ? pusher.getAngleDeg() : Double.NaN)) RunLog.event(line);   // two in a sweep loop (CS4 and one of the others)
            }
            updateSureNectar();   // the sure-nectar rule (AUTO_EJECT_OPPONENT, the alliance check), on every read made
            if (!cs4RateProblemLogged && counter.cs4RateProblem() != null) {
                cs4RateProblemLogged = true;
                RunLog.event("SWEEP READING: the colour rate of CS4 could not be set (" + counter.cs4RateProblem() + "): CS4 stays as it was, the rest of the sweep reading goes on");
            }
            if (!cs4BurstProblemLogged && counter.cs4BurstProblem() != null) {   // ElementCounter.CS4_BURST_READ (2026-12-08)
                cs4BurstProblemLogged = true;
                RunLog.event("CS4 BURST READ OFF after " + counter.cs4Bursts() + " bursts: " + counter.cs4BurstProblem());
            }
            if (counterOverride) {
                warn(WarningCode.COUNTER_OVERRIDE, "COUNTER OVERRIDE: no 4-element stop and no element warnings; the intake runs until you turn it off");
            } else if (!counter.isValid()) {
                warn(WarningCode.COUNTER_NOT_READING, "ELEMENT COUNTER NOT READING: there is no 4-element stop (count by eye; hold the left trigger to push extras out)");
            } else {
                if (!COUNT_BY_ENTRIES) {
                    full = FULL_BY_FIT ? fullSure : counter.isFull();   // FULL_BY_FIT: the confirmed answer of the last loop (it is worked out below, once the load string is known)
                    if (!launchQueued && !salvoActive) carriedShown = 0;
                    int shownFull = Math.max(counter.count(), Math.max(carriedShown, fullHeldAtReady && carriedFor(carriedLoad, tracker.decided()) != null ? carriedLoad.length() : 0));   // CARRY_LOAD_AT_READY
                    if (full) warn(WarningCode.FULL, "FULL: " + shownFull + " elements held");
                }
                int opponentAt = OPPONENT_WARN_SURE_ONLY ? (RunLog.seconds() < opponentSureUntilSec ? opponentSureCs : 0)
                        : counter.opponentNectarAt(ownNectarIsBlue());   // the alliance's colour, or the auto's alliance check
                if (opponentAt > 0) warn(WarningCode.OPPONENT_NECTAR, "OPPONENT NECTAR at sensor " + opponentAt + " (CS" + opponentAt + "): reject (operator LB + RB)");
            }
        }

        if (entries != null) {
            entries.touch();   // starts the thread on the first call (nothing is read in INIT) and keeps it alive
            if (entries.isPaused() != salvoActive) RunLog.event(salvoActive ? "CS5 ENTRY COUNTER paused for the salvo (no reads; counting resumes when the signal is back at the empty level)" : "CS5 ENTRY COUNTER reads again after the salvo");
            entries.setPaused(salvoActive);   // no CS5 reads through a salvo: the hub is the pusher's and the flywheel's then (2026-11-19, first made for the CS2 launch reads, which are gone)
            updateEntries();
        }
        if (beamBreak != null) beamBreak.update();   // one digital read per loop (it comes with the bulk read)
        if (beamThread != null && beamThreadAllowed) {   // logged only
            beamThread.setPaused(BEAM_THREAD_PAUSE_IN_SALVO && salvoActive);
            beamThread.touch();   // starts the thread on the first call (nothing is read in INIT); it ends by itself when the opmode does
            beamThread.drainToLog();
            if (!beamThreadAnnounced) {
                beamThreadAnnounced = true;
                beamThreadStatsClock.reset();
                RunLog.event(String.format(Locale.US, "BEAM THREAD on (logged only, nothing acts on it): %s, a read every %.1f ms, blocks under %.0f ms apart are one element, %s", beamThread.how(), beamThread.pollMs(),
                        BeamBreak.THREAD_MERGE_GAP_MS, BEAM_THREAD_PAUSE_IN_SALVO ? "no reads while a salvo runs" : "read through the salvos too"));
            } else if (BEAM_THREAD_STATS_SEC > 0.0 && beamThreadStatsClock.seconds() >= BEAM_THREAD_STATS_SEC) {
                beamThreadStatsClock.reset();
                RunLog.event("BEAM THREAD " + beamThread.stats());
            }
        }
        if (cs1FlagAllowed && counter != null && counter.isValid() && !counterOverride) {   // logged only
            if (!cs1FlagAnnounced) {
                cs1FlagAnnounced = true;
                RunLog.event(String.format(Locale.US, "CS1 FULL FLAG on (logged only, nothing acts on it): dwell %.1f s, gate mask %d, not judged in a launch, a reject, a clear, an outtake, an arm move, with the arm more than %.0f deg past the HOLD, nor %.1f s after; the feed wheel %s",
                        Cs1FullFlag.DWELL_SEC, Cs1FullFlag.GATE_MASK, CS1_FLAG_MAX_ARM_DEG, CS1_FLAG_IGNORE_AFTER_SEC, feedWheel != null ? "runs with the intake" : "is NOT there"));
            }
            boolean busy = partialStage != 0 || salvoActive || launchQueued || rejectActive || preReadyActive || preReadyMoving || (keeperAllowed && keeper.isClearing()) || (intake != null && intake.getMode() == Intake.Mode.OUT)
                    || pusher == null || !pusher.isCalibrated() || pusher.getState() != Pusher.State.HOLD || pusher.getAnglePastHoldDeg() > CS1_FLAG_MAX_ARM_DEG;
            if (busy) cs1BusyClock.reset();
            boolean gate = true;
            for (int g = 0; g < ElementCounter.N; g++) {
                if ((Cs1FullFlag.GATE_MASK & (1 << g)) == 0) continue;
                ElementCounter.Slot gs = counter.slot(g);
                if (gs == ElementCounter.Slot.EMPTY || gs == ElementCounter.Slot.PUSHER_ARM) gate = false;
            }
            cs1Flag.update(RunLog.seconds(), counter.readCount(0), counter.slot(0), gate, busy || cs1BusyClock.seconds() < CS1_FLAG_IGNORE_AFTER_SEC);
        }
        if (COUNT_BY_ENTRIES) {   // full by the CS5 entry count alone (after updateEntries, so this loop's entries are in)
            full = entries != null && entries.isStarted() && entries.isHealthy() && heldByEntries >= ENTRY_CAPACITY;
            if (full) warn(WarningCode.FULL, "FULL: " + heldByEntries + " elements held (CS5 entry count)");
        }

        if (counter != null && !baselinesLogged) {
            baselinesLogged = true;
            RunLog.event("COUNTER baselines: " + ElementCounter.describeBaselines() + " | presence ON at shift " + ElementCounter.COLOR_SHIFT_ON + ", OFF below " + ElementCounter.COLOR_SHIFT_OFF);
            RunLog.event(String.format(Locale.US, "TRACK READ log %s: TR <sensor> <letter> <red> <green> <blue> <alpha> (thousandths) <distance cm> <arm deg> [s = a read in a sweep, f = CS4 at 25 ms, b = CS4 by its burst read] | CS4 %s | sweep reading %s",
                    TRACK_READ_LOG ? "ON" : "off", ElementCounter.CS4_BURST_READ ? "by one burst read (15 bytes) at all times" : "by the SDK (three transactions)", !ElementCounter.SWEEP_READING ? "off"
                            : ElementCounter.CS4_EVERY_LOOP_IN_SWEEP
                            ? String.format(Locale.US, "ON in a salvo, a reject and the arm's ready move: every %.0f ms (0 = every loop) CS4, and one of CS1 to CS3 too in one of %d, CS4's colour every %s",
                                    ElementCounter.SWEEP_READ_PERIOD_MS, Math.max(1, ElementCounter.SWEEP_OTHER_EVERY), ElementCounter.CS4_FAST_IN_SWEEP ? "25 ms" : "100 ms (as always)")
                            : String.format(Locale.US, "ON in a salvo, a reject and the arm's ready move: a read every %.0f ms (0 = every loop), CS4 one read in %d, CS4's colour every %s",
                                    ElementCounter.SWEEP_READ_PERIOD_MS, Math.max(2, ElementCounter.SWEEP_CS4_EVERY), ElementCounter.CS4_FAST_IN_SWEEP ? "25 ms" : "100 ms (as always)")));
        }
        if (counter != null && HEALTH_LOG_SEC > 0.0 && counter.isValid() && !counterOverride && !counter.isFrozen() && counter.count() == 0 && healthTimer.seconds() >= HEALTH_LOG_SEC) {
            healthTimer.reset();
            boolean armNear = pusher != null && pusher.isCalibrated() && (pusher.getAngleDeg() <= ARM_NEAR_AHEAD_DEG || pusher.getAngleDeg() >= 360.0 - ARM_NEAR_BEHIND_DEG);
            RunLog.event(String.format(Locale.US, "COUNTER EMPTY shift %.3f %.3f %.3f %.3f | alpha %.3f %.3f %.3f %.3f | dist %.1f %.1f %.1f %.1f | arm %s",
                    counter.colorShift(0), counter.colorShift(1), counter.colorShift(2), counter.colorShift(3),
                    counter.lastAlpha(0), counter.lastAlpha(1), counter.lastAlpha(2), counter.lastAlpha(3),
                    counter.lastDistCm(0), counter.lastDistCm(1), counter.lastDistCm(2), counter.lastDistCm(3), armNear ? "near CS4" : "clear"));
        }

        if (counter != null && counter.isValid() && counter.count() != prevCount) {
            if (prevCount >= 0) RunLog.event("ELEMENTS " + prevCount + " -> " + counter.count() + "  stack " + counter.slotsCompact() + " (CS1..CS4)");
            prevCount = counter.count();
        }
        // TRACK RAW: the raw readings behind the slot text, at every change of it and once a second while a reading is unclear
        if (TRACK_RAW_LOG && counter != null && counter.isValid()) {
            String slotsNow = counter.slotsCompact();
            boolean changed = !slotsNow.equals(trackRawLast);
            if (changed || (counter.hasUnclearReading() && trackRawClock.seconds() >= TRACK_RAW_STANDING_SEC)) {
                RunLog.event(String.format(Locale.US, "TRACK RAW %s (load %s, arm %.0f deg past the HOLD%s) | %s", changed ? (trackRawLast.isEmpty() ? "-" : trackRawLast) + " -> " + slotsNow : slotsNow + " standing",
                        counter.sensedLetters().isEmpty() ? "-" : counter.sensedLetters(), pusher != null && pusher.isCalibrated() ? pusher.getAnglePastHoldDeg() : Double.NaN, salvoActive ? ", salvo" : "", counter.rawDetail()));
                trackRawLast = slotsNow;
                trackRawClock.reset();
            }
        }

        if (autoTarget && fixedDistanceIn <= 0.0) {
            HiveTarget near = HiveTarget.nearestOf(blueAlliance, pose);
            if (near != openCell && (openCell.isBlue() != blueAlliance
                    || near.distanceFrom(pose) + AUTO_TARGET_HYSTERESIS_IN < openCell.distanceFrom(pose))) {
                setOpenCell(near);
            }
        }
        // nectar mode: decided only while idle, so a salvo of a mixed load does not change its position or speed as the elements leave
        boolean nectarModeOn = NECTAR_MODE && useLaunchMap && !speedSetByOpMode;
        boolean mixedUsable = MIXED_SALVO_ENABLED && mixedAllowed && mixed != null && nectarModeOn && flywheelPosition != null && flywheelPosition.isConfigured();
        trackerOn = LoadTracker.ENABLED && keeperAllowed && mixedAllowed && counter != null && counter.isValid();
        // 2026-12-07 (code review): the launch-ready move belongs to a queued launch and readyMoving was cleared only inside the queued-launch block below and by the next launch request. A reject that cancelled
        // the queued launch during the move left it set: the tracker stayed frozen with the old load (FULL and the intake stop with it), and the pre-ready move and the LoadKeeper stayed off, until the next launch.
        if (recheckPending && !launchQueued) recheckPending = false;
        if (readyMoving && !launchQueued) {
            readyMoving = false;
            RunLog.event("LAUNCH READY move dropped: the launch is no longer queued");
        }
        if (trackerOn) {
            boolean trackerFrozen = (launchQueued && !gatePending) || preReadyMoving || salvoActive || rejectActive || manualCalibration || counterOverride || firmHold || readyMoving || rehoming || manualOuttake || lockState != LockState.NONE
                    || (pusherCheck != null && pusherCheck.isActive()) || keeper.isArmBusy() || (pusher != null && !pusher.isStopped());
            trackerFrozenNow = trackerFrozen;
            tracker.update(counter, Clock.nanoTime() * 1e-9, trackerFrozen);
            if (!launchQueued && !salvoActive && tracker.isSteady()) steadyLetters = tracker.decided();
            double dNow = Clock.nanoTime() * 1e-9;
            if (!trackerFrozen && tracker.isSteady()) {
                String carriedK = fullHeldAtReady ? carriedFor(carriedKinds, tracker.kinds()) : null;   // CARRY_LOAD_AT_READY: at the ready angle the driver sees the load held before the move
                driverLoad = (carriedK != null ? carriedK : tracker.kinds()).replace('u', '?');
                driverFirm = tracker.isFirm();
                if (driverFirm) driverFirmT = dNow;
            } else if (salvoActive || rejectActive || dNow - driverFirmT > DRIVER_COUNT_STALE_SEC) {
                driverFirm = false;   // frozen too long or by a salvo: the number is the last one the tracker had
            }
        } else if (!launchQueued && !salvoActive && counter != null && counter.isValid()) {
            driverLoad = counter.sensedLetters();   // no tracker: the sensors' letters, never firm
            driverFirm = false;
            String now = counter.sensedLetters();
            if (!now.equals(pendingLetters)) {
                pendingLetters = now;
                lettersClock.reset();
            } else if (!now.equals(steadyLetters) && lettersClock.seconds() >= MIXED_STEADY_SEC) {
                steadyLetters = now;
            }
        }
        // FULL BY FIT: one more pollen would not fit (see FULL_BY_FIT)
        boolean countUsable = FULL_BY_FIT && counter != null && counter.isValid() && !counterOverride;
        if (!countUsable) fullLetters = "";
        else if (trackerOn) {
            if (!launchQueued && !salvoActive && tracker.isSteady()) fullLetters = tracker.kinds();   // P, N, u: an undecided element is a pollen for this (doubt delays full)
        } else fullLetters = steadyLetters;
        fullFast = countUsable && LoadKeeper.fitsNoMore(fullLetters);
        if (FULL_HOLD_AT_READY && countUsable && trackerOn) {
            boolean armAtReady = preReadyActive && (!preReadyMoving || preReadyForward);
            boolean loadLeaving = launchQueued || salvoActive || mixedActive || rejectActive || manualOuttake || (keeper != null && keeperAllowed && keeper.isClearing());
            if (fullHeldAtReady) {
                int heldNow = getHeldCount();
                String why = null;
                if (loadLeaving) why = "the load leaves (a launch, a reject, an outtake or a clear)";
                else if (!armAtReady) why = "the arm left the ready position";
                else {
                    boolean dropNow = heldNow >= 0 && heldNow <= fullHeldLetters.length() - FULL_HOLD_DROP && pusher != null && pusher.isStopped();
                    if (!dropNow) fullHoldDropSinceT = -1.0;
                    else if (fullHoldDropSinceT < 0.0) fullHoldDropSinceT = RunLog.seconds();
                    else if (RunLog.seconds() - fullHoldDropSinceT >= FULL_HOLD_DROP_SEC) why = String.format(Locale.US, "the track has read %d of the %d held for %.1f s", heldNow, fullHeldLetters.length(), FULL_HOLD_DROP_SEC);
                }
                if (why != null) {
                    fullHeldAtReady = false;
                    if (!launchQueued && !salvoActive) {   // a launch takes the carried load to its gate; anything else ends it
                        carriedLoad = "";
                        carriedKinds = "";
                    }
                    RunLog.event("FULL HOLD AT READY over: " + why + " (load now " + (fullLetters.isEmpty() ? "-" : fullLetters) + ")");
                } else {
                    fullLetters = fullHeldLetters;
                    fullFast = true;
                }
            } else if (fullFast && armAtReady && !loadLeaving) {
                fullHeldAtReady = true;
                fullHoldDropSinceT = -1.0;
                fullHeldLetters = fullLetters;
                fullHeldDecided = tracker.decided();
                carriedLoad = fullHeldDecided;
                carriedKinds = tracker.kinds();
                RunLog.event(String.format(Locale.US, "FULL HOLD AT READY: the load %s stays full while the arm is at the ready position (the move carries the stack forward and CS1 may read empty there); over at a launch, a reject, an outtake, a clear, the arm leaving, or %d fewer held", fullLetters, FULL_HOLD_DROP));
            }
        } else if (fullHeldAtReady) {
            fullHeldAtReady = false;
        }
        if (!fullHeldAtReady && !launchQueued && !salvoActive && !carriedLoad.isEmpty()) {   // the hold is gone with no launch to take the load
            carriedLoad = "";
            carriedKinds = "";
        }
        boolean fitForSure = countUsable && (trackerOn ? fullFast : LoadKeeper.fitsNoMore(counter.sensedLetters()));
        // an arm move restarts the confirmation (FULL_RECONFIRM_AFTER_ARM_MOVE): the confirmed answer is earned again with the arm still
        boolean armMovesNow = FULL_RECONFIRM_AFTER_ARM_MOVE && trackerOn && pusher != null && !pusher.isStopped();
        if (armMovesNow && fullSure && !fullRestartLogged) {
            fullRestartLogged = true;
            RunLog.event(String.format(Locale.US, "FULL confirmation restarted: the arm moves (load %s); confirmed again after %.1f s with the arm still", fullLetters.isEmpty() ? "-" : fullLetters, FULL_CONFIRM_SEC));
        }
        if (!armMovesNow) fullRestartLogged = false;
        if (fitForSure) {
            fullNotFitClock.reset();
            if (!fullFitPending || armMovesNow) {
                fullFitPending = true;
                fullFitClock.reset();
            }
            fullSure = fullFitClock.seconds() >= FULL_CONFIRM_SEC;
        } else if (!(fullSure && fullNotFitClock.seconds() < FULL_RELEASE_SEC)) {
            fullFitPending = false;
            fullSure = false;
        }
        if (fullFast != fullFastLogged) {
            fullFastLogged = fullFast;
            RunLog.event(fullFast ? String.format(Locale.US, "FULL by fit: the load %s takes %.0f deg and one more pollen (%.1f) would pass the capacity %.0f", fullLetters, LoadKeeper.widthOfLetters(fullLetters),
                    MixedSalvo.W_POLLEN_DEG, LoadKeeper.TRACK_CAPACITY_DEG) : "FULL by fit over (the load reads " + (fullLetters.isEmpty() ? "-" : fullLetters) + ")");
        }
        if (fullSure != fullSureLogged) {
            fullSureLogged = fullSure;
            RunLog.event(fullSure ? String.format(Locale.US, "FULL CONFIRMED: one more pollen has not fitted for %.1f s (load %s, track sensors %s)", FULL_CONFIRM_SEC, fullLetters.isEmpty() ? "-" : fullLetters,
                    counter == null ? "-" : counter.slotsCompact()) : "FULL no longer confirmed");
        }
        mixedUsableNow = mixedUsable;
        boolean mixedLoadNow = mixedUsable && isMixedLetters(steadyLetters);
        if (!launchQueued) {
            gatePending = false;
            startHeld = false;
        }
        if (forcedNectar && !launchQueued && !salvoActive) {
            forcedNectar = false;
            RunLog.event("EJECT over: the load type follows the sensors again" + (slowEject ? " (the auto-eject: the flywheel back to the launch speed)" : ""));
            resetLoadTypeToPollen("the eject is over");
        }
        if (slowEject && !forcedNectar) {
            slowEject = false;
            autoEjectText = "";
        }
        if (slowEject) warn(WarningCode.AUTO_EJECT, autoEjectText);
        if (ownNectarBlue != null && ownNectarBlue != blueAlliance) warn(WarningCode.NECTAR_COLOUR_FROM_AUTO, "OUR NECTAR IS " + (ownNectarBlue ? "BLUE" : "RED") + " (the auto's alliance check), not the alliance's colour");
        boolean typeConfident = !(trackerOn && LOAD_TYPE_CONFIDENT_ONLY) || (tracker.isFirm() && tracker.size() > 0 && (aimLockHeld || (FULL_BY_FIT ? fullFast : keeper.isWidthFull() || tracker.size() >= ElementCounter.CAPACITY)));
        if (nectarModeOn && !launchQueued && !salvoActive && assumedLoad != null && !assumedLoad.isEmpty()) {
            // an auto's assumed load (setAssumedLoad, 2026-12-10): the flywheel and the servo get ready for its FIRST element from the moment it is set (the 02:24 Daryl run: the nectar read during the swoop sent
            // the flywheel to the nectar speed, and the mixed salvo then waited about 0.7 s for it to come down to the pollen speed)
            boolean nectarNow = assumedLoad.charAt(0) != 'P';
            if (nectarNow != nectarLoad) {
                nectarLoad = nectarNow;
                RunLog.event("LOAD TYPE -> " + (nectarLoad ? "NECTAR" : "POLLEN") + " (the ASSUMED load " + assumedLoad + ")");
            }
        } else if (nectarModeOn && !launchQueued && !salvoActive && counter != null && counter.isValid() && typeConfident) {
            boolean nectarNow = mixedLoadNow ? steadyLetters.charAt(0) != 'P' : trackerOn ? steadyLetters.indexOf('N') >= 0 : counter.hasNectar();   // a mixed load starts with the type of its FIRST element
            if (nectarNow != nectarLoad) {
                nectarLoad = nectarNow;
                RunLog.event("LOAD TYPE -> " + (nectarLoad ? "NECTAR" : "POLLEN") + " (counter stack " + counter.slotsCompact() + ", tracker " + (trackerOn ? tracker.decided() + " kinds " + tracker.kinds() : "off") + ", " + (aimLockHeld ? "aim lock held" : "track full") + ")");
            }
        }
        if (nectarModeOn && !mixedActive && flywheelPosition != null && flywheelPosition.isConfigured()) {
            flywheelPosition.set(nectarLoad || (flyJamNectarTry && flyJam == FlyJam.VERIFY) ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);   // moves only when the load type (or its position) changed; FLY_JAM_NO_REVERSE holds NECTAR during its try
        }
        lastDistance = fixedDistanceIn > 0.0 ? fixedDistanceIn : dashDistanceIn > 0.0 ? dashDistanceIn : openCell.distanceFrom(pose);
        double nectarDeltaHere = nectarDeltaAt(lastDistance);   // flat, or by the distance where allowed (2026-12-09 late)
        double nectarDelta = nectarModeOn && nectarLoad ? nectarDeltaHere : 0.0;
        boolean mapAvailable = useLaunchMap && !LaunchMap.isEmpty();
        lastSetpoint = mapAvailable ? Math.max(0.0, LaunchMap.velocityFor(lastDistance) + LaunchLaw.SPEED_OFFSET + speedTrim + nectarDelta) : manualSetpoint;   // SPEED_OFFSET: -5 (user, 2026-12-10 late)
        // the 2-D launch grid: looked up every loop (so its answer can be logged beside the map's), used only when the switch is on and it has a speed for this spot
        // during a Hive Dash it is looked up for the launch spot, so the flywheel is at its speed on arrival (as the map's dash distance does); in backup mode (no pose) there is no grid
        boolean dashSpot = dashDistanceIn > 0.0 && !Double.isNaN(dashSpotX);
        // (2026-11-16) with the grid off its answer is only wanted for the log, a few times a second: the spot is remembered here and getGridResult() looks it up when asked (it was looked up on
        // every loop: a scan of the triangles and, outside the spots, a formatted note each time)
        gridCell = openCell;
        gridX = dashSpot ? dashSpotX : pose.position.x;
        gridY = dashSpot ? dashSpotY : pose.position.y;
        gridNow = isGridOn() && fixedDistanceIn <= 0.0 ? lookupLaunch(gridCell, gridX, gridY) : null;
        gridSpeedUsed = gridNow != null && gridNow.hasValues();
        if (gridSpeedUsed) {
            lastSetpoint = Math.max(0.0, gridNow.speed + speedTrim + nectarDelta);
            mapAvailable = true;
        }
        // the speeds of the two types for a mixed salvo
        mixedPollenSp = Math.max(0.0, lastSetpoint - nectarDelta);
        mixedNectarSp = mixedPollenSp + (nectarModeOn ? nectarDeltaHere : 0.0);
        // a dead flywheel encoder: no closed loop, so every launch is the same base power (Flywheel.LOST_BASE_SETPOINT) moved only by the speed trim
        if (flywheel != null && flywheel.isEncoderLost()) {
            lastSetpoint = Math.max(0.0, Flywheel.LOST_BASE_SETPOINT + speedTrim);
            mixedPollenSp = lastSetpoint;
            mixedNectarSp = lastSetpoint;
        }
        if (slowEject && forcedNectar && (launchQueued || salvoActive)) lastSetpoint = AUTO_EJECT_SPEED;   // the auto-eject: the flywheel only coasts toward it (user: the speed is whatever it is)
        if (flywheel != null && !mapAvailable && !speedSetByOpMode) warn(WarningCode.LAUNCH_MAP_EMPTY, "Launch map empty: using the manual setpoint");
        if (flywheel != null && flywheel.isEncoderLost()) {
            warn(WarningCode.FLYWHEEL_ENCODER_LOST, String.format(Locale.US, "FLYWHEEL ENCODER LOST: open loop at a fixed power for %.0f ticks/s %+.0f (speed trim); every launch is the same, drive to the same spot", Flywheel.LOST_BASE_SETPOINT, speedTrim));
        } else if (flywheel != null && flywheel.isOpenLoop()) warn(WarningCode.FLYWHEEL_OPEN_LOOP, "FLYWHEEL OPEN LOOP: the speed sensor is ignored, ready is a timer");

        fullNow = full;

        // backup mode has nothing to do with the ramp (it used to sit inside the ramp's block below; moved out 2026-12-07)
        if (poseOverride) warn(WarningCode.BACKUP_MODE, String.format(Locale.US, "BACKUP MODE (no pose): robot-oriented drive, launch speed fixed for %.0f in, no target lock; service the robot", fixedDistanceIn));
        // rule 5: remembered stow
        if (ramp != null) {
            if (!ramp.isConfigured()) warn(WarningCode.RAMP_NOT_CONFIGURED, "Ramp positions not measured: it will not move");
            if (stowPending) {
                if (poseOverride || Ramp.isClearOfFlower(pose)) {
                    ramp.stow();
                    stowPending = false;
                    RunLog.event(poseOverride ? "RAMP stowing (pose override)" : "RAMP stowing (clear of the flowers)");
                } else {
                    warn(WarningCode.STOW_WAITING, "Stow waiting: robot not clear of a flower yet");
                }
            }
        }

        // pusher events and warnings
        if (pusher != null) {
            if (!pusher.isCalibrated()) warn(WarningCode.PUSHER_NOT_CALIBRATED, "Pusher not calibrated: salvos and rejects disabled");
            if (pusher.isStalled()) warn(WarningCode.PUSHER_STALLED, "Pusher STALLED: clear it before the next move");
            if (pusher.isJamUnresolved()) warn(WarningCode.PUSHER_JAMMED, "Pusher JAMMED: the arm could not be freed; reject (operator LB + RB) or launch again");
            // finished means stopped, wherever it came to rest: not "within the HOLD tolerance", which a salvo that
            // lands a few degrees past HOLD never satisfies
            boolean pusherIdle = pusher.isStopped();
            if (salvoActive && flywheel != null) salvoMinSpeed = Math.min(salvoMinSpeed, flywheel.getVelocity());
            updateFlywheelJam();
            if (rejectActive && pusherIdle) {
                rejectActive = false;
                RunLog.event("REJECT done: " + pusher.getLastResult() + " | " + pusher.getLastSettle());
                if (VETO_FORBIDS_POLLEN) {
                    pollenFlag.reset();   // the reject has emptied the track: a veto from what it held ends here (a clean salvo clears it the same way)
                    pollenFlagShown = null;
                }
                resetEntryHeld("a reject finished");
            }
            if (salvoActive && mixedActive && !mixed.isActive()) {
                // the mixed salvo is over (done, or stopped by a stalled flywheel or a faulted pusher): its last move has ended
                mixedActive = false;
                if (mixed.getState() == MixedSalvo.State.FAILED) {
                    lastMixedFailed = true;
                    RunLog.event("MIXED SALVO did not finish: " + mixed.getResult());
                    logLaunchSummary("MIXED FAILED: " + mixed.getResult());
                    if (pusher.isStalled() || !pusher.isStopped()) pusher.cancelMove();
                    salvoNotCompleted("the mixed salvo failed: " + mixed.getResult());
                }
            }
            if (salvoActive && !mixedActive && pusherIdle) {
                salvoActive = false;
                salvosDone++;
                RunLog.event(String.format(Locale.US, "SALVO done: lowest flywheel speed %.0f ticks/s | %s | %s",
                        salvoMinSpeed, pusher.getLastResult(), pusher.getLastSettle()));
                logLaunchSummary(pusher.isGaveUp() ? (pusher.isJamUnresolved() ? "GAVE UP: pusher jam" : "GAVE UP: move timeout") : "done");
                lastSalvoDoneT = RunLog.seconds();
                lastSalvoClean = !pusher.isGaveUp() && !lastMixedFailed;
                if (!pusher.isGaveUp() && !lastMixedFailed) {
                    pollenFlag.reset();   // the load has left: the pollen-only flag starts again (a veto is kept after a salvo that did not finish: what it saw may still be there)
                    pollenFlagShown = null;
                }
                if (pusher.isGaveUp()) salvoNotCompleted(pusher.isJamUnresolved() ? "the pusher gave up on a jam" : "the pusher gave up on the move timeout");
                boolean firmNow = keeperAllowed && FIRM_HOLD_ENABLED && (lastSalvoMixed || FIRM_HOLD_AFTER_EVERY_SALVO) && !lastMixedFailed && !pusher.isGaveUp() && !pusher.isStalled() && pusher.isCalibrated() && !lockWanted && !launchQueued;
                if (firmNow) {
                    beginFirmHold(PUSHER_CHECK_ENABLED && AUTO_PUSHER_CHECK && pusherCheck != null, "after the salvo");
                } else if (PUSHER_CHECK_ENABLED && AUTO_PUSHER_CHECK && pusherCheck != null && checkAfterSalvo) {
                    checkPending = true;
                    checkTimer.reset();
                } else if ((!PUSHER_CHECK_ENABLED || !checkAfterSalvo) && !lockWanted) {
                    startRehomeAfterSkippedCheck();   // no check to bring the arm back to HOLD: the encoder does it (only when a target lock or a Hive Dash is not asking for the launch-ready lock)
                }
                if (autoStopAfterSalvo) {
                    stopScheduled = true;
                    stopTimer.reset();
                }
            }
            if (pusher.isStalled()) {
                if (salvoActive || rejectActive) {
                    RunLog.event("PUSHER STALLED during a " + (salvoActive ? "salvo" : "reject") + ": " + pusher.getLastResult());
                }
                if (salvoActive) logLaunchSummary("pusher faulted");
                if (salvoActive) salvoNotCompleted("the pusher faulted");
                if (mixedActive) {
                    mixed.cancel("the pusher faulted");
                    mixedActive = false;
                }
                salvoActive = false;
                rejectActive = false;
            }
            if (pusher.getState() != prevPusherState) {
                RunLog.event("PUSHER state " + prevPusherState + " -> " + pusher.getState());
                prevPusherState = pusher.getState();
            }
        }

        // the firm HOLD move: back to the HOLD and again until the arm rests within the tolerance, then the pusher check
        if (firmHold && pusher != null) {
            if (launchQueued || rejectActive || manualOuttake || pusher.isStalled() || pusher.isGaveUp()) {
                RunLog.event("FIRM HOLD dropped: " + (launchQueued ? "a launch is queued" : rejectActive ? "a reject started" : manualOuttake ? "the operator is outtaking" : "the pusher faulted"));
                firmHold = false;
            } else if (!pusher.isPositionMoveActive()) {
                double err = pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
                if (Math.abs(err) > FIRM_HOLD_TOL_DEG && firmTries < FIRM_HOLD_TRIES) {
                    firmTries++;
                    RunLog.event(String.format(Locale.US, "FIRM HOLD: the arm stopped %.1f deg past a HOLD (%s), more than %.1f: move again (try %d of %d)", err, pusher.getLastResult(), FIRM_HOLD_TOL_DEG, firmTries, FIRM_HOLD_TRIES));
                    pusher.startPositionMove(pusher.getNearestRestTicks());
                } else {
                    firmHold = false;
                    RunLog.event(String.format(Locale.US, "FIRM HOLD done: the arm is %.1f deg past a HOLD (%s)%s", err, pusher.getLastResult(), Math.abs(err) > FIRM_HOLD_TOL_DEG ? ", NOT FIRM after " + firmTries + " tries" : ", firm"));
                    if (firmCheckAfter) {
                        checkPending = true;
                        checkTimer.reset();
                    }
                }
            }
        }

        // the pusher check: after a salvo, once the robot is empty and idle, look for the arm at CS4 and correct a slipped zero
        if (pusherCheck != null && pusher != null) {
            if (!startupCheckConsidered) {
                startupCheckConsidered = true;
                if (PUSHER_CHECK_ENABLED && AUTO_PUSHER_CHECK && AUTO_STARTUP_CHECK && !Pusher.isZeroVerified()) {
                    checkPending = true;   // the same wait as after a salvo: empty robot, nothing else going on, within CHECK_WAIT_SEC
                    checkTimer.reset();
                    RunLog.event("PUSHER CHECK wanted at start: the zero has not been verified against CS4 since it was set");
                }
            }
            // the intake may be running (the operator's toggle, or the ramp deployed): the check still runs, and aborts if an element shows up
            boolean busy = partialStage != 0 || launchQueued || salvoActive || rejectActive || manualOuttake || counterOverride || pusher.isStalled();
            boolean counterOk = counter != null && counter.isValid();
            counter.ignoreArmSensorCount(pusherCheck.isActive() || rehoming);
            counter.ignoreAllCount(pusherCheck.isSweeping());   // the arm passes CS1 to CS3 in a sweep and reads as an element there
            if (rehoming) {
                if (pusher.isStalled() || pusher.isGaveUp() || launchQueued || salvoActive || rejectActive || manualOuttake) {
                    rehoming = false;
                    pusher.cancelMove();
                    RunLog.event("PUSHER RE-HOME stopped: " + (launchQueued || salvoActive || rejectActive || manualOuttake ? "the robot is busy again" : "the pusher faulted or gave up")
                            + " (the arm is " + String.format(Locale.US, "%.1f", pusher.getAnglePastHoldDeg()) + " deg past HOLD)");
                } else if (pusher.isStopped()) {
                    rehoming = false;
                    counter.ignoreCountFor(CHECK_COUNT_HOLDOFF_SEC);
                    RunLog.event("PUSHER RE-HOME done: the arm is " + String.format(Locale.US, "%.1f", pusher.getAnglePastHoldDeg()) + " deg past HOLD");
                }
            }
            boolean checkActiveNow = pusherCheck.isActive();
            if (checkActiveNow && !checkWasActive) {
                checkKindReadsAtStart = counter.kindReadCount();
                checkBeamAtStart = beamBreak != null ? beamBreak.count() : 0;
            }
            checkWasActive = checkActiveNow;
            long kindReadsInCheck = counter.kindReadCount() - checkKindReadsAtStart;
            int beamInCheck = beamBreak != null ? beamBreak.count() - checkBeamAtStart : 0;
            if (pusherCheck.isActive()) {
                if (busy) pusherCheck.abort("the robot is busy again");
                else if (CHECK_ABORT_ON_ELEMENT && (kindReadsInCheck >= CHECK_ABORT_KIND_READS || (CHECK_ABORT_ON_BEAM && beamInCheck > 0) || (counterOk && counter.count() > 0)))
                    pusherCheck.abortInPlace(String.format(Locale.US, "an element came in (%d pollen/nectar read(s) on the track since the check began, %d beam break block(s), count %d, track %s)", kindReadsInCheck, beamInCheck,
                            counterOk ? counter.count() : -1, counterOk ? counter.slotsCompact() : "-"));
                else if (counterOk && counter.count() > 0) pusherCheck.abort("an element is in the robot");
                else pusherCheck.update();
            } else if (checkPending) {
                if (pusher.isGaveUp()) {
                    checkPending = false;
                    RunLog.event("PUSHER CHECK skipped: the pusher gave up on its last move and stays where it is until the next salvo or reject");
                } else if (busy) {
                    checkPending = false;
                    RunLog.event("PUSHER CHECK skipped: the robot is busy");
                } else if (counterOk && counter.count() == 0 && pusher.isStopped() && checkTimer.seconds() >= CHECK_SETTLE_SEC) {
                    checkPending = false;
                    if (!pusherCheck.start()) RunLog.event("PUSHER CHECK could not start: " + pusherCheck.startRefusal());
                } else if (checkTimer.seconds() > CHECK_WAIT_SEC) {
                    checkPending = false;
                    RunLog.event("PUSHER CHECK skipped: the robot did not read empty within " + CHECK_WAIT_SEC + " s");
                    startRehomeAfterSkippedCheck();
                }
            }
            if (pusherCheck.takeFinished()) {
                counter.ignoreCountFor(CHECK_COUNT_HOLDOFF_SEC);
                if (keeperAllowed && FIRM_HOLD_ENABLED && FIRM_HOLD_AFTER_CHECK && !firmHold && !launchQueued && !salvoActive && !rejectActive && counterOk && counter.count() == 0 && pusher.isCalibrated() && !pusher.isStalled()
                        && Math.abs(pusher.getAnglePastRestDeg()) > FIRM_HOLD_TOL_DEG) {
                    beginFirmHold(false, "after the pusher check");
                }
            }
            if (PUSHER_CHECK_ENABLED && !Pusher.isZeroVerified() && !pusherCheck.isLost() && !pusherCheck.isActive()) {
                warn(WarningCode.PUSHER_ZERO_NOT_VERIFIED, "Pusher zero not verified against CS4 yet (the first pusher check will do it)");
            }
            if (PUSHER_CHECK_ENABLED && pusherCheck.isLost()) {
                warn(WarningCode.PUSHER_ZERO_UNCERTAIN, "PUSHER ZERO UNCERTAIN: the pusher check could not find the arm (" + pusherCheck.lastDetail() + ")");
            }
        }

        // AIM-WAIT APPROACH return: the arm went forward for a held launch that was dropped (or whose load became mixed or nectar): back to the HOLD once it is still (the pre-ready flags carry the move)
        if (approachReturnPending && pusher != null && !salvoActive && !rejectActive && pusher.isStopped()) {
            approachReturnPending = false;
            double at = pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
            if (at > PRE_READY_TOL_DEG && at < 200.0 && pusher.isCalibrated() && !pusher.isStalled() && !pusher.isGaveUp()) {
                RunLog.event(String.format(Locale.US, "AIM-WAIT APPROACH return: the arm goes back to the HOLD from %.1f deg", at));
                pusher.startPositionMove(pusher.getNearestRestTicks());
                preReadyMoving = pusher.isPositionMoveActive();
                preReadyForward = false;
                preReadyActive = false;
            }
        }

        // PRE-READY: a confident load on a full track (or with an aim lock held, PRE_READY_ON_AIM_LOCK) takes the arm to its launch-ready angle before the launch is asked for
        if (keeperAllowed && pusher != null && counter != null) {
            boolean preIdle = PRE_READY_ENABLED && !manualLoadControl && trackerOn && !launchQueued && !salvoActive && !rejectActive && !manualOuttake && !manualCalibration && !counterOverride && lockState == LockState.NONE && !rehoming && !checkPending
                    && !firmHold && !readyMoving && (pusherCheck == null || !pusherCheck.isActive()) && flyJam == FlyJam.NONE && !forcedNectar && pusher.isCalibrated() && !pusher.isStalled() && !pusher.isGaveUp();
            if (!preIdle) {
                if (preReadyActive && !preReadyMoving) preReadyActive = false;   // a launch or another job has the arm now: it is theirs
                if (preReadyMoving && !pusher.isPositionMoveActive()) preReadyMoving = false;
            } else {
                boolean confident = tracker.isFirm() && tracker.size() > 0;
                boolean fullTrack = FULL_BY_FIT ? fullFast : keeper.isWidthFull() || tracker.size() >= ElementCounter.CAPACITY;
                boolean wanted = confident && (fullTrack || (PRE_READY_ON_AIM_LOCK && aimLockHeld));   // an aim lock alone no longer moves the arm: the intake runs on and an arrival would end up behind it
                if (preReadyMoving) {
                    preOffClock.reset();   // the release timer does not run while the arm is on its way: it ran during the whole move (1.1 to 1.4 s) and released the arm the moment it arrived (2026-12-05 22:00 log: 12 of 18)
                    if (!pusher.isPositionMoveActive()) {
                        preReadyMoving = false;
                        RunLog.event(String.format(Locale.US, "PRE-READY move done: the arm is %.1f deg past the HOLD (%s); wanted now %s (confident %s, aim lock %s, full track %s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult(), wanted, confident, aimLockHeld, fullTrack));
                    }
                } else if (wanted) {
                    preOffClock.reset();
                    String preLetters = fullHeldAtReady && !fullHeldDecided.isEmpty() ? fullHeldDecided : tracker.decided();   // FULL_HOLD_AT_READY: the held load's ready angle (a load read one short would ask for a deeper one)
                    double ready = MixedSalvo.launchReadyDeg(loadFromLetters(preLetters));
                    double nowDeg = pusher.getAnglePastHoldDeg();
                    if (Math.abs(nowDeg - ready) > PRE_READY_TOL_DEG && pusher.isStopped() && nowDeg > Math.min(0.0, Pusher.HOLD_REST_OFFSET_DEG) - PRE_READY_TOL_DEG && nowDeg < 200.0) {
                        keeper.onArmTaken("the pre-ready position takes the arm");
                        RunLog.event(String.format(Locale.US, "PRE-READY: the load %s is confident (kinds %s, stack %s) and %s: the arm goes from %.1f to %.0f deg past the HOLD (first exit predicted at %.0f, less READY_MARGIN %.0f)", tracker.decided(), tracker.kinds(), counter.slotsCompact(),
                                fullTrack ? "the track is full" : "an aim lock is held", nowDeg, ready, MixedSalvo.predictedExitDeg(loadFromLetters(tracker.decided()), 0), MixedSalvo.READY_MARGIN_DEG));
                        pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0);
                        preReadyMoving = pusher.isPositionMoveActive();
                        preReadyForward = true;
                        preReadyActive = true;
                    } else if (Math.abs(nowDeg - ready) <= PRE_READY_TOL_DEG) {
                        preReadyActive = true;
                    }
                } else if (preReadyActive) {
                    if (preOffClock.seconds() >= PRE_READY_RELEASE_SEC) {
                        RunLog.event(String.format(Locale.US, "PRE-READY released: no confident full load%s for %.1f s: the arm goes back to the HOLD from %.1f deg", PRE_READY_ON_AIM_LOCK ? " and no aim lock" : "", PRE_READY_RELEASE_SEC, pusher.getAnglePastHoldDeg()));
                        pusher.startPositionMove(pusher.getNearestRestTicks());
                        preReadyMoving = pusher.isPositionMoveActive();
                        preReadyForward = false;
                        preReadyActive = false;
                    }
                } else {
                    preOffClock.reset();
                }
            }
        } else {
            preReadyActive = false;
            preReadyMoving = false;
        }

        // the load keeper (the competition TeleOp): the nectar wait position, the width stop, the clear of a fourth element
        if (keeperAllowed && !manualLoadControl && counter != null && pusher != null) {
            boolean armTaken = rejectActive || manualCalibration || lockState != LockState.NONE || rehoming || (pusherCheck != null && pusherCheck.isActive());
            if (armTaken) keeper.onArmTaken("another job has the arm (a reject, a check, a re-home or a lock)");
            boolean idleK = !launchQueued && !salvoActive && !rejectActive && !manualOuttake && !manualCalibration && !counterOverride && lockState == LockState.NONE;
            boolean armFreeK = !checkPending && !rehoming && !firmHold && !readyMoving && !preReadyActive && !preReadyMoving && (pusherCheck == null || !pusherCheck.isActive());
            keeper.setTrackerNectar(trackerOn ? Boolean.valueOf(tracker.hasNectar()) : null);
            keeper.setOwnerFull(FULL_BY_FIT ? Boolean.valueOf(fullFast) : null, fullLetters);   // the intake stop follows the one rule for full
            keeper.update(counter, pusher, steadyLetters, idleK, armFreeK);
        }

        // rule 3: queued launch
        if (launchQueued && flywheel != null && pusher != null) {
            if (!pusher.isCalibrated()) {
                launchQueued = false;
                notice("Launch dropped: set the pusher's TICKS_PER_REV first.");
            } else if (launchTimer.seconds() > (forcedNectar ? EJECT_TIMEOUT_SEC : LAUNCH_TIMEOUT_SEC)) {
                launchQueued = false;
                nextLaunchWithin = Double.NaN;   // the one-shot preload settings belong to this launch only (review, 2026-12-10)
                nextLaunchApproach = false;
                if (keeperAllowed && FIRM_HOLD_ENABLED && readyTried && queuedMixed != null && !pusher.isGaveUp() && !pusher.isStalled()) beginFirmHold(false, "the launch was dropped after the arm went to the launch-ready angle");
                notice(pusher.isStalled() ? "Launch dropped: the pusher is faulted."
                        : !pusher.isStopped() ? "Launch dropped: the pusher was still moving."
                        : flywheel.isReady() ? "Launch dropped: the flywheel speed stayed outside the launch band (" + flywheel.launchBandState() + ", " + String.format(Locale.US, "%.0f of %.0f ticks/s", flywheel.getFilteredVelocity(), lastSetpoint) + ")."
                        : "Launch dropped: the flywheel was not ready in time.");
            } else {
                flywheel.setTargetVelocity(lastSetpoint);
                boolean inBand = flywheel.isInLaunchBand();
                if (nextLaunchApproach && !aimApproach && !nectarLoad && !forcedNectar && queuedMixed == null && !readyMoving && pusher.isStopped() && !pusher.isGaveUp() && !pusher.isStalled()
                        && Math.abs(pusher.getAnglePastRestDeg()) <= Pusher.HOLD_TOLERANCE_DEG) {
                    // the launch-ready angle the autos used with a full preload until 2026-12-10 (141, Pusher.LAUNCH_READY_DEG), by the plain position move: the salvo waits for the move (readyMoving), then sweeps from there
                    nextLaunchApproach = false;
                    pusher.startPositionMove(pusher.getNearestHoldTicks() + Pusher.LAUNCH_READY_DEG * Pusher.TICKS_PER_REV / 360.0);
                    readyMoving = pusher.isPositionMoveActive();
                    RunLog.event(String.format(Locale.US, "LAUNCH APPROACH: the arm goes to the launch-ready %.0f deg past the HOLD while the flywheel spins up (%.0f of %.0f ticks/s, %s)%s", Pusher.LAUNCH_READY_DEG,
                            flywheel.getFilteredVelocity(), lastSetpoint, heldText(), readyMoving ? "" : ": NOT started"));
                }
                if (inBand && !Double.isNaN(nextLaunchWithin) && launchTimer.seconds() < NEXT_LAUNCH_WITHIN_MAX_SEC && flywheel.getFilteredVelocity() < lastSetpoint - nextLaunchWithin) inBand = false;
                if (slowEject && forcedNectar) inBand = true;   // the auto-eject never waits for the flywheel: only for the servo (below) and the arm   // setNextLaunchWithin: this launch waits for a truer speed, at most NEXT_LAUNCH_WITHIN_MAX_SEC (then the band alone: never a dropped launch)
                if (!inBand && forcedNectar) {
                    String why = flywheel.isEncoderLost() ? "the flywheel is lost (open loop)" : flywheel.isOpenLoop() ? "the flywheel is in open loop" : flyJam == FlyJam.GAVE_UP ? "the flywheel jam could not be freed" : launchTimer.seconds() >= EJECT_SPINUP_MAX_SEC ? "the flywheel did not reach the band in " + EJECT_SPINUP_MAX_SEC + " s" : null;
                    if (why != null) {
                        inBand = true;
                        if (!bandWaitLogged) {
                            bandWaitLogged = true;
                            RunLog.event(String.format(Locale.US, "EJECT goes without the band: %s (speed %.0f of %.0f ticks/s)", why, flywheel.getFilteredVelocity(), lastSetpoint));
                        }
                    }
                }
                if (!inBand && flywheel.isReady() && !bandWaitLogged) {
                    bandWaitLogged = true;
                    RunLog.event(String.format(Locale.US, "LAUNCH held: the flywheel (filtered %.0f ticks/s) is %s %.0f to %.0f; the salvo starts when it is inside (at most %.1f s)",
                            flywheel.getFilteredVelocity(), flywheel.launchBandState(), lastSetpoint * Flywheel.LAUNCH_BAND_LOW_FRACTION, lastSetpoint * Flywheel.LAUNCH_BAND_HIGH_FRACTION, LAUNCH_TIMEOUT_SEC));
                }
                boolean gateHold = false;
                if (startHeld) {
                    launchTimer.reset();   // the band wait's timeout counts from the release
                    if (!gatePending && decidedAtBlocks < 0L) {
                        decidedAtBlocks = beamBlocks;   // the load was fixed during the hold
                    } else if (!gatePending) {
                        // until the start, the load stays open: a new element, or a nectar seen after a pollen decision, fixes it again (mechsim held-aim, 2026-12-09: a nectar that entered during the hold
                        // was not read yet when the gate fixed PP, and the sweep went at the pollen settings)
                        boolean pollenDecided = !nectarLoad && queuedMixed == null;
                        String why = beamBlocks > decidedAtBlocks ? "an element entered"
                                : pollenDecided && pollenFlag.state(RunLog.seconds()) == PollenOnlyFlag.State.VETO ? "the pollen-only flag vetoed (" + pollenFlag.describe(RunLog.seconds()) + ")"
                                : pollenDecided && (tracker.hasNectar() || tracker.decided().indexOf('N') >= 0) ? "the tracker sees a nectar (" + tracker.decided() + ")" : null;
                        if (why != null) redecideHeldLoad(why);
                    }
                }
                if (gatePending && pollenFastUsable() && pollenFlag.state(RunLog.seconds()) == PollenOnlyFlag.State.ALL_POLLEN) {
                    gatePending = false;   // the flag answered while the gate waited: no more waiting for the count
                    resolvePollenOnly(String.format(Locale.US, "after %.2f s of the launch gate", gateClock.seconds()));
                    launchTimer.reset();
                }
                if (gatePending) {
                    double gateNow = Clock.nanoTime() * 1e-9;
                    if (!Double.isNaN(gateLastT) && !trackerFrozenNow) gateActiveSec += Math.min(0.2, gateNow - gateLastT);
                    gateLastT = gateNow;
                    boolean firmNow = tracker.isFirmForLaunch() && !(startHeld && pollenFlag.state(RunLog.seconds()) == PollenOnlyFlag.State.WAIT);   // held: a just-entered element must be read first
                    boolean timeUp = gateActiveSec >= LAUNCH_GATE_MAX_SEC || gateClock.seconds() >= LAUNCH_GATE_HARD_SEC;
                    gateHold = true;
                    if (firmNow || timeUp) {
                        gatePending = false;
                        resolveLaunchLoad(firmNow);
                        launchTimer.reset();
                    } else if (!gateLogged && gateClock.seconds() > 0.2) {
                        gateLogged = true;
                        RunLog.event(String.format(Locale.US, "LAUNCH GATE waiting: the tracker reads %s (kinds %s), %s, %d element(s) not firm%s%s", tracker.decided().isEmpty() ? "-" : tracker.decided(), tracker.kinds().isEmpty() ? "-" : tracker.kinds(), tracker.isSteady() ? "count settled" : "count NOT settled", tracker.unfirmCount(),
                                trackerFrozenNow ? ", tracker frozen by an arm move" : "", tracker.disagreesWithSensors() ? ", the sensors read the opposite of an element" : ""));
                    }
                }
                if (readyMoving && !pusher.isPositionMoveActive()) {
                    readyMoving = false;
                    RunLog.event(String.format(Locale.US, "LAUNCH READY reached: the arm is %.1f deg past the HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                    if (RECHECK_AFTER_READY && readyRecheckAllowed && queuedMixed != null && !queuedFromAssumed && counter != null && counter.isValid()) {
                        recheckPending = true;
                        recheckLetters = "";
                        recheckSame = 0;
                        recheckClock.reset();
                    }
                }
                if (recheckPending) {
                    if (queuedMixed == null || counter == null || !counter.isValid()) {
                        recheckPending = false;
                    } else {
                        String now = counter.sensedLetters();   // first out first; three wide nectars read as NNN
                        if (now.equals(recheckLetters)) recheckSame++;
                        else {
                            recheckLetters = now;
                            recheckSame = 1;
                        }
                        boolean steady = recheckSame >= RECHECK_STEADY_LOOPS;
                        if (steady || recheckClock.seconds() >= RECHECK_MAX_SEC) {
                            recheckPending = false;
                            String plan = queuedMixed;
                            String decision;
                            boolean definite = now.matches("[PN]+");
                            if (!steady) decision = "no steady reading in " + RECHECK_MAX_SEC + " s: the plan stays";
                            else if (now.length() <= plan.length()) decision = now.length() == plan.length() ? "same count: the plan stays" : "fewer elements read: the plan stays (the arm can cover one)";
                            else if (!definite) decision = "more elements, but not all definite: the plan stays";
                            else if (!isMixedLetters(now)) decision = "more elements, but one kind only: the plan stays";
                            else {
                                queuedMixed = now;
                                decision = "MORE elements, all definite: RE-PLANNED as " + now;
                            }
                            RunLog.event(String.format(Locale.US, "READY RECHECK at %.1f deg after %.2f s: planned %s, now reads %s (stack %s, %s): %s", pusher.getAnglePastHoldDeg(), recheckClock.seconds(), plan,
                                    now.isEmpty() ? "-" : now, counter.slotsCompact(), steady ? recheckSame + " loops steady" : "not steady", decision));
                        }
                    }
                }
                if (!gateHold && queuedMixed != null && READY_MOVE_ENABLED && !readyTried && pusher.isStopped() && !pusher.isGaveUp() && lockState == LockState.NONE) {
                    readyTried = true;
                    List<FlywheelPosition.Element> readyLoad = loadFromLetters(queuedMixed);
                    double ready = MixedSalvo.launchReadyDeg(readyLoad);
                    double nowAngle = pusher.getAnglePastHoldDeg();
                    if (nowAngle < ready - 3.0) {
                        RunLog.event(String.format(Locale.US, "LAUNCH READY: the arm goes from %.1f to %.0f deg past the HOLD (load %s: first exit predicted at %.0f, less READY_MARGIN %.0f, at most %.0f)", nowAngle, ready, queuedMixed,
                                MixedSalvo.predictedExitDeg(readyLoad, 0), MixedSalvo.READY_MARGIN_DEG, Pusher.LAUNCH_READY_DEG));
                        if (queuedFromAssumed) {
                            pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0, MixedSalvo.MOVE_SPEED_DEG_S, MixedSalvo.MOVE_ACCEL_DEG_S2, MixedSalvo.MOVE_MAX_POWER,
                                    MixedSalvo.STOP_TOL_DEG, MixedSalvo.STOP_DONE_SPEED_DEG_S);
                        } else {
                            pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0);
                        }
                        readyMoving = pusher.isPositionMoveActive();
                    } else {
                        RunLog.event(String.format(Locale.US, "LAUNCH READY: the arm stays at %.1f deg (the load's launch-ready angle is %.0f)", nowAngle, ready));
                    }
                }
                // AIM-WAIT APPROACH: the held launch of an all-pollen load on a full track sends the arm toward 85 deg while the robot turns
                if (AIM_WAIT_APPROACH && POLLEN_FAST_APPROACH && keeperAllowed && startHeld && !aimApproach && !approachReturnPending && pollenFastLaunch && !gatePending && !forcedNectar && !nectarLoad
                        && queuedMixed == null && fullFast && !readyMoving && flyJam == FlyJam.NONE && pusher.isStopped() && !pusher.isGaveUp() && !pusher.isStalled()) {
                    double fromDeg = pusher.getAnglePastHoldDeg();
                    double to = MixedSalvo.launchReadyDeg(fourPollen());
                    if (fromDeg > Math.min(0.0, Pusher.HOLD_REST_OFFSET_DEG) - PRE_READY_TOL_DEG && fromDeg < to - 15.0 && pusher.startApproachOnly(to)) {
                        aimApproach = true;
                        String heldLoad = tracker.decided();
                        if (carriedUsed.isEmpty() && heldLoad.matches("P+")) carriedUsed = heldLoad;   // the tally keeps the load seen at the HOLD (at 85 deg CS1 may read empty, as after the old pre-ready move)
                        if (keeperAllowed) keeper.onArmTaken("the aim-wait approach takes the arm");
                        RunLog.event(String.format(Locale.US, "AIM-WAIT APPROACH: the all-pollen load %s on a full track goes from %.1f to %.0f deg past the HOLD while the lock turns (%.2f s held)", heldText(), fromDeg, to, startHeldClock.seconds()));
                    }
                }
                // the load is no longer pollen-only after the arm went forward: back to the HOLD before its own start (its ready move or a sweep from the HOLD)
                if (aimApproach && !gatePending && (nectarLoad || forcedNectar || queuedMixed != null)) {
                    gateHold = true;
                    if (pusher.isStopped()) {
                        aimApproach = false;
                        readyTried = false;
                        double at = pusher.getAnglePastRestDeg();   // from the rest spot (HOLD_REST_OFFSET_DEG)
                        RunLog.event(String.format(Locale.US, "AIM-WAIT APPROACH undone: the load was fixed again as %s; the arm goes back to the HOLD from %.1f deg first", queuedMixed != null ? "mixed " + queuedMixed : "nectar", at));
                        if (at > PRE_READY_TOL_DEG) {
                            pusher.startPositionMove(pusher.getNearestRestTicks());
                            readyMoving = pusher.isPositionMoveActive();
                        }
                    }
                }
                boolean armReadyForStart = pusher.isStopped() || (aimApproach && pusher.isApproachRunning());
                if (readyMoving || recheckPending || gateHold || startHeld || flyJam == FlyJam.RELEASING || flyJam == FlyJam.VERIFY) {
                    // the arm is going to the launch-ready angle while the flywheel spins up, or the gate waits for a firm load, or the flywheel is being freed
                } else if (REFUSED_MIXED_AT_NECTAR && inBand && pusher.isStopped() && mixedUsable && queuedMixed != null && queuedMixed.indexOf('N') >= 0 && !nectarLoad && mixed.refusal(loadFromLetters(queuedMixed)) != null) {
                    // REFUSED_MIXED_AT_NECTAR: the mixed salvo cannot start (the arm rests past the first exit, after a stopped salvo); its one sweep goes at the NECTAR settings, the servo moves first
                    RunLog.event("MIXED SALVO refused (" + mixed.refusal(loadFromLetters(queuedMixed)) + "): the load " + queuedMixed + " has a nectar, so its one sweep goes at the NECTAR position and speed (a pollen there is a miss, a nectar at the pollen gap a jam); the servo moves first");
                    nectarLoad = true;
                    queuedMixed = null;
                } else if (VETO_FORBIDS_POLLEN && nectarModeOn && !forcedNectar && !nectarLoad && queuedMixed == null && counter != null && counter.isValid()
                        && pollenFlag.state(RunLog.seconds()) == PollenOnlyFlag.State.VETO) {
                    // VETO_FORBIDS_POLLEN: the flag has seen a non-pollen since the last clean salvo; a one-sweep never goes at the pollen settings (the servo moves and the flywheel comes to the nectar band first)
                    nectarLoad = true;
                    pollenFastLaunch = false;
                    launchTimer.reset();
                    RunLog.event(String.format(Locale.US, "LOAD TYPE -> NECTAR (VETO_FORBIDS_POLLEN): the one sweep was to go at the pollen settings, but the pollen-only flag is %s (tracker %s, kinds %s, sensors read %s, stack %s)",
                            pollenFlag.describe(RunLog.seconds()), tracker.decided().isEmpty() ? "-" : tracker.decided(), tracker.kinds().isEmpty() ? "-" : tracker.kinds(),
                            counter.sensedLetters().isEmpty() ? "-" : counter.sensedLetters(), counter.slotsCompact()));
                } else if (inBand && armReadyForStart && flywheelPosition != null && flywheelPosition.isConfigured() && !flywheelPosition.isSettled()) {
                    // the servo was only just commanded (the first launch after the safety net): wait out its travel
                } else if (inBand && armReadyForStart) {
                    if (bandWaitLogged) RunLog.event(String.format(Locale.US, "LAUNCH released: the flywheel is inside the band after %.2f s of waiting", launchTimer.seconds()));
                    if (!Double.isNaN(nextLaunchWithin)) {
                        boolean met = flywheel.getFilteredVelocity() >= lastSetpoint - nextLaunchWithin;
                        RunLog.event(String.format(Locale.US, met ? "LAUNCH SPEED met: filtered %.0f of %.0f ticks/s (within %.0f) after %.2f s" : "LAUNCH SPEED NOT met, released by the cap: filtered %.0f of %.0f ticks/s (within %.0f) after %.2f s", flywheel.getFilteredVelocity(), lastSetpoint, nextLaunchWithin, launchTimer.seconds()));
                        nextLaunchWithin = Double.NaN;
                    }
                    releaseLockForSalvo();
                    if (lockOnceForLaunch) {
                        lockOnceForLaunch = false;
                        setPusherLockWanted(false);   // the launch-ready request of an auto is for this salvo only
                    }
                    boolean startedMixed = false;
                    if (mixedUsable && queuedMixed != null) {
                        String why = mixed.start(loadFromLetters(queuedMixed), mixedPollenSp, mixedNectarSp);
                        if (why == null) {
                            startedMixed = true;
                            mixedActive = true;
                            mixedSalvos++;
                            RunLog.event(String.format(Locale.US, "MIXED SALVO #%d: the track sensors read %s (stack %s); the servo and the speed follow each element (pollen %.0f, nectar %.0f ticks/s)", mixedSalvos, queuedMixed, counter.slotsCompact(), mixedPollenSp, mixedNectarSp));
                        } else {
                            RunLog.event("MIXED SALVO refused (" + why + "): the load " + queuedMixed + " is launched in one sweep as before");
                        }
                    }
                    if (nextSalvoLoad != null) {   // the preload: assumed, not counted (setNextSalvoLoad)
                        RunLog.event(String.format(Locale.US, "NEXT SALVO LOAD used: %s assumed (the sensors read %s)", nextSalvoLoad, counter != null && counter.isValid() ? counter.slotsCompact() : "-"));
                        if (!startedMixed && !forcedNectar) carriedUsed = nextSalvoLoad;
                        nextSalvoLoad = null;
                    }
                    if (feedWheelStillUntilSalvo) {
                        feedWheelStillUntilSalvo = false;
                        RunLog.event("FEED WHEEL free again: the salvo begins");
                    }
                    sumPending = true;
                    sumNo++;
                    sumKind = forcedNectar ? "EJECT" : startedMixed ? "MIXED" : "ONE-SWEEP";
                    sumLoad = startedMixed && queuedMixed != null ? queuedMixed : !carriedUsed.isEmpty() ? carriedUsed : trackerOn ? tracker.decided() : steadyLetters;
                    sumKinds = trackerOn ? tracker.kinds() : "";
                    sumSensors = counter != null && counter.isValid() ? counter.sensedLetters() : "";
                    sumOrder = entries != null && entries.isStarted() ? getLoadOrder() : "";
                    sumStackBefore = counter != null && counter.isValid() ? counter.slotsCompact() : "";
                    sumHeldBefore = Math.max(counter != null && counter.isValid() ? counter.count() : 0, carriedUsed.length());   // CARRY_LOAD_AT_READY: the carried load's count
                    sumServo = flywheelPosition != null && flywheelPosition.target() != null ? flywheelPosition.target().toString() : "-";
                    sumSetpoint = lastSetpoint;
                    sumReqToStart = sumReqClock.seconds();
                    sumFlagStart = counter != null && counter.isValid() ? pollenFlag.describe(RunLog.seconds()) : "";
                    sumStartClock.reset();
                    if (keeperAllowed) keeper.onLaunch();
                    tracker.clear();
                    lastSalvoMixed = startedMixed;
                    lastMixedFailed = false;
                    queuedMixed = null;
                    approachReturnPending = false;   // the salvo takes the arm
                    if (!startedMixed) {
                        if (aimApproach && pusher.continueApproachAsSalvo()) {
                            // AIM-WAIT APPROACH: the moving arm goes straight on into the salvo
                        } else if (pollenFastLaunch && POLLEN_FAST_APPROACH && !forcedNectar) {
                            pusher.startSalvoFastApproach(MixedSalvo.launchReadyDeg(fourPollen()));
                        } else {
                            pusher.startSalvo();
                        }
                    }
                    pollenFastLaunch = false;
                    aimApproach = false;
                    salvoActive = true;
                    beamBlocksAtSalvoStart = beamBlocks;
                    lastSalvoClean = false;
                    pollenReadyActive = false;
                    nextLaunchWithin = Double.NaN;   // one-shot: never carried to a later launch
                    nextLaunchApproach = false;
                    salvoSerial++;
                    salvoHoldTicks = pusher.getNearestHoldTicks();   // launchUntilOut: the HOLD this salvo's angles count from
                    salvoLastNectar = startedMixed && sumLoad != null && sumLoad.endsWith("N");
                    salvoOutLogged = false;
                    salvoNectarWaitLogged = false;
                    salvoMinSpeed = flywheel.getVelocity();
                    long entriesNow = entries == null ? 0L : entries.entries();
                    int counterHeldNow = counter != null && counter.isValid() ? counter.count() : 0;
                    int launchedNow = Math.min(ENTRY_CAPACITY, COUNT_BY_ENTRIES ? heldByEntries : Math.max(counterHeldNow, carriedUsed.length()));   // COUNT_BY_ENTRIES false (2026-12-06): the counter alone (CS5 is dropped as a count), or the carried load when larger (CARRY_LOAD_AT_READY: the counter reads one fewer at the ready angle); true: the entry count alone (2026-11-17); at most ENTRY_CAPACITY
                    carriedUsed = "";
                    launchedTotal += launchedNow;
                    sweepBoost = LaunchLaw.boostInSweep(seededAllowed) && lawOwned();   // LEGACY: the boost only with the seeded band (the TeleOp); SEEDED_V2: the pulses in every opmode (LaunchLaw). The record and its lines for every one-sweep salvo (2026-12-10: bang-bang too, logging only)
                    if (!startedMixed && !forcedNectar && sweepElements != null && flywheelPosition != null) {
                        boolean mixedLoad = sumLoad != null && sumLoad.indexOf('P') >= 0 && (sumLoad.indexOf('N') >= 0 || sumLoad.indexOf('?') >= 0);
                        FlywheelPosition.Element kind = flywheelPosition.target();
                        if (!mixedLoad && kind != null && launchedNow > 0) {
                            List<FlywheelPosition.Element> sweepLoad = new ArrayList<>();
                            for (int i = 0; i < launchedNow; i++) sweepLoad.add(kind);
                            sweepElements.begin(sweepLoad, sweepBoost);   // only the law this class set drives the boost (a test's own boost is left alone)
                        }
                    }
                    closeNectarCheck("a salvo started");   // the auto's alliance check ends with the salvo that launches what was picked up
                    RunLog.event(String.format(Locale.US, "SALVO started: flywheel %.0f of %.0f ticks/s, %s | %s%s | LAUNCHED %d (the entry count %d, the counter %d): %d in all",
                            flywheel.getFilteredVelocity(), lastSetpoint, heldText(), pusher.getLastCommand(),
                            entries == null ? "" : String.format(Locale.US, " | CS5 shadow count: %d entries since the last salvo started (%d in all, %d peaks rejected by the valley rule)", entriesNow - entriesAtLastSalvo, entriesNow, entries.rejected()),
                            launchedNow, heldByEntries, counterHeldNow, launchedTotal)
                            + (entries == null ? "" : " | load order " + loadOrderText() + " (the first letter leaves first)")
                            + (beamBreak == null ? "" : String.format(Locale.US, " | BEAM BREAK count: %d since the last salvo started (%d in all, shortest block %s ms)", beamBreak.count() - beamAtLastSalvo, beamBreak.count(),
                            Double.isNaN(beamBreak.shortestBlockedMs()) ? "none yet" : String.format(Locale.US, "%.0f", beamBreak.shortestBlockedMs()))));
                    if (beamThread != null && beamThreadAllowed) {
                        beamThread.drainToLog();
                        RunLog.event(String.format(Locale.US, "BEAM THREAD COUNT since the last salvo started: %d element(s) (%d blocks; blocks under %.0f ms apart are one), %d in all | the once-per-loop beam break saw %s | launched load %s, the counter %d",
                                beamThread.mergedCount() - beamThrAtLastSalvo, beamThread.count() - beamThrRawAtLastSalvo, BeamBreak.THREAD_MERGE_GAP_MS, beamThread.mergedCount(), beamBreak == null ? "-" : String.valueOf(beamBreak.count() - beamAtLastSalvo), sumLoad.isEmpty() ? "-" : sumLoad, counterHeldNow));
                        beamThrAtLastSalvo = beamThread.mergedCount();
                        beamThrRawAtLastSalvo = beamThread.count();
                    }
                    beamAtLastSalvo = beamBreak == null ? 0 : beamBreak.count();
                    if (cs1FlagAnnounced) {
                        if (sumLoad.isEmpty()) {
                            cs1Flag.newLoad();   // the load was not read: nothing to judge the flags against
                        } else {
                            double widthDeg = LoadKeeper.widthOfLetters(sumLoad);
                            cs1Flag.judge(RunLog.seconds(), LoadKeeper.fitsNoMore(sumLoad), String.format(Locale.US,
                                    "launched load %s by the track sensors, %.0f deg of %.0f (full = one more pollen does not fit; the sensors' reading, not a truth)", sumLoad, widthDeg, LoadKeeper.TRACK_CAPACITY_DEG));
                        }
                    }
                    entriesAtLastSalvo = entriesNow;
                    heldBeforeSalvo = heldByEntries;   // put back by salvoNotCompleted if the pusher gives up on this salvo
                    loadBeforeSalvo.clear();
                    loadBeforeSalvo.addAll(load);
                    launchedBySalvo = launchedNow;
                    resetEntryHeld("a salvo started");
                    launchQueued = false;
                    stopScheduled = false;
                }
            }
        }

        updatePartial();
        updateLock(full);

        if (launchQueued || salvoActive) burstTimer.reset();
        RunLog.setBurst(BURST_LOG_SALVOS && burstTimer.seconds() < BURST_LOG_AFTER_SEC);

        // flywheel target, and its automatic stop after a salvo
        if (flywheel != null) {
            if (stopScheduled && !launchQueued && !salvoActive && stopTimer.seconds() >= FLYWHEEL_STOP_DELAY_SEC) {
                spinRequested = false;
                stopScheduled = false;
            }
            boolean wanted = spinRequested || launchQueued || salvoActive || stopScheduled;
            if (!mixedActive) flywheel.setTargetVelocity(wanted ? lastSetpoint : 0.0);   // a mixed salvo sets the speed of each element itself
        }

        // rules 2 and 4: what the intake does (not gated on the pusher's position)
        if (intake != null) {
            // rule 6: a full robot stops the intake and clears the operator's toggle (they press it again after a salvo)
            boolean stopForFull = full && AUTO_STOP_INTAKE_AT_FULL;
            if (stopForFull && intakeRequested && !intakeAlwaysOn) {
                intakeRequested = false;
                intakeStoppedByFull = true;
                notice("Intake stopped: " + getHeldCount() + " elements held.");
            }
            boolean wantIn = intakeRequested || (ramp != null && ramp.isDeployedTarget());
            Intake.Mode mode = Intake.Mode.OFF;
            if (rejectActive || manualOuttake) mode = Intake.Mode.OUT;
            else if (wantIn && !stopForFull) mode = Intake.Mode.IN;
            if (intakeAlwaysOn) {
                // the TeleOp (user, 2026-11-06): the intake is ALWAYS IN, whatever the element count says (a phantom or a real full no longer stops it) and whatever the pusher's lock is doing;
                // only the operator's forced OUT (left trigger) and a reject run it OUT. A fifth pollen is the operator's to push out with the left trigger.
                boolean fullActs = ENTRY_FULL_ACTIONS && entryFullActionsAllowed && entryFull;
                Intake.Mode fullMode = Intake.Mode.IN;
                if (fullActs && FULL_STOPS_INTAKE && !manualIntake) {
                    boolean lockedNow = !FULL_LOCKS_PUSHER || lockState == LockState.LOCKED;
                    if (!fullInHoldDone()) fullMode = Intake.Mode.IN;                                   // 0. the intake runs on so the 4th element is in
                    else if (!fullPreOutDone()) fullMode = Intake.Mode.OUT;                             // 1. a short reverse
                    else if (lockedNow) fullMode = FULL_LOCKED_INTAKE_OUT || (FULL_CLEARS_FIFTH && clearingFifth) ? Intake.Mode.OUT : Intake.Mode.OFF;   // 3. locked: OUT
                    else if (lockRefusalLogged.isEmpty()) fullMode = Intake.Mode.OFF;                   // 2. stopped while the arm moves to the lock
                    else fullMode = Intake.Mode.IN;                                                     // the lock is refused: not stopped with the arm open
                }
                mode = (rejectActive || manualOuttake) ? Intake.Mode.OUT : fullMode;
            }
            // an auto's flower gather holds the intake IN through the flower salvo, whatever the count says (a reject or the operator's outtake still wins)
            if (forcedIntakeIn && !rejectActive && !manualOuttake) mode = Intake.Mode.IN;
            // locked or locking: the arm is across the entrance, so the intake is OFF (a pollen must not be pushed against it), whatever it would have been doing; it used to run OUT when locked.
            // (Only outside the always-IN TeleOp, which since 2026-11-06 keeps the intake IN against the locked arm.)
            // The operator's forced outtake and a reject still run it OUT, and forcing it IN unlocks the arm first.
            if (!intakeAlwaysOn && (lockState == LockState.LOCKED || lockState == LockState.LOCKING) && !manualIntake && !manualOuttake && !rejectActive) mode = Intake.Mode.OFF;   // not in the always-IN TeleOp: the user wants it IN even against the locked arm
            if (manualCalibration && (pusherCheck == null || !pusherCheck.isActive())) {
                manualCalibration = false;
                RunLog.event("COMMAND pusher calibration sweep over: the intake runs again");
            }
            if (manualCalibration) mode = Intake.Mode.OFF;   // a manual calibration sweep needs a still track (a launch or reject aborts it first)
            if (keeperAllowed && !manualLoadControl && !rejectActive && !manualOuttake && !manualCalibration) {
                Intake.Mode keeperMode = keeper.intakeOverride();
                if (keeperMode != null) mode = keeperMode;   // a clear of the fourth element: the intake stops, then runs out a moment
                else if (keeper.isWidthFull() && !manualIntake && !forcedIntakeIn && mode == Intake.Mode.IN) mode = Intake.Mode.OFF;   // the track is full by width: the last element would be forced out
            }
            if (updateFifthOuttake() && !rejectActive && !manualOuttake && !manualCalibration) mode = Intake.Mode.OUT;   // a fifth element at the beam with the track full: out, the feed wheel stands still
            // the jam kick (scheduleIntakeKick): a brief full-speed OUT at its time, whatever the rules above say
            long kickNow = Clock.nanoTime();
            if (kickPending && kickNow >= kickStartNs) {
                kickPending = false;
                kickActive = true;
                RunLog.event(String.format(Locale.US, "INTAKE KICK start (%s): OUT at %.2f, intake %.2f A before (%s)", kickWhy, kickPower, intakeAmpsNow(), heldText()));
            }
            if (kickActive && kickNow >= kickEndNs) {
                kickActive = false;
                RunLog.event(String.format(Locale.US, "INTAKE KICK end: back to %s (%s)", mode, heldText()));
            }
            if (kickCheckPending && !kickPending && !kickActive && kickNow >= kickCheckNs) {
                kickCheckPending = false;
                RunLog.event(String.format(Locale.US, "INTAKE KICK after: intake %.2f A (%s)", intakeAmpsNow(), heldText()));
            }
            boolean carryOn = carryMode != CarryMode.NONE && !kickActive && !rejectActive;
            if (carryOn) mode = carryMode == CarryMode.HOLD ? Intake.Mode.IN : Intake.Mode.OUT;   // the KAOS carry (setCarryMode) wins over the usual rules
            if (kickActive) mode = Intake.Mode.OUT;
            double scaleNow = carryOn ? carryScale : 1.0;
            if (scaleNow != intakeScaleSet) {   // only on a change: no extra motor write in the other opmodes
                intake.setPowerScale(scaleNow);
                intakeScaleSet = scaleNow;
            }
            intake.setOutPowerOverride(kickActive ? kickPower : Double.NaN);
            intake.setMode(mode);
            if (mode != prevIntakeMode) {
                RunLog.event("INTAKE mode " + prevIntakeMode + " -> " + mode);
                long nowNs = Clock.nanoTime();
                if (mode == Intake.Mode.OUT) intakeOutStartNs = nowNs;
                else if (prevIntakeMode == Intake.Mode.OUT) {
                    intakeOutIntervals.addLast(new long[]{intakeOutStartNs, nowNs});
                    while (intakeOutIntervals.size() > 8) intakeOutIntervals.removeFirst();
                }
                prevIntakeMode = mode;
            }
            double keeperWheel = keeperAllowed && !manualLoadControl ? keeper.feedWheelOverride() : Double.NaN;
            if (feedWheel != null && carryOn) feedWheel.drive(false, false, false, feedWheelEnabled, true);   // the carry: the wheel stands still (nothing is to go onto the track)
            else if (feedWheel != null && manualLoadControl) feedWheel.drive(mode == Intake.Mode.IN, mode == Intake.Mode.OUT, false, feedWheelEnabled, mode != Intake.Mode.IN || feedWheelStillUntilSalvo);   // forward only with the intake IN, still otherwise
            else if (feedWheel != null && !Double.isNaN(keeperWheel)) feedWheel.runSigned(keeperWheel);   // a clear: the wheel backward, then stopped
            else if (feedWheel != null) { boolean slowWheel = feedWheelSlow(); feedWheel.drive(mode == Intake.Mode.IN, mode == Intake.Mode.OUT, lockState == LockState.LOCKED, feedWheelEnabled, fifthOut || feedWheelStillUntilSalvo || feedWheelStill() || (slowWheel && feedWheelBiasPower() <= 0.0), slowWheel, feedWheelBiasPower()); }   // the wheel runs all the time toward the hold (reversed while the intake is OUT; it only stops with feedWheelEnabled false or STOP_WHEN_PUSHER_LOCKED)
        }

        long profiledIntake = LoopProfiler.start();
        if (intake != null) {
            intake.update();
            String intakeNote = intake.takeNote();
            if (intakeNote != null) RunLog.event(intakeNote + " (" + heldText() + ")");
        }
        LoopProfiler.stop("mech.intake", profiledIntake);
        boolean currentEveryLoop = CURRENT_EVERY_LOOP_IN_SALVO && (salvoActive || rejectActive);   // as of the last loop: a salvo started this loop is read from the next
        long profiledFlywheel = LoopProfiler.start();
        if (flywheel != null) {
            flywheel.setCurrentEveryLoop(currentEveryLoop);
            flywheel.setBatteryVolts(seedVolts());
            flywheel.setBrakeAllowed(launchQueued && !salvoActive);   // Flywheel.V2_BRAKE_WHEN_HIGH (2026-12-12)
            // THE LAUNCH LAW (2026-12-10, LaunchLaw: one switch for the tuners, the TeleOp and the autos). An override some bring-up test set on the flywheel itself is left alone.
            String overrideNow = flywheel.getControlModeOverride();
            if (overrideNow == null || overrideNow.equals(lawOverrideSet)) {
                String want = LaunchLaw.flywheelMode(seededAllowed);
                flywheel.setControlModeOverride(want);
                lawOverrideSet = want;
                if (!seededLogged) {
                    seededLogged = true;
                    String mode = flywheel.getControlMode();
                    RunLog.event("FLYWHEEL control law: " + mode + " | launch law " + LaunchLaw.describe()
                            + ("SEEDED_BAND".equals(mode) ? String.format(Locale.US, " (seed %.1f ticks/s per volt, %.2f dead volts; boost %s)", Flywheel.SEED_TICKS_PER_VOLT, Flywheel.SEED_DEAD_VOLTS, MixedSalvo.BOOST_ENABLED ? "on" : "off")
                            : Flywheel.MODE_SEEDED_V2.equals(mode) ? String.format(Locale.US, " (seed %.1f ticks/s per volt, %.2f dead volts, tau %.2f s; pulses %s, loss %.0f / %.0f ticks/s per pollen / nectar; trim from the averaged error, %.1f s)",
                                    Flywheel.V2_KV, Flywheel.V2_DEAD_VOLTS, Flywheel.V2_TAU_SEC, MixedSalvo.BOOST_ENABLED ? "on" : "off", Flywheel.V2_LOSS_POLLEN, Flywheel.V2_LOSS_NECTAR, Flywheel.V2_TRIM_TAU_SEC) : ""));
                }
            }
            flywheel.setSalvoHold(salvoActive || mixedActive || rejectActive);
            flywheel.update();
        }
        LoopProfiler.stop("mech.flywheel", profiledFlywheel);
        if (flywheel != null && flywheel.isEncoderLost() && !flywheelLostSeen) {
            flywheelLostSeen = true;
            RunLog.event("FLYWHEEL ENCODER LOST: " + flywheel.getLostReason() + "; open loop until the speed reads again, else for the rest of the run (base power for "
                    + Flywheel.LOST_BASE_SETPOINT + " ticks/s, speed trim " + speedTrim + ")");
            notice("Flywheel encoder lost: open loop at a fixed power. Use the speed trim.");
        }
        String flywheelBack = flywheel == null ? null : flywheel.takeRecoveredNote();
        if (flywheelBack != null) {
            flywheelLostSeen = false;   // a later loss is logged again
            RunLog.event("FLYWHEEL ENCODER BACK: " + flywheelBack);
            notice("Flywheel encoder is back");
        }
        long profiledPusher = LoopProfiler.start();
        if (pusher != null) {
            pusher.setBatteryVolts(RunLog.batteryVolts());   // the position moves' feed-forward is scaled by the battery (ignored while NaN)
            pusher.setCurrentEveryLoop(currentEveryLoop);
            pusher.update();
            String holdReport = pusher.takeHoldReport();
            if (holdReport != null) RunLog.event(holdReport);
            String jamReport = pusher.takeJamReport();
            if (jamReport != null) RunLog.event(jamReport + " (" + heldText() + ")");
            String approachReport = pusher.takeFastApproachReport();
            if (approachReport != null) RunLog.event(approachReport);
            if (pusher.takeJamResolvedNotice()) notice("Pusher jam cleared");
            if (mixedActive) mixed.update(mixedPollenSp, mixedNectarSp);
            if (sweepElements != null && sweepElements.isActive()) {
                if (salvoActive && !mixedActive) sweepElements.update(pusher.getSalvoProgressDeg(), lastSetpoint, lastSetpoint, sweepBoost);
                else sweepElements.finish("SALVO");
            }
        }
        LoopProfiler.stop("mech.pusher", profiledPusher);

        for (String w : warnings) if (!prevWarnings.contains(w)) RunLog.event("WARNING " + w);
        for (String w : prevWarnings) if (!warnings.contains(w)) RunLog.event("WARNING cleared: " + w);
        prevWarnings.clear();
        prevWarnings.addAll(warnings);
    }

    /** Shadow mode: logs each counted CS5 element, the thread's rate every STATS_SEC, and a change of the thread's health (from the main loop; the log is not written from the thread). */
    private void updateEntries() {
        if (!entries.isStarted()) return;
        if (!entriesStartLogged) {
            entriesStartLogged = true;
            entriesStatsTimer.reset();
            entriesStartedClock.reset();
            RunLog.event(String.format(Locale.US, "CS5 ENTRY COUNTER started (it counts; TeleOp - Competition acts on FULL = " + ENTRY_CAPACITY + " entered since the last salvo: ENTRY_FULL_ACTIONS " + ENTRY_FULL_ACTIONS + "): a 2-byte proximity read every %.0f ms, %s; %s; the kind of each entry (load order): %s, %s", EntryCounter.PERIOD_MS, EntryCounter.ruleText(), entries.presetNote,
                    entries.isClassifying() ? "ON (a color burst read while an element passes; logged only, nothing acts on it)" : "OFF (EntryCounter.CLASSIFY " + EntryCounter.CLASSIFY + ", edge counting " + EntryCounter.USE_EDGE + ")", entries.colorNote));
        }
        if (!entries.baselineNote().equals(entriesNoteLogged)) {
            entriesNoteLogged = entries.baselineNote();
            RunLog.event("CS5 ENTRY COUNTER " + (entriesBaselineLogged ? "empty level: " : "baseline: ") + entriesNoteLogged);
            entriesBaselineLogged = true;
        }
        EntryCounter.Entry e;
        while ((e = entries.pollEntry()) != null) {
            double agoMs = (Clock.nanoTime() - e.peakNanos) / 1e6;
            boolean outNow = intakeWasOutAt(e.peakNanos);   // an element going OUT past the sensor is not an entry; judged by when the PEAK happened (an entry is confirmed up to 1.5 s later)
            counterZeroClock.reset();   // an element has just come in: the counter cannot have seen it yet, so its 0 means nothing for ENTRY_ZERO_RESET_SEC
            if (!outNow) {
                heldByEntries++;
                load.add(new long[]{e.number, EntryClassifier.Kind.UNKNOWN.letter});   // its kind comes when it has passed the sensor (CS5 KIND below)
            }
            RunLog.event(String.format(Locale.US, "CS5 ENTRY %d: a peak of +%.0f counts (prox %d) at %.2f s of the thread, %.0f ms before this line%s | %s | held by the entry count: %d%s", e.number, e.height, e.proxAtPeak, e.timeSec, agoMs,
                    e.merged() ? " | MERGED " + e.peaks + " peaks: " + e.detail : "", heldText(), heldByEntries, outNow ? " (the intake was OUT at its peak: not counted)" : ""));
        }
        // the kind of an entry (2026-11-17; ran from 2026-11-18, while CS5 was on): it comes after the entry, when the element has passed CS5, and is written into the load order at that entry's place
        EntryClassifier.Result k;
        while ((k = entries.pollKind()) != null) {
            boolean placed = false;
            for (long[] l : load) {
                if (l[0] == k.entry) {
                    l[1] = k.kind.letter;
                    placed = true;
                }
            }
            RunLog.event(String.format(Locale.US, "CS5 KIND %d: %s | %s", k.entry, k.text(),
                    placed ? "load order " + loadOrderText() : "not in the load (it was not counted as held, or the track has been emptied since)"));
        }
        if (!entries.colorFault().equals(entriesColorFaultLogged)) {
            entriesColorFaultLogged = entries.colorFault();
            RunLog.event("CS5 KIND OFF: " + entriesColorFaultLogged);
        }
        boolean counterReads = counter != null && counter.isValid() && !counterOverride && !counter.isFrozen();
        if (!counterReads || counter.count() > 0) counterZeroClock.reset();
        if (ENTRY_ZERO_RESET_SEC > 0.0 && heldByEntries > 0 && counterReads && counter.count() == 0 && counterZeroClock.seconds() >= ENTRY_ZERO_RESET_SEC) {
            resetEntryHeld("the counter has read 0 for " + ENTRY_ZERO_RESET_SEC + " s");
        }
        boolean fullGuardOk = !counterReads || ENTRY_FULL_MIN_COUNTER <= 0 || counter.count() >= ENTRY_FULL_MIN_COUNTER;
        if (!entryFull && heldByEntries >= ENTRY_CAPACITY && fullGuardOk) {
            entryFull = true;
            entryFullStartNs = Clock.nanoTime();
            lockRefusalLogged = "";
            RunLog.event(String.format(Locale.US, "ENTRY FULL: %d elements have entered since the track was last emptied (%s): %s", heldByEntries, heldText(),
                    ENTRY_FULL_ACTIONS && entryFullActionsAllowed ? "the intake runs on " + FULL_IN_HOLD_SEC + " s, reverses " + FULL_PRE_OUT_SEC + " s, stops, the pusher locks, then the intake runs OUT; the auto-launch is armed until the next salvo" : "COUNT ONLY: nothing acts on this CS5 FULL (this opmode does not ask for the FULL actions, or ENTRY_FULL_ACTIONS is off); a stop of the intake on a full track is the load keeper's, from CS1 to CS4"));
        }
        updateFifth();
        if (entriesStatsTimer.seconds() >= EntryCounter.STATS_SEC) {
            entriesStatsTimer.reset();
            RunLog.event("CS5 ENTRY THREAD: " + entries.windowStats());
        }
        if (entries.restarts() != entriesRestartsLogged) {
            entriesRestartsLogged = entries.restarts();
            RunLog.event("CS5 ENTRY THREAD started again (" + entriesRestartsLogged + " in this run): it had stopped because the loop stood still for more than " + EntryCounter.IDLE_EXIT_SEC
                    + " s; the empty level and the count are kept, entries during the gap are missed");
        }
        boolean healthy = entries.isHealthy();
        if (entriesStartedClock.seconds() > 2.0 && healthy != entriesHealthy) {
            entriesHealthy = healthy;
            RunLog.event(healthy ? "CS5 ENTRY COUNTER answering again" : "CS5 ENTRY COUNTER NOT ANSWERING (no sample for 0.5 s; errors " + entries.errors() + ")");
        }
    }

    /** True when the intake was running OUT at that Clock.nanoTime() (or within 0.4 s after: elements are still leaving past the sensor). */
    private boolean intakeWasOutAt(long ns) {
        final long grace = 400_000_000L;
        if (prevIntakeMode == Intake.Mode.OUT && ns >= intakeOutStartNs) return true;
        for (long[] iv : intakeOutIntervals) {
            if (ns >= iv[0] && ns <= iv[1] + grace) return true;
        }
        return false;
    }

    /** The track is empty (a salvo started, a reject finished, or the counter has read 0 for a while): the entry count starts again and the FULL outtake ends. */
    private void resetEntryHeld(String why) {
        if (heldByEntries != 0 || entryFull) RunLog.event(String.format(Locale.US, "ENTRY COUNT reset from %d%s: %s", heldByEntries, entryFull ? " (FULL, the intake goes back IN)" : "", why));
        heldByEntries = 0;
        load.clear();
        entryFull = false;
        entryFullStartNs = 0L;
        lockRefusalLogged = "";
        lockFailures = 0;   // a salvo or a reject moved the stack: the lock may be tried again
    }

    /**
     * THE LOAD ORDER (2026-11-17; ran from 2026-11-18, while CS5 was on; specs/element-counting.md section 2.8): one letter per element counted into the held count, in the order they came in, so the FIRST letter is the
     * element nearest the flywheel, which a salvo launches first: P pollen, R red nectar, B blue nectar, ? not known (its kind has not come yet, the color could not name it, or CS5 did not see it come in
     * in this opmode: a preload). "" when nothing is held. Nothing acts on it yet: it is logged and shown on the verbose screen.
     */
    public String getLoadOrder() {
        StringBuilder sb = new StringBuilder();
        for (long[] l : load) sb.append((char) l[1]);
        return sb.toString();
    }

    private String loadOrderText() {
        return load.isEmpty() ? "-" : getLoadOrder();
    }

    /**
     * The salvo that just ended did not complete (2026-11-16): the pusher gave up on it (a jam the back-offs did not free, or the move timeout) or faulted. The entry count was set to 0 and the
     * elements were added to the launched total when the salvo STARTED, so both are put back here: the count the salvo started with plus what has entered since, and the launched total less the
     * salvo's elements. How many really left is not known, so all of them are taken to be still in the track (a robot that shows too many is launched or rejected; one that shows 0 with a
     * jammed track kept taking elements in). FULL is declared again by the next updateEntries when the count is at the capacity.
     */
    /** EMPTY PRESS GUARD: the competition TeleOp only (the autos always launch). */
    public void setEmptyPressGuardAllowed(boolean allowed) {
        emptyGuardAllowed = allowed;
        RunLog.event("SETUP empty press guard " + (allowed && EMPTY_PRESS_GUARD ? String.format(Locale.US, "ON: a launch press within %.1f s of a clean salvo is ignored when the beam saw nothing enter and no track sensor saw an element", EMPTY_PRESS_WINDOW_SEC) : "off"));
    }

    /** EMPTY PRESS GUARD: why a launch press now would launch nothing (the press is to be ignored), or null when it counts. */
    public String emptyPressRefusal() {
        if (!EMPTY_PRESS_GUARD || !emptyGuardAllowed || Double.isNaN(lastSalvoDoneT)) return null;
        double since = RunLog.seconds() - lastSalvoDoneT;
        if (since > EMPTY_PRESS_WINDOW_SEC || salvoActive || launchQueued || !lastSalvoClean) return null;
        if (pollenBeamSeen < 0 && pollenBeamThrSeen < 0) return null;   // no beam break reading: no way to be sure
        if (counter == null || !counter.isValid() || beamBlocks != beamBlocksAtSalvoStart || pollenFlag.elementReads() > 0) return null;
        return String.format(Locale.US, "%.2f s after a clean salvo, nothing entered (beam) and no track sensor saw an element (stack %s)", since, counter.slotsCompact());
    }

    /** EMPTY PRESS GUARD: the press was ignored (logged, and said on the screen's notice line). */
    public void noteEmptyPressIgnored(String why) {
        RunLog.event("COMMAND launch IGNORED (empty press guard): " + why);
        notice("Launch press ignored: the track is empty.");
    }

    private void salvoNotCompleted(String why) {
        lastSalvoClean = false;
        if (heldBeforeSalvo == 0 && launchedBySalvo == 0) return;
        int enteredSince = heldByEntries;
        heldByEntries += heldBeforeSalvo;
        load.addAll(0, loadBeforeSalvo);   // the salvo's elements are still ahead of what has entered since
        loadBeforeSalvo.clear();
        launchedTotal = Math.max(0, launchedTotal - launchedBySalvo);
        RunLog.event(String.format(Locale.US, "SALVO NOT COMPLETED (%s): the entry count is put back to %d (%d before the salvo + %d entered since), launched total back to %d (less %d); all of the salvo's elements are taken to be still held | %s",
                why, heldByEntries, heldBeforeSalvo, enteredSince, launchedTotal, launchedBySalvo, pusher.getLastResult()));
        heldBeforeSalvo = 0;
        launchedBySalvo = 0;
    }

    /** The opmode lets the always-IN intake, the pusher lock and the auto-launch act on FULL (ENTRY_FULL_ACTIONS is the master switch). Only TeleOp - Competition asks for it. */
    public void setEntryFullActionsAllowed(boolean allowed) {
        entryFullActionsAllowed = allowed;
    }

    /** True when the FULL actions are on for this opmode (FULL AUTO): the master switch ENTRY_FULL_ACTIONS and the opmode's choice. False: COUNT ONLY, the count is shown and logged, nothing acts on the CS5 FULL (the load keeper's stop of the intake on a full track, from CS1 to CS4, is separate and acts either way). */
    public boolean isEntryFullActionsOn() {
        return ENTRY_FULL_ACTIONS && entryFullActionsAllowed;
    }

    /** True while the robot is FULL by the CS5 entry count and this opmode acts on it (for the screen, the auto-launch and the pusher lock). Never true while CS5 is switched off (since 2026-12-06). */
    public boolean isEntryFull() {
        return ENTRY_FULL_ACTIONS && entryFullActionsAllowed && entryFull;
    }

    /** True while FULL and the intake runs OUT to clear a fifth element from under CS5. */
    public boolean isClearingFifth() {
        return clearingFifth && isEntryFull();
    }

    /** Elements launched since the opmode started. */
    public int getLaunchedTotal() {
        return launchedTotal;
    }

    /** The intake has run on for FULL_IN_HOLD_SEC since FULL was declared. */
    private boolean fullInHoldDone() {
        return entryFullStartNs != 0L && (Clock.nanoTime() - entryFullStartNs) / 1e9 >= FULL_IN_HOLD_SEC;
    }

    /** The short OUT of the FULL sequence is over (FULL_IN_HOLD_SEC + FULL_PRE_OUT_SEC since FULL was declared): the pusher may move to the lock now. */
    private boolean fullPreOutDone() {
        return entryFullStartNs != 0L && (Clock.nanoTime() - entryFullStartNs) / 1e9 >= FULL_IN_HOLD_SEC + FULL_PRE_OUT_SEC;
    }

    /** For the screen: where the FULL sequence is ("" when not FULL). */
    public String fullStatusText() {
        if (!isEntryFull()) return "";
        if (!fullInHoldDone()) return "FULL: INTAKE RUNNING ON";
        if (!fullPreOutDone()) return "FULL: REVERSING";
        if (clearingFifth && isClearingFifth()) return "FULL: CLEARING 5TH";
        if (FULL_LOCKS_PUSHER && lockState != LockState.LOCKED) return lockRefusalLogged.isEmpty() ? "FULL: LOCKING" : "FULL: LOCK REFUSED";
        return FULL_LOCKED_INTAKE_OUT ? "FULL: LOCKED, INTAKE OUT" : "FULL: LOCKED";
    }

    private boolean lockForFull() {
        return FULL_LOCKS_PUSHER && isEntryFull();
    }

    private void startClearingFifth(String why) {
        if (clearingFifth) return;
        clearingFifth = true;
        fifthClearStartNs = Clock.nanoTime();
        fifthClearOkStartNs = 0L;
        fifthDwellStartNs = 0L;
        RunLog.event("ENTRY FIFTH: " + why + ": the intake runs OUT until the sensor reads empty again");
    }

    /** FULL and the intake stopped: an element under CS5 (a fifth one) sends the intake OUT until the proximity is back at the empty level. */
    private void updateFifth() {
        long now = Clock.nanoTime();
        if (!isEntryFull() || !FULL_CLEARS_FIFTH || FULL_LOCKED_INTAKE_OUT || manualIntake || (FULL_LOCKS_PUSHER && lockState != LockState.LOCKED)) {
            if (!isEntryFull()) fifthArmed = false;
            fifthArmEmptyStartNs = 0L;
            clearingFifth = false;
            fifthDwellStartNs = 0L;
            fifthClearOkStartNs = 0L;
            return;
        }
        double empty = entries.baseline();
        double signal = entries.latestSignal();   // the proximity, or the summed color when the count is by color (2026-12-03): the thresholds follow it
        if (Double.isNaN(empty) || Double.isInfinite(empty) || Double.isNaN(signal) || signal < 0) return;
        double above = signal - empty;
        final double clearCounts = entries.countsByColor() ? FIFTH_CLEAR_COLOR : FIFTH_CLEAR_COUNTS;
        final double dwellCounts = entries.countsByColor() ? FIFTH_DWELL_COLOR : FIFTH_DWELL_COUNTS;
        if (!fifthArmed) {
            if (above <= clearCounts) {
                if (fifthArmEmptyStartNs == 0L) fifthArmEmptyStartNs = now;
                else if ((now - fifthArmEmptyStartNs) / 1e9 >= FIFTH_ARM_EMPTY_SEC) {
                    fifthArmed = true;
                    RunLog.event("ENTRY FIFTH watch armed: the sensor reads empty while FULL and locked");
                }
            } else {
                fifthArmEmptyStartNs = 0L;
            }
            return;
        }
        if (!clearingFifth) {
            if (now < fifthRetryUntilNs) return;
            if (above >= dwellCounts) {
                if (fifthDwellStartNs == 0L) fifthDwellStartNs = now;
                else if ((now - fifthDwellStartNs) / 1e9 >= FIFTH_DWELL_SEC) startClearingFifth(String.format(Locale.US, "an element has been under CS5 for %.1f s (+%.0f counts)", (now - fifthDwellStartNs) / 1e9, above));
            } else {
                fifthDwellStartNs = 0L;
            }
            return;
        }
        double outFor = (now - fifthClearStartNs) / 1e9;
        if (above <= clearCounts) {
            if (fifthClearOkStartNs == 0L) fifthClearOkStartNs = now;
            else if ((now - fifthClearOkStartNs) / 1e9 >= FIFTH_CLEAR_HOLD_SEC && outFor >= FIFTH_MIN_OUT_SEC) {
                clearingFifth = false;
                RunLog.event(String.format(Locale.US, "ENTRY FIFTH cleared after %.1f s: the sensor reads empty again, the intake stays stopped (FULL)", outFor));
            }
        } else {
            fifthClearOkStartNs = 0L;
        }
        if (clearingFifth && outFor >= FIFTH_CLEAR_MAX_SEC) {
            clearingFifth = false;
            fifthRetryUntilNs = now + (long) (FIFTH_RETRY_SEC * 1e9);
            RunLog.event(String.format(Locale.US, "ENTRY FIFTH: gave up after %.1f s (the sensor still reads +%.0f), trying again in %.0f s", outFor, above, FIFTH_RETRY_SEC));
        }
    }

    /** Elements that have entered (CS5) since the track was last emptied. */
    public int getHeldByEntries() {
        return heldByEntries;
    }

    /** The held count for the hand-over to the next opmode (PoseStorage.saveHeld): the CS5 entry count, or -1 when CS5 is not in the configuration (there is no count to hand over). */
    public int getHeldForHandOver() {
        return entries == null ? -1 : heldByEntries;
    }

    /**
     * Starts the CS5 held count from a known load instead of 0 (2026-11-17, user; specs/element-counting.md, target T3): an auto's preload, or the count the last opmode saved.
     * CS5 only sees elements come in, so without this the count read low until the first salvo: an auto has 4 preloaded, a TeleOp after an auto holds what the last gather left.
     * Call it before the first update. FULL is not set here: the next update declares it when the count is at the capacity. Ignored without CS5 or for a negative count.
     */
    public void setHeldByEntries(int count, String why) {
        setHeldByEntries(count, null, why);
    }

    /** As above, with the load order the last opmode saved (one letter per element, the first one in first); null or too short leaves the rest not known. */
    public void setHeldByEntries(int count, String order, String why) {
        if (entries == null || count < 0) return;
        load.clear();
        for (int i = 0; i < count; i++) {
            load.add(new long[]{0L, order != null && i < order.length() ? EntryClassifier.Kind.ofLetter(order.charAt(i)).letter : EntryClassifier.Kind.UNKNOWN.letter});
        }
        RunLog.event(String.format(Locale.US, "ENTRY COUNT starts at %d (was %d), load order %s: %s", count, heldByEntries, loadOrderText(), why));
        heldByEntries = count;
        if (count < ENTRY_CAPACITY && entryFull) {
            entryFull = false;
            entryFullStartNs = 0L;
        }
    }

    /**
     * The count for the DRIVER SCREEN (2026-11-15, user: show the CS5 count, never the other color sensors'): the CS5 entry count since the track was last emptied, or -1 when CS5 is not in the configuration or not answering
     * (the screen then shows ? HELD).
     */
    public int getShownCount() {
        if (entries == null || !entries.isStarted() || !entries.isHealthy()) return -1;
        return heldByEntries;
    }

    /**
     * For the gates that only ask whether there is anything to launch (the Hive Dash and the auto-launch, 2026-11-16): the higher of the CS5 entry count and the counter's on CS1 to CS4, as the
     * salvo's LAUNCHED figure takes it (both undercount, neither is trusted alone), or -1 when neither is reading (the caller then takes it that there is something). The gates used the counter
     * alone, which can read 0 with elements between its sensors, or stay frozen by the pusher lock, while the screen's CS5 count shows some.
     */
    public int getHeldEstimate() {
        int byEntries = getShownCount();
        int byCounter = counter != null && counter.isValid() ? counter.count() : -1;
        return Math.max(byEntries, byCounter);
    }

    /** True when CS5 is in the configuration and has started but is not answering (for the screen's alert). */
    public boolean isEntryCounterDown() {
        return entries != null && entries.isStarted() && !entries.isHealthy();
    }

    private void notice(String message) {
        RunLog.event("NOTICE " + message);
        notice = message;
        noticeTimer.reset();
    }

    /** For example "3 held (.PRB)". */
    /** The count for the DRIVER SCREEN: the letters of the load the tracker holds (see DRIVER_COUNT_STALE_SEC); -1 when there is no reading at all. */
    public int getDriverCount() {
        if (counter == null || !counter.isValid()) return -1;
        return driverLoad.length();
    }

    /** True while the driver's count is the tracker's firm answer; false shows it as "~". */
    public boolean isDriverCountFirm() {
        return driverFirm;
    }

    /** The load the driver count comes from, first out first: P, N, or ? (undecided). */
    public String getDriverLoad() {
        return driverLoad;
    }

    private String heldText() {
        return counter == null ? "no element counter" : counter.count() + " held (" + counter.slotsCompact() + ")";
    }

    /** The column names of {@link #sampleRow()}, for {@link RunLog#setSampler}. */
    public static final String SAMPLE_COLUMNS = "setpoint,fly_target,fly_vel,fly_ready,pusher_state,pusher_deg,pusher_vel,pusher_amps,intake_mode,ramp,count,slots,launch,warnings,overrides,check,fly_power,fly_amps,pusher_lock,pusher_hold,intake_amps,cs5_entries,cs5_held,cs5_full,cs5_prox,cs5f,launched_total,cs5_load,beam_blocked,beam_count,cs5s,fly_pos,load_type,trk,trk_kinds,trk_state,gate,fly_jam,eject,mixed,pre_ready,keeper,aim_lock,beam_thr,beam_thr_raw,cs1_occ,cs1_raw,cs1_full,cs1_conf,full_now,full,pusher_power,feed_wheel,pusher_plan_err_deg,pusher_plan_dps,pusher_ff,fly_ticks,fly_read_ms";

    /** The EXIT lines' context (2026-12-10): the arm speed, the flywheel power, battery and heading this loop. */
    /** True when the flywheel runs the law this class set for the launch law (not a bring-up test's own override). */
    private boolean lawOwned() {
        if (flywheel == null) return false;
        String o = flywheel.getControlModeOverride();
        return o == null ? lawOverrideSet == null : o.equals(lawOverrideSet);
    }

    private String exitContext() {
        return String.format(Locale.US, "arm %.0f deg/s, flywheel power %.2f, battery %.2f V, heading %.1f deg",
                pusher == null ? Double.NaN : pusher.getVelocityTicksPerSec() * 360.0 / Pusher.TICKS_PER_REV, flywheel == null ? Double.NaN : flywheel.getLastPower(),
                RunLog.batteryVolts(), exitPose == null ? Double.NaN : Math.toDegrees(exitPose.heading.toDouble()))
                + (flywheel != null && flywheel.isSeededV2() ? String.format(Locale.US, ", V2 pulse %.2f of the loop, trim %+.3f", flywheel.getPulseFraction(), flywheel.getV2Trim()) : "");
    }

    /** One log row of the mechanisms' state, from values already read this loop (no hub reads). */
    public String sampleRow() {
        String launch = launchQueued ? "queued" : salvoActive ? "salvo" : rejectActive ? "reject" : "idle";
        // 2026-12-10 19:36 to 2026-12-12: one %s too few: the last value (fly_read_ms) was dropped and every column after fly_ticks was one name off (fixed 2026-12-12)
        return String.format(Locale.US, "%.0f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s",
                lastSetpoint,
                flywheel == null ? "" : String.format(Locale.US, "%.0f", flywheel.getTargetVelocity()),
                flywheel == null ? "" : String.format(Locale.US, "%.0f", flywheel.getVelocity()),
                flywheel == null ? "" : flywheel.isReady(),
                pusher == null ? "" : pusher.getState(),
                pusher == null ? "" : String.format(Locale.US, "%.1f", pusher.getAngleDeg()),
                pusher == null ? "" : String.format(Locale.US, "%.0f", pusher.getVelocityTicksPerSec()),
                pusher == null ? "" : String.format(Locale.US, "%.2f", pusher.getCurrentAmps()),
                intake == null ? "" : intake.getMode(),
                ramp == null ? "" : (ramp.isDeployedTarget() ? "deployed" : "stowed"),
                counter == null ? "" : counter.count(),
                counter == null ? "" : counter.slotsCompact(),
                launch, warnings.size(), overridesCode(), pusherCheck == null ? "" : pusherCheck.statusCode(),
                flywheel == null ? "" : String.format(Locale.US, "%.2f", flywheel.getLastPower()),
                flywheel == null ? "" : String.format(Locale.US, "%.2f", flywheel.getCurrentAmps()),
                lockCode(),
                pusher == null ? "" : String.format(Locale.US, "%.2f", pusher.getHoldPower()),
                intake == null ? "" : String.format(Locale.US, "%.2f", intake.getCachedCurrentAmps()),
                entries == null || !entries.isStarted() ? "" : String.valueOf(entries.entries()),
                entries == null || !entries.isStarted() ? "" : String.valueOf(heldByEntries),
                entries == null || !entries.isStarted() ? "" : (entryFull ? "1" : "0"),
                entries == null || !entries.isStarted() ? "" : String.valueOf(entries.latestProx()),
                entries == null || !entries.isStarted() ? "" : entries.drainSamples(),
                launchedTotal,
                entries == null || !entries.isStarted() ? "" : getLoadOrder(),
                beamBreak == null ? "" : (beamBreak.isBlocked() ? "1" : "0"),
                beamBreak == null ? "" : String.valueOf(beamBreak.count()),
                entries == null || !entries.isStarted() ? "" : entries.drainColorSums(),
                flywheelPosition == null || flywheelPosition.target() == null ? "" : flywheelPosition.target() == FlywheelPosition.Element.NECTAR ? "N" : "P",
                nectarLoad ? "N" : "P",
                trackerOn ? tracker.decided() : "",
                trackerOn ? tracker.kinds() : "",
                !trackerOn ? "" : (trackerFrozenNow ? "frozen" : tracker.isFirm() ? "firm" : tracker.isSteady() ? "steady" : "settling"),
                gatePending ? "wait" : "-",
                flyJam.toString(),
                forcedNectar ? "1" : "0",
                !mixedActive ? "-" : (mixed.currentType() == null ? "-" : mixed.currentType().toString().charAt(0) + "" + (mixed.getGroup() + 1)),
                preReadyMoving ? "move" : preReadyActive ? "at" : "-",
                keeperAllowed ? keeper.getStatus().replace(',', ';') : "",
                aimLockHeld ? "1" : "0",
                beamThread == null || !beamThreadAnnounced ? "" : String.valueOf(beamThread.mergedCount()),
                beamThread == null || !beamThreadAnnounced ? "" : String.valueOf(beamThread.count()),
                cs1FlagAnnounced ? cs1Flag.columns() : ",,,",
                FULL_BY_FIT ? (fullFast ? "1" : "0") : "", fullNow ? "1" : "0",
                pusher == null ? "" : String.format(Locale.US, "%.2f", pusher.getAppliedPower() + 0.0),
                feedWheel == null ? "" : String.format(Locale.US, "%.2f", (FeedWheel.REVERSED ? -feedWheel.power() : feedWheel.power()) + 0.0),   // + toward the hold; + 0.0 so a stopped wheel reads 0.00 and not -0.00
                // the exit check's columns (2026-12-08): the position move's plan (tracking error, profile speed, feed-forward power; empty when no move runs) and the flywheel's encoder count
                pusher == null || !pusher.isPositionMoveActive() ? "" : String.format(Locale.US, "%.1f", pusher.getPidTrackingErrDeg()),
                pusher == null || !pusher.isPositionMoveActive() ? "" : String.format(Locale.US, "%.0f", pusher.getPidProfileSpeedDegS()),
                pusher == null || !pusher.isPositionMoveActive() ? "" : String.format(Locale.US, "%.3f", pusher.getPidFeedForward()),
                flywheel == null ? "" : String.valueOf(flywheel.getPositionTicks()),
                flywheel == null || Double.isNaN(flywheel.getReadAgeMs()) ? "" : String.format(Locale.US, "%.1f", flywheel.getReadAgeMs()));   // how old the flywheel read is when the row is made (2026-12-10)
    }

    public void log(Telemetry telemetry) {
        telemetry.addData("Mechanisms present", describe());
        telemetry.addData("Overrides active", overridesCode().equals("-") ? "none" : overridesCode() + "  (C counter, P pose, F flywheel open loop)");
        telemetry.addData("Open cell / distance (in)", "%s / %.1f", openCell, lastDistance);
        telemetry.addData("Flywheel setpoint (ticks/s)", "%.0f   (%s)", lastSetpoint,
                gridSpeedUsed ? String.format(Locale.US, "2-D launch grid %+.0f trim", speedTrim)
                        : useLaunchMap && !LaunchMap.isEmpty() ? String.format(Locale.US, "launch map %+.0f trim", speedTrim) : "manual");
        telemetry.addData("Pusher lock", lockText());
        if (flyJam != FlyJam.NONE) telemetry.addData("FLYWHEEL JAM", "%s (try %d of %d)", flyJam, flyJamTries, FLY_JAM_MAX_TRIES);
        if (keeperAllowed) telemetry.addData("Load keeper", "%s%s", keeper.getStatus(), keeper.isWidthFull() ? "   TRACK FULL BY WIDTH: the intake is stopped" : "");
        if (mixedAllowed) telemetry.addData("Track load (CS1 to CS4)", "%s%s%s", steadyLetters.isEmpty() ? "-" : steadyLetters, trackerOn ? "   [tracker kinds " + (tracker.kinds().isEmpty() ? "-" : tracker.kinds()) + (tracker.isSteady() ? "" : ", count settling") + "]" : "", mixedActive ? "   MIXED SALVO: " + (mixed.currentType() == null ? "-" : mixed.currentType() + " group " + (mixed.getGroup() + 1) + " of " + mixed.getGroupCount())
                : isMixedLetters(steadyLetters) ? "   (mixed: a mixed salvo)" : "");
        telemetry.addData("Launch", launchQueued ? (flywheel != null && !flywheel.isInLaunchBand() ? "QUEUED, waiting: the flywheel is " + flywheel.launchBandState() : "QUEUED, starting") : salvoActive ? "SALVO running" : "idle");
        telemetry.addData("Reject", rejectActive ? "running" : "idle");
        telemetry.addData("Launched (elements)", launchedTotal);
        if (entries != null) {
            telemetry.addData("CS5 load order", "%s   (first in = first out; P pollen, R red nectar, B blue nectar, ? not known; kinds %s)", loadOrderText(), entries.isClassifying() ? "on" : "OFF");
            telemetry.addData("CS5 entries", "%d counted, %d held by the count%s, %s", entries.entries(), heldByEntries, entryFull ? " FULL" + (clearingFifth ? ": clearing a 5th (intake OUT)" : ": intake stopped") : "", entries.isStarted() ? (entries.isHealthy() ? "answering, prox " + entries.latestProx() : "NOT ANSWERING") : "not started");
        }
        if (intake != null) intake.log(telemetry);
        if (flywheel != null) flywheel.log(telemetry);
        if (pusher != null) pusher.log(telemetry);
        if (pusherCheck != null) {
            telemetry.addData("Pusher check", "%s   last: %s (%s)", pusherCheck.statusCode(), pusherCheck.lastResult(), pusherCheck.lastDetail());
        }
        if (ramp != null) ramp.log(telemetry);
        if (counter != null) counter.log(telemetry);
        for (String w : warnings) telemetry.addLine("WARNING: " + w);
        if (!notice.isEmpty() && noticeTimer.seconds() < NOTICE_SEC) telemetry.addLine("NOTICE: " + notice);
    }

    // ---- actions for autos ----

    /** Action: queue a salvo and finish when it has completed (or been dropped). */
    public Action launch() {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestLaunch();
                }
                return launchQueued || salvoActive;
            }
        };
    }

    /** Action: run a reject and finish when it has completed. */
    public Action reject() {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestReject();
                }
                return rejectActive;
            }
        };
    }

    /** Action: ask for the intake on or off. Finishes in the same loop. */
    public Action setIntake(boolean on) {
        return new InstantAction(() -> setIntakeRequested(on));
    }

    /**
     * Action (autos): hold the intake IN whatever the element count says (the automatic stop at 4 does not end it), or let go. A reject and the outtake still win. It does nothing unless
     * FLOWER_INTAKE_THROUGH_SALVO is true. Finishes in the same loop.
     */
    public Action forceIntakeIn(boolean on) {
        return new InstantAction(() -> {
            boolean next = on && FLOWER_INTAKE_THROUGH_SALVO;
            if (next != forcedIntakeIn) {
                forcedIntakeIn = next;
                RunLog.event("COMMAND intake forced IN (auto, through the flower salvo) -> " + (next ? "ON" : "off") + " (" + heldText() + ")");
            }
        });
    }

    /** Action: deploy the ramp and finish once it has settled. */
    public Action deploy() {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestDeploy();
                }
                return ramp != null && ramp.isConfigured() && !ramp.isSettled();
            }
        };
    }

    /** Action: stow the ramp at once, with no flower check (the path must already be clear), and finish once it has settled. */
    public Action stowNow() {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestStowNow();
                }
                return ramp != null && ramp.isConfigured() && !ramp.isSettled();
            }
        };
    }

    /** Action: stow the ramp (after the robot is clear of the flower) and finish once it has settled. */
    public Action stow() {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    requestStow();
                }
                return stowPending || (ramp != null && ramp.isConfigured() && !ramp.isSettled());
            }
        };
    }
}
