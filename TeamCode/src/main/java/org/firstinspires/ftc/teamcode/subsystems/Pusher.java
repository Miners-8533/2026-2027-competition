package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Clock;
import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.InstantAction;

/**
 * The pusher: ONE pusher arm that rotates around the curved track the elements ride, driven by
 * one motor with a RELATIVE encoder and NO hard stops (it spins continuously, almost always forward).
 * The back of the arm limits how many elements enter (the 4 cap) while it sits at HOLD; a salvo takes
 * it SALVO_DEG (400, a full turn and 40 deg more) forward from the nearest HOLD, pushing the stack to the flywheel, so it rests
 * about 40 deg past a HOLD; the pusher check (PusherCheck) then parks it at CS4 and brings it back to HOLD. Design notes: specs/pusher.md.
 *
 * Control is deliberately plain: every move runs the motor at a calibratable power and cuts it when the
 * position crosses a threshold, and the brake does the rest. No PID, no velocity loop. (That is the salvo, the reject and the return to HOLD. Since 2026-12-04 there are also
 * POSITION MOVES with a speed profile and a PID, startPositionMove, which the mixed salvo and the load keeper use: see POSITION CONTROL below.)
 *   - A forward move (salvo, or a return to HOLD) runs at SWEEP_POWER and drops to the gentler
 *     APPROACH_POWER for the last APPROACH_DEG, then stops STOP_EARLY_DEG before the target.
 *   - A reject reverses at REJECT_POWER, finishing on the nearest HOLD behind.
 *   - Position is an angle on a circle: HOLD is 0 degrees, one revolution is TICKS_PER_REV ticks, and a
 *     "HOLD" is any multiple of it. Targets are absolute multiples, so landing errors do not accumulate.
 *
 * Localization: the encoder is relative, so the code assumes the pusher is at HOLD at init (Reference
 * ASSUME_AT_HOLD) and saves that zero in a static. A TeleOp after an auto uses Reference CONTINUE to keep
 * the auto's zero. The encoder is never reset in code. The encoder may count opposite to the motor
 * (ENCODER_SIGN), and the motor runs WITHOUT the hub's closed-loop encoder modes.
 *
 * Landing accuracy depends on calibrating SWEEP_POWER, APPROACH_POWER and STOP_EARLY_DEG on the real pusher
 * (the Launch Grid Tuner or the TeleOp); the reading to watch is the error to the nearest HOLD. Since 2026-11-05 an ACTIVE HOLD
 * (HOLD_SERVO_ENABLED) latches the angle where the arm comes to rest and pushes it back when it drifts, besides the small nudge forward if it comes to rest a little short.
 * Call {@link #update()} once per loop.
 */
@Config
public class Pusher {

    /** Encoder ticks for one full pusher revolution. goBILDA's 751.8 for the 26.9:1 motor; ten bench turns read 751.6. */
    public static double TICKS_PER_REV = 751.8;
    /**
     * +1 if the SDK encoder count rises when the arm moves forward (the way a positive power drives it), -1 if
     * it falls. The pusher bench's encoder polarity opposes its motor's (a positive command counted DOWN).
     */
    public static double ENCODER_SIGN = -1.0;

    // set from robot runs (the date is at each value)
    /**
     * Forward power for a salvo or a return to HOLD, until APPROACH_DEG from the target. 0.30 (back from 0.37 on 2026-11-14, user); it was 0.37 from 2026-11-12 (the Launch Salvo Speed Study of that day: the salvo turns at about
     * 433 deg/s and takes 1.01 s to the stop threshold, against 354 deg/s and 1.21 s at 0.30; the flywheel dip during a salvo did not change with the power). It was 0.6, halved to 0.3 on 2026-10-31.
     */
    public static double SWEEP_POWER = 0.30;   // back to 0.30 on 2026-11-14 (user), from 0.37
    /** Forward power for the last APPROACH_DEG of a move, so it lands gently. The same as SWEEP_POWER since 2026-11-12 (it was 0.25; the study at 0.37 ran both at the same power). */
    public static double APPROACH_POWER = 0.30;   // back to 0.30 on 2026-11-14 (user), kept equal to SWEEP_POWER
    /**
     * Fast approach (2026-12-09, user; built, NOT run): power of a salvo started with {@link #startSalvoFastApproach} until the hand-back to SWEEP_POWER. 0 = no fast approach.
     * The hand-back is predicted from the pusher model of specs/pusher.md section 8 (speed = (power x volts / 12.7 - PID_KS_FWD) / PID_KV, 21.5 ms time constant, 8.5 ms delay):
     * the arm hands back when, still at this power until the next loop's write takes effect (APPROACH_LOOP_ALLOWANCE times the last loop, plus the delay), and then slowing to
     * SWEEP_POWER's speed, it would reach the approach's end. In the PC model (loops 25 to 55 ms, +-30 % jitter, 11.5 to 13.4 V) the arm reaches the end at 304 to 479 deg/s
     * (335 to 395 at SWEEP_POWER alone; one-sweep salvos have run 316 to 580) and 0.06 to 0.15 s sooner.
     */
    public static double APPROACH_BOOST_POWER = 0.65;
    /** The next loop may come this many times the last loop's length later (loop jitter); larger hands back earlier. */
    public static double APPROACH_LOOP_ALLOWANCE = 1.3;
    /** The model's time constant and delay of the arm's answer to a power step (specs/pusher.md section 8). */
    public static double MODEL_TAU_S = 0.0215;
    public static double MODEL_DELAY_S = 0.0085;
    /** Degrees before the target where the power drops to APPROACH_POWER. 0 turns the slow approach off. */
    public static double APPROACH_DEG = 30.0;
    /** Cut the power this many degrees before the target; the brake and coasting cover the rest. Calibrate. */
    public static double STOP_EARLY_DEG = 3.0;
    /**
     * Also cut this many seconds' worth of the arm's current speed early. Speed times this is the extra distance
     * the arm still travels after the cut (loop delay plus coasting), so one value covers the fast sweep and the
     * slow approach where a fixed STOP_EARLY_DEG cannot. Calibrate it from "Pusher last settle". 0 turns it off.
     */
    public static double COAST_LOOKAHEAD_S = 0.0;
    /** Reverse power of a reject. 0.30 since 2026-11-14 (user: too fast), the same as the salvo's SWEEP_POWER; it was 0.6, which ran at 690 to 785 deg/s and coasted 7 to 13 deg past the target (14:36 TeleOp, 7 rejects of 0.52 to 0.91 s). Expect about 370 deg/s and 0.9 s. */
    public static double REJECT_POWER = 0.30;
    /**
     * How far a salvo turns the arm, in degrees forward from the nearest HOLD: a full turn (360) and a margin so the last element is
     * surely out. The arm rests this far (less 360) past a HOLD, and the next salvo targets the nearest HOLD plus this again, so
     * nothing accumulates when the pusher check does not run in between.
     */
    public static double SALVO_DEG = 400.0;
    /** A reject reverses about this far and finishes on the nearest HOLD behind (330 leaves it 30 deg short of a full turn, so it finishes a full reverse turn). */
    public static double REJECT_DEG = 330.0;
    /**
     * HOLD REST OFFSET (2026-12-11, user: "move our hold position -25 degrees so it would be closer to CS4", all autos and the TeleOp; built, NOT run). Where the arm RESTS, in degrees
     * from the HOLD frame's 0. The frame itself does not move: the arm is still placed at 0 at INIT (the zero) and does not move at INIT, the pusher check still anchors 0 by CS4
     * (326.7), and every angle "past the HOLD" (the predicted exits, the launch-ready angles, SALVO_DEG, the sensor angles) is still counted from 0. Only the rest spot moves: the
     * return to HOLD, the firm HOLD, the settle nudge, a reject's end, the unlock and re-home, and the "at HOLD" test use 0 + this. The arm first goes there at its first return
     * (after the first salvo and pusher check). 0 = the old behaviour.
     */
    public static double HOLD_REST_OFFSET_DEG = -25.0;
    /** Within this many degrees of a HOLD (the rest spot, HOLD_REST_OFFSET_DEG) counts as "at HOLD". */
    public static double HOLD_TOLERANCE_DEG = 8.0;
    /** The arm counts as stopped below this speed. */
    public static double STOP_SPEED_TICKS_PER_SEC = 30.0;
    /** If it comes to rest short of HOLD by more than the tolerance but less than this, it nudges forward. 0 turns the nudge off. */
    public static double AUTO_CORRECT_MAX_DEG = 45.0;
    /**
     * ACTIVE HOLD (2026-11-05): in the HOLD state the motor used to be at 0 power with the brake, which resists motion but does not hold a position, so a push or the pollen pressure
     * could walk the arm away (logs of 2026-11-05: the arm sat more than 10 deg from where it stopped for 30 to 46 percent of the parked time). Now, once the arm has been still
     * for HOLD_LATCH_SEC wherever it came to rest (HOLD, the 40 deg past it after a salvo, the lock), that angle is latched and a small P power pushes it back when it
     * drifts more than HOLD_DEADBAND_DEG: HOLD_KP_POWER_PER_DEG per degree, at least HOLD_MIN_POWER (to beat the friction), at most HOLD_MAX_POWER, in 0.01 steps (each change is
     * a hub write). If it needs the maximum for HOLD_GIVE_UP_SEC (it cannot be held: a jam, or a stack pushing harder than the cap) the hold is released until the next move so the
     * motor does not cook. Not used after a move gave up, or when the pusher is not calibrated.
     */
    public static boolean HOLD_SERVO_ENABLED = true;
    public static double HOLD_KP_POWER_PER_DEG = 0.012;
    public static double HOLD_MIN_POWER = 0.05;
    public static double HOLD_MAX_POWER = 0.15;
    public static double HOLD_DEADBAND_DEG = 2.0;
    public static double HOLD_LATCH_SEC = 0.3;
    public static double HOLD_GIVE_UP_SEC = 2.0;
    /** Default power for a seek (a short move to a given position, either direction). */
    public static double SEEK_POWER = 0.2;
    /**
     * The LOCK position (2026-11-04): with the robot full the arm moves this far forward of a HOLD and rests there, across the intake entrance, so the pollen cannot roll back
     * out (and a fifth cannot get in). It moves the pollen forward a little but does not launch one. A salvo from here targets the nearest HOLD behind plus SALVO_DEG, so it
     * turns SALVO_DEG - LOCK_DEG (310). Unlocking reverses to that HOLD. The lock and unlock are seeks at LOCK_POWER.
     * Since 2026-12-07 nothing calls startLock() (the plain 90 deg lock): its only callers were the preload pre-position of the deleted Cybugs and Primary autos (Mechanisms.preparePusherForLaunch, no callers either). Kept in the code;
     * every lock now goes to LAUNCH_READY_DEG, from where a salvo turns 259 deg.
     */
    public static double LOCK_DEG = 90.0;
    /**
     * The LAUNCH-READY position (2026-11-19, user): where the pusher lock of a target lock or a Hive Dash (Mechanisms.PUSHER_LOCK_ENABLED; asked for by the autos only since 2026-11-21, TeleOpCompetition.LAUNCH_READY_IN_TELEOP false) parks the arm: right behind the stack, with the first pollen pushed up
     * to the bottom of the feed ramp, so a salvo from here has less to turn (SALVO_DEG less this) and the first element is in the flywheel at once. A first guess from data, then set from robot runs (the comment below): in 192 four-pollen salvos of
     * 2026-11-18 the first pollen was in front of CS2 (the top of the feed ramp) after 171 deg of arm travel from the salvo start (the pollen after it at 226, 288 and 328 deg, a pitch of about 55 deg); this is 171 less 30 (156 first, 141 since the night of 2026-11-19). The
     * 90 deg lock (startLock(), LOCK_DEG) is not changed and has had no caller since 2026-12-07. Keep it under 180: past that the nearest HOLD is the next one and a salvo would turn a full revolution more.
     */
    // 141 from 2026-11-19 night (user: 15 deg further back, "so we are not quite so close to the flywheel"; it was 156, which landed at 151.8 to 159.6 deg in the 22:48 and 23:15 Solo runs and at 154 in the TeleOp).
    public static double LAUNCH_READY_DEG = 141.0;
    public static double LOCK_POWER = 0.25;
    /** The arm counts as locked when it is stopped within this many degrees of the lock angle it was sent to (12 short of it, and 12 past it; up to LOCK_STAY_AHEAD_DEG past it for the launch-ready lock, startLockNearest). */
    public static double LOCK_TOLERANCE_DEG = 12.0;
    /**
     * The launch-ready lock (startLockNearest) stops about LOCK_OVERSHOOT_DEG PAST its target (2026-11-19 logs: it landed 159 to 168.5 deg for a 156 target, cut off 4 to 6 deg early and then coasting on), so the seek
     * is aimed that much short. An arm up to LOCK_STAY_AHEAD_DEG PAST the launch-ready angle counts as locked and is not moved again: the 21:59 run landed at 168.5, outside the 12 deg tolerance, the lock was
     * called failed, and the forward-only retry went a whole lap (348 deg) through the launch zone, which pushed an element out.
     */
    public static double LOCK_OVERSHOOT_DEG = 9.0, LOCK_STAY_AHEAD_DEG = 25.0;

    /**
     * POSITION CONTROL (2026-11-15, user: a real PID; written on the branch flywheel-servo-prototype, on integration since 2026-12-04; the mixed launch and mixed salvo opmodes and the TeleOp's mixed salvos run on it since 2026-12-05). {@link #startPositionMove} drives the arm to a target with a motion profile (a trapezoid: PID_MAX_SPEED_DEG_S, PID_MAX_ACCEL_DEG_S2)
     * and, each loop, power = (kS sign + kV profile speed + kA profile acceleration) x (12 V / battery volts) + kP error + kI integral + kD (profile speed - speed). The error is the profile's position less the arm's, in degrees.
     * The move ends when the profile has arrived and the arm is within PID_TOL_DEG, slower than PID_DONE_SPEED_DEG_S, for PID_SETTLE_SEC (or PID_SETTLE_TIMEOUT_S after the profile arrived), and the active hold latches there.
     * The values are measured by the Pusher Auto Tune opmode (it leaves the best ones in these statics until the app restarts; copy them here). Units: power per degree, per degree/s, per degree/s2.
     * PID_ENABLED is the switch for the callers that have both ways (the salvo and the other moves still use the threshold cut, the old way, until they are moved over). NOTHING READS IT (2026-12-07): the callers (LoadKeeper, Mechanisms, MixedSalvo and the bring-up opmodes) use startPositionMove directly.
     */
    public static boolean PID_ENABLED = false;
    // the values of the Pusher Auto Tune search of 2026-11-15 21:24 (34 candidates, 40 ms loop; final check on 8 other moves: worst rest error 1.46 deg, worst overshoot 3.2 deg, no timeouts); kS is about the mean of the four runs (0.044 to 0.065)
    public static double PID_KP = 0.00973, PID_KI = 0.0, PID_KD = 0.00045;
    // PID_KV and PID_KA refit 2026-12-05 from the Pusher Open Loop Study (two batteries, 11.2 V and 13.4 V, unloaded): speed = (power x volts / PID_REFERENCE_VOLTS - kS) / kV fits within 3 % over 0.15 to 1.0 power in both directions,
    // kV 0.000669 to 0.000689 (0.00068 used; was 0.00065); the arm answers a power step with a delay of about 8.5 ms and a time constant of about 21.5 ms at every power and both voltages, so kA = tau x kV = 0.000015 (was 0.000021).
    // kS is left at the value the Auto Tune measured on the loaded arm: the unloaded fit gives 0.029 to 0.042 (kinetic friction, empty track), lower than a loaded arm needs.
    public static double PID_KV = 0.00068, PID_KA = 0.000015, PID_KS_FWD = 0.048, PID_KS_REV = 0.048;
    public static double PID_MAX_POWER = 0.45;
    public static double PID_MAX_SPEED_DEG_S = 400.0, PID_MAX_ACCEL_DEG_S2 = 400.0;
    // the profile of the move running now (startPositionMove sets them: the PID_* values, or the caller's own)
    private double moveMaxSpeedDegS = 400.0, moveMaxAccelDegS2 = 400.0, movePowerCap = 0.45, moveTolDeg = 1.0, moveDoneSpeedDegS = 25.0;
    public static double PID_TOL_DEG = 1.0, PID_DONE_SPEED_DEG_S = 25.0, PID_SETTLE_SEC = 0.06, PID_SETTLE_TIMEOUT_S = 0.6;
    /**
     * ENDED CLOSE (2026-12-06, user; built, NOT run on the robot): a move also ends when, after its profile has arrived, the arm has stayed within PID_CLOSE_TOL_DEG of the target (or the move's own tolerance, if that is wider)
     * for PID_CLOSE_SEC, whatever its speed. Why: with elements in the track the arm does not come to rest inside PID_TOL_DEG, it swings about 3 deg either side of the target (the 01:00 TeleOp of 2026-12-06: a nectar
     * wait at 30 deg read 31.7, 30.7, 31.7, 28.3, 31.7, 26.9, 32.7 at up to 200 deg/s), never holds the tolerance and waits out PID_SETTLE_TIMEOUT_S: 1.12 s against 0.67 s for the nectar wait (2 of 7 moves), 1.71 s against
     * 1.14 s for the pre-ready move (2 of 5), 5 of 7 nectar waits in the 00:38 Mixed Salvo Test, and the launch gate waits behind the move. The time-out ended those moves 0.6 to 3.7 deg off, so ending at 4 deg loses no
     * accuracy, and the active hold takes over at the target as it does after a time-out. 0.25 s, not less: a move that is settling normally holds its tolerance about 0.1 s after the profile arrives, and this must not end
     * it first. So a move that would have timed out ends about 0.35 s sooner. PID_CLOSE_SEC 0 turns it off (the moves end as before).
     */
    public static double PID_CLOSE_TOL_DEG = 4.0, PID_CLOSE_SEC = 0.25;
    /** The integral only runs within this many degrees of the target, and its power is at most PID_I_MAX_POWER. */
    public static double PID_I_ZONE_DEG = 6.0, PID_I_MAX_POWER = 0.12;
    /** The battery voltage the feed-forward values were measured at; the feed-forward is scaled by this over the voltage given to {@link #setBatteryVolts}. */
    public static double PID_REFERENCE_VOLTS = 12.7;
    /**
     * The speed the PID's D term and the end-of-move check use. The hub's own velocity reads about 60 ms late and in steps of 9.6 deg/s (the 2026-11-15 auto tune at a 40 ms loop: the arm had stopped while it still read 134 deg/s, and a kD of
     * 2 x kV made the power flip between +0.45 and -0.45 every loop). With false the speed is the change of the position over the loop, smoothed: PID_VELOCITY_FILTER is the weight of the newest loop (1 = no smoothing).
     */
    public static boolean PID_USE_HUB_VELOCITY = false;
    /** The feedback (P, I and D) is multiplied by this while the arm is AHEAD of the profile (past it in the direction of the move): the plant brakes hard only at or below zero power, so a firmer pull-back when it runs ahead keeps the coast short. 1 = no difference. */
    public static double PID_AHEAD_BOOST = 1.0;
    /**
     * HOLD THE TARGET AFTER A POSITION MOVE (2026-11-15, the 5 deg steps of the 21:53 Pusher Index Test with elements loaded: the move ended with the arm on target, then the threshold-free brake let the stack push it BACK 1 to 5 deg
     * within 0.5 s, and the weak active hold, which latches where the arm happens to rest after 0.3 s with a 2 deg deadband, did not bring it back). With PID_HOLD_AFTER the active hold latches at once at the TARGET (not
     * where the arm rests) and pushes back when it drifts more than PID_HOLD_DEADBAND_DEG, at PID_HOLD_KP power per degree (at least HOLD_MIN_POWER, at most HOLD_MAX_POWER), until the next move.
     */
    public static boolean PID_HOLD_AFTER = true;
    public static double PID_HOLD_DEADBAND_DEG = 0.5, PID_HOLD_KP = 0.03;
    /**
     * UNSTICK (2026-11-15, the Pusher Index Test with a pollen load: 6 of 27 steps stopped 1.6 to 15 deg short, one of them at 0 deg moved, all at the same places on the track): while the arm wants to move (more than PID_STUCK_MIN_ERR_DEG to go)
     * and is slower than PID_STUCK_SPEED_DEG_S, an extra power in the direction of the error builds up at PID_BOOST_PER_S per second up to PID_BOOST_MAX, and falls away at twice that rate once it moves. The plain P term gave 0.15 at 15 deg to go, not enough there.
     */
    public static double PID_STUCK_SPEED_DEG_S = 15.0, PID_STUCK_MIN_ERR_DEG = 1.0, PID_BOOST_PER_S = 0.9, PID_BOOST_MAX = 0.35;   // 0.6 per s and 0.25 until 2026-11-15 21:41 (7 percent of 173 loaded steps still stalled at the flywheel nip)
    public static double PID_VELOCITY_FILTER = 0.4;

    /** How often (ms) the motor current is refreshed for the display when no stall check needs it. */
    public static double CURRENT_DISPLAY_REFRESH_MS = 250.0;
    public static double STALL_CURRENT_A = 6.0;
    public static double STALL_TIME_S = 0.3;
    public static double STALL_GRACE_S = 0.3;
    public static double STALL_MIN_TICKS_PER_SEC = 20.0;
    public static double STALL_MIN_JOG_POWER = 0.15;
    /**
     * TEMPORARILY OFF: with false the pusher never faults (no stall detection, no progress check), so a drive team has nothing to read or
     * clear in a match; a jam is handled by the operator pressing reject. Instead a move that has not finished within MOVE_TIMEOUT_S just
     * stops (the motor is released, the state goes back to HOLD, the log says so). Set true to get the faults back.
     */
    public static boolean FAULTS_ENABLED = false;
    public static double MOVE_TIMEOUT_S = 3.0;
    /** A move that gains less than PROGRESS_MIN_GAIN_DEG in PROGRESS_TIMEOUT_S faults (wrong sign or direction, or a jam). */
    public static double PROGRESS_TIMEOUT_S = 1.5;
    public static double PROGRESS_MIN_GAIN_DEG = 2.0;
    /**
     * AUTOMATIC JAM RESOLUTION (2026-11-06, the user's design). The logs of 11-05 and 11-06 had 10 stuck moves (8 salvos, a reject, a lock seek): the arm stopped within 1 to 11 deg of where it started (the
     * lock seek at 67 deg) and sat there at 1.4 to 2.5 A until the 3 s MOVE_TIMEOUT_S, while a moving arm draws a median 0.22 A (99th percentile 0.9 A). A FORWARD move (salvo, return, the lock seek; since
     * 2026-11-10 not the pusher check's park and sweep, see forwardMove) that has run JAM_GRACE_S and then sits at under JAM_MAX_TICKS_PER_SEC with more than JAM_AMPS for JAM_TIME_S is a jam: the arm backs off half a pollen (the user: 90 deg is
     * one pollen on the rotary transport) and goes on with the move it was doing. The user's rule, 2026-11-06: a jammed LOCK backs off to JAM_BEHIND_HOLD_DEG BEHIND the HOLD position, ON PURPOSE (the nearest 'half
     * a pollen before a HOLD' point behind the stuck arm: stuck 67 deg past a HOLD it goes back to 45 deg before it, a run-up); a jammed SALVO (or return) backs off JAM_SALVO_BACKOFF_DEG from where it is stuck
     * (a jam mid-sweep must not retreat far; 8 of the 10 logged jams were salvos stuck at 66 to 69 deg after starting from the lock). At most JAM_RETRIES times per move (JAM_RETRIES_AUTO in the autos, where the time is
     * tight); the move's own MOVE_TIMEOUT_S keeps running, so a jam never costs more than the 3 s of today. When the retries are used up the move gives up at once (it used to wait out the 3 s) and the
     * jam is reported. Reverse moves (reject, unlock) are left alone: backing off from one would sweep pollen forward.
     */
    public static boolean JAM_RESOLVE_ENABLED = true;
    public static double JAM_AMPS = 1.2, JAM_TIME_S = 0.3, JAM_GRACE_S = 0.4, JAM_RESUME_GRACE_S = 0.3, JAM_MAX_TICKS_PER_SEC = 20.0;
    /** A jammed LOCK (a forward seek) backs off to this far BEHIND a HOLD (a run-up through HOLD); a jammed SALVO or return backs off this far from where it is stuck (then finishes). */
    public static double JAM_BEHIND_HOLD_DEG = 45.0, JAM_SALVO_BACKOFF_DEG = 45.0, JAM_MIN_BACKOFF_DEG = 10.0, JAM_BACKOFF_POWER = 0.25;
    public static int JAM_RETRIES = 2, JAM_RETRIES_AUTO = 1;

    /** HOLD = idle and braked; SALVO and RETURN are forward moves; REJECT reverses; SEEK goes to a given position either way (the pusher check); JOG is open loop for bring-up. */
    public enum State { HOLD, SALVO, RETURN, REJECT, SEEK, JOG, STALLED }

    public enum Reference { ASSUME_AT_HOLD, CONTINUE }

    private static boolean savedReferenceValid = false;
    private static int savedHomeRaw = 0;
    /** True once a pusher check has seen the arm where the zero says (or corrected it); false whenever the zero is only an assumption. */
    private static boolean zeroVerified = false;

    private final DcMotorEx motor;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime progressTimer = new ElapsedTime();
    private final ElapsedTime restTimer = new ElapsedTime();
    private int homeRaw;
    private final boolean referenceFromSaved;
    private State state = State.HOLD;
    private double jogPower = 0.0;
    private boolean autoCorrect = true;
    private double seekDir = 1.0;
    private double seekPower = 0.2;
    private double targetTicks = 0.0;
    private double boostEndTicks = Double.NaN;   // fast approach: hand back to SWEEP_POWER before the arm passes this (NaN = no boost)
    private double boostEndDeg = Double.NaN;
    private long boostStartNs = 0L;               // the first loop that wrote the boost power (0 = not yet)
    private long lastUpdateNs = 0L;
    private double lastLoopS = 0.04;
    private String boostReport = null;
    private boolean approachOnly = false;          // startApproachOnly: a forward move to the ready angle that stops there unless continueApproachAsSalvo makes it the salvo
    private double approachHoldTicks = Double.NaN; // the HOLD the approach started from
    private double salvoTargetTicks = Double.NaN;   // the target of the salvo that started last (targetTicks changes during a jam back-off), for isInLaunchSweep
    private boolean stalling = false;
    // active hold (HOLD_SERVO_ENABLED)
    private boolean holdLatched = false;
    private double holdLatchTicks = 0.0;
    private double holdPowerNow = 0.0;
    private boolean holdSaturated = false;
    private boolean holdGaveUp = false;
    private final ElapsedTime holdSaturatedClock = new ElapsedTime();
    private final ElapsedTime holdEpisodeClock = new ElapsedTime();
    private double holdPeakErrDeg = 0.0, holdPeakPower = 0.0, holdActiveSec = 0.0;
    private boolean holdActive = false;
    private final ElapsedTime holdActiveClock = new ElapsedTime();
    private String holdReport = null;
    // automatic jam resolution
    private int maxJamRetries = JAM_RETRIES, jamRetriesUsed = 0;
    private boolean jamBackoffActive = false, jamStalling = false, jamUnresolved = false, jamResolvedNotice = false;
    private State jamResumeState = State.HOLD;
    private double jamResumeTarget = 0.0, jamResumeSeekDir = 1.0, jamResumeSeekPower = 0.2;
    private final ElapsedTime jamClock = new ElapsedTime();
    private final ElapsedTime jamResumeClock = new ElapsedTime();
    private String jamReport = null;
    private double lockOverTolDeg = 12.0;   // how far PAST the lock angle still counts as locked (the launch-ready lock allows more)
    private double lockTargetDeg = 90.0;   // where the lock in progress or the last one was sent (isLocked checks against it)
    // position control (PID_*)
    private boolean pidMode = false;
    private double pidPos = 0.0, pidVel = 0.0, pidIntegral = 0.0, pidStartTicks = 0.0, pidPeakOvershootDeg = 0.0;
    private long pidLastNs = 0L;
    private double pidPrevTicks = 0.0, pidVelMeasTicks = 0.0, pidBoost = 0.0;
    private boolean pidHolding = false;   // the active hold is holding the target of a position move (PID_HOLD_AFTER)
    private boolean pidArrived = false, pidInTol = false, pidInClose = false;
    private final ElapsedTime pidArrivedClock = new ElapsedTime(), pidTolClock = new ElapsedTime(), pidCloseClock = new ElapsedTime();
    private double batteryVolts = 12.0;
    private double pidLastFinalErrDeg = Double.NaN, pidLastOvershootDeg = Double.NaN, pidLastSeconds = Double.NaN;
    private boolean pidLastTimedOut = false, pidLastEndedClose = false;
    private boolean lockSeek = false;   // the SEEK in progress is the lock (startLock or startLockNearest): the only seek the jam resolution backs off
    private boolean gaveUp = false;   // the last move timed out (MOVE_TIMEOUT_S): the arm stays where it is until the next move is commanded
    private double moveTimeoutFloorS = 0.0;   // setMoveTimeoutFloor: a move may take at least this long before it is given up (0 = MOVE_TIMEOUT_S alone)
    private String faultReason = "";
    private double progressBest = Double.NEGATIVE_INFINITY;
    private double moveStartTicks = 0.0;
    private String lastCommand = "none yet";
    private String lastResult = "-";
    private String lastSettle = "-";
    private boolean pendingSettle = false;
    private double cutUnwrapped = 0.0, cutSpeedDegPerSec = 0.0, cutRemainingDeg = 0.0, cutDirection = 1.0;

    // Hub calls are blocking round trips, so this class talks to the hub in only two places: readSensors() once at
    // the top of update(), and setMotorPower() when the command actually changes. Everything else uses these.
    private final ElapsedTime currentTimer = new ElapsedTime();
    private int rawTicks = 0;
    private double velocityRaw = 0.0;
    private double currentA = 0.0;
    private double lastPower = 0.0;
    private boolean currentEveryLoop = false;   // setCurrentEveryLoop(): the coordinator asks for it during a salvo (the exit check's load signal)
    private double pidLastFf = Double.NaN, pidLastErrDeg = Double.NaN;   // the last position-move loop's feed-forward power and tracking error, for the log

    public Pusher(HardwareMap hardwareMap, Reference reference) {
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        motor = hardwareMap.get(DcMotorEx.class, "gate");
        motor.setDirection(profile.pusherDirection);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);

        int raw = motor.getCurrentPosition();
        rawTicks = raw;
        if (reference == Reference.CONTINUE && savedReferenceValid) {
            homeRaw = savedHomeRaw;
            referenceFromSaved = true;
        } else {
            homeRaw = raw;
            referenceFromSaved = false;
        }
        if (!referenceFromSaved) zeroVerified = false;   // a zero taken from where the arm happens to be is only assumed to be HOLD
        savedReferenceValid = true;
        savedHomeRaw = homeRaw;
    }

    /** True once a pusher check has verified the zero against CS4 since it was last assumed or set by hand. */
    public static boolean isZeroVerified() {
        return zeroVerified;
    }

    public static void setZeroVerified(boolean verified) {
        zeroVerified = verified;
    }

    public boolean isCalibrated() {
        return TICKS_PER_REV > 0.0;
    }

    /** True if the zero came from a saved auto reference rather than being assumed at this init. */
    public boolean referenceFromSaved() {
        return referenceFromSaved;
    }

    /** Declare the pusher to be at HOLD right now (bring-up). The encoder is not reset, only the reference. */
    public void markHoldHere() {
        readSensors();
        homeRaw = rawTicks;
        savedHomeRaw = homeRaw;
        savedReferenceValid = true;
        zeroVerified = false;
    }

    /** The one place the sensors are read from the hub. Current is only read when the stall check or the display needs it. */
    private void readSensors() {
        rawTicks = motor.getCurrentPosition();
        velocityRaw = motor.getVelocity();
        boolean maybeBlocked = isCommanded() && moveTimer.seconds() > STALL_GRACE_S
                && Math.abs(velocityRaw) < STALL_MIN_TICKS_PER_SEC;
        if (maybeBlocked || currentEveryLoop || currentTimer.milliseconds() > CURRENT_DISPLAY_REFRESH_MS) {
            currentA = motor.getCurrent(CurrentUnit.AMPS);
            currentTimer.reset();
        }
    }

    /** Write the motor power only when it changed; each write is a blocking round trip to the hub. */
    private void setMotorPower(double power) {
        if (power != lastPower) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    private boolean isCommanded() {
        return state == State.SALVO || state == State.RETURN || state == State.REJECT || state == State.SEEK
                || (state == State.JOG && Math.abs(jogPower) >= STALL_MIN_JOG_POWER);
    }

    /**
     * True while a SALVO is moving forward, from its START up to the next HOLD (360 deg past the HOLD it started from) (2026-11-14; it began at the LOCK position, 90 deg, until the same
     * day: the 12:35 TeleOp showed the robot still coasting 2 to 4 in when a salvo was fired while driving, because the first 90 deg ran with the sticks live). The salvo targets that first HOLD
     * plus SALVO_DEG, so the end is the target less (SALVO_DEG - 360). The 2026-11-07 to 11-12 logs: the last element leaves at a median 221 deg of the travel (90th percentile 345), so the
     * window covers it and not the arm's last 40 deg and its coast. The TeleOp holds the driver's translation and brakes the robot while it is true.
     */
    public boolean isInLaunchSweep() {
        if (state != State.SALVO || !isCalibrated() || Double.isNaN(salvoTargetTicks)) return false;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double progressDeg = (getUnwrappedTicks() - (salvoTargetTicks - SALVO_DEG * ticksPerDeg)) / ticksPerDeg;   // past the HOLD the salvo started from
        return progressDeg < 360.0;
    }

    /** How far the salvo has turned past the HOLD it started from, degrees (for the log); NaN when no salvo runs. */
    public double getSalvoProgressDeg() {
        if (state != State.SALVO || !isCalibrated() || Double.isNaN(salvoTargetTicks)) return Double.NaN;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        return (getUnwrappedTicks() - (salvoTargetTicks - SALVO_DEG * ticksPerDeg)) / ticksPerDeg;
    }

    public State getState() {
        return state;
    }

    public boolean isStalled() {
        return state == State.STALLED;
    }

    /**
     * A move is given up after MOVE_TIMEOUT_S or this many seconds, whichever is longer; 0 = MOVE_TIMEOUT_S alone. For a caller whose moves are long (a mixed salvo). It belongs to this Pusher, so it ends
     * with the opmode (2026-12-07, code review: the mixed salvo raised the static MOVE_TIMEOUT_S and put it back when it finished, which a crash in between left raised for every later opmode).
     */
    public void setMoveTimeoutFloor(double seconds) {
        moveTimeoutFloorS = Math.max(0.0, seconds);
    }

    /** True after a move gave up (took longer than MOVE_TIMEOUT_S): the arm was left where it is, with no nudge to HOLD, until a new move starts. */
    public boolean isGaveUp() {
        return gaveUp;
    }

    /** Ticks forward of HOLD since the zero, accumulating across revolutions. */
    public double getUnwrappedTicks() {
        return ENCODER_SIGN * (rawTicks - homeRaw);
    }

    /** The SDK's encoder count, before ENCODER_SIGN and the HOLD zero (bring-up). */
    public int getRawTicks() {
        return rawTicks;
    }

    /** Pusher angle in [0, 360) from HOLD, or NaN until TICKS_PER_REV is set. */
    public double getAngleDeg() {
        if (!isCalibrated()) return Double.NaN;
        double angle = getUnwrappedTicks() * 360.0 / TICKS_PER_REV;
        return ((angle % 360.0) + 360.0) % 360.0;
    }

    /** Signed so that forward is positive, whatever the encoder wiring. */
    public double getVelocityTicksPerSec() {
        return ENCODER_SIGN * velocityRaw;
    }

    /**
     * Read the motor current on every update while on (one more blocking hub call a loop), instead of every CURRENT_DISPLAY_REFRESH_MS. The coordinator turns it on for the length of a salvo
     * (Mechanisms.CURRENT_EVERY_LOOP_IN_SALVO, 2026-12-08), so the log's pusher_amps shows the load of each element the arm pushes (specs/logging.md, the exit check).
     */
    public void setCurrentEveryLoop(boolean on) {
        currentEveryLoop = on;
    }

    /** Motor current as of the last read: fresh while a move could be blocked or while setCurrentEveryLoop is on, otherwise refreshed a few times a second. */
    public double getCurrentAmps() {
        return currentA;
    }

    private double nearestHoldTicks() {
        return Math.round(getUnwrappedTicks() / TICKS_PER_REV) * TICKS_PER_REV;
    }

    /** Ticks of HOLD_REST_OFFSET_DEG. */
    private static double restOffsetTicks() {
        return HOLD_REST_OFFSET_DEG * TICKS_PER_REV / 360.0;
    }

    /** The rest spot (a HOLD plus HOLD_REST_OFFSET_DEG) nearest to the arm. */
    private double nearestRestTicks() {
        double off = restOffsetTicks();
        return Math.round((getUnwrappedTicks() - off) / TICKS_PER_REV) * TICKS_PER_REV + off;
    }

    /** The unwrapped ticks of the rest spot nearest to the arm (HOLD_REST_OFFSET_DEG from a HOLD): where "back to HOLD" moves go. */
    public double getNearestRestTicks() {
        return nearestRestTicks();
    }

    /** Degrees past the nearest rest spot (negative = short of it). The same as getAnglePastHoldDeg when HOLD_REST_OFFSET_DEG is 0. */
    public double getAnglePastRestDeg() {
        return (getUnwrappedTicks() - nearestRestTicks()) * 360.0 / TICKS_PER_REV;
    }

    /** The unwrapped ticks of the HOLD nearest to the arm (for planning a seek). */
    public double getNearestHoldTicks() {
        return nearestHoldTicks();
    }

    /** Degrees to the nearest rest spot (HOLD_REST_OFFSET_DEG from a HOLD): positive = still short of it (needs to go forward), negative = past it. NaN until calibrated. */
    public double getHoldErrorDeg() {
        if (!isCalibrated()) return Double.NaN;
        return (nearestRestTicks() - getUnwrappedTicks()) * 360.0 / TICKS_PER_REV;
    }

    /** Idle, stopped, and within HOLD_TOLERANCE_DEG of a HOLD. */
    public boolean atHold() {
        return state == State.HOLD && isCalibrated() && Math.abs(getHoldErrorDeg()) <= HOLD_TOLERANCE_DEG
                && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC;
    }

    /** Idle and not moving, wherever it came to rest: a salvo can start from here (it targets the next HOLD ahead of the nearest one). */
    public boolean isStopped() {
        return state == State.HOLD && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC;
    }

    /** Go to the nearest HOLD: forward only. Already within the tolerance: just stop. */
    public void hold() {
        gaveUp = false;
        if (!isCalibrated()) {
            stopHere();
            return;
        }
        double error = getHoldErrorDeg();
        if (error > HOLD_TOLERANCE_DEG) {
            beginForwardMove(State.RETURN, nearestRestTicks());
        } else if (error < -HOLD_TOLERANCE_DEG && HOLD_REST_OFFSET_DEG < 0.0 && getAnglePastHoldDeg() >= HOLD_REST_OFFSET_DEG && getAnglePastHoldDeg() <= HOLD_TOLERANCE_DEG) {
            stopHere();   // between the rest spot and the old HOLD (0, where the arm starts at INIT): never a forward lap from here, which would sweep the track (HOLD_REST_OFFSET_DEG, 2026-12-11)
        } else if (error < -HOLD_TOLERANCE_DEG) {
            beginForwardMove(State.RETURN, nearestRestTicks() + TICKS_PER_REV);
        } else {
            stopHere();
        }
    }

    /** Open-loop jog for bring-up and calibration; positive = forward. Not for match use. */
    public void jog(double power) {
        if (state != State.JOG) moveTimer.reset();
        gaveUp = false;
        state = State.JOG;
        jogPower = Math.max(-1.0, Math.min(1.0, power));
    }

    /** A salvo: forward to SALVO_DEG past the nearest HOLD (400 deg, so it rests about 40 deg past a HOLD). Ignored until calibrated, or while faulted. */
    public void startSalvo() {
        if (!isCalibrated()) {
            lastCommand = "salvo IGNORED: TICKS_PER_REV is not set";
            return;
        }
        if (state == State.STALLED) {
            lastCommand = "salvo IGNORED: the pusher is faulted (" + faultReason + "); clear it first";
            return;
        }
        double target = nearestHoldTicks() + SALVO_DEG * TICKS_PER_REV / 360.0;
        lastCommand = String.format("salvo from %s, %+.1f deg to nearest HOLD, now %.0f ticks, target %.0f ticks",
                state, getHoldErrorDeg(), getUnwrappedTicks(), target);
        salvoTargetTicks = target;
        beginForwardMove(State.SALVO, target);
    }

    /**
     * A salvo whose arm runs at APPROACH_BOOST_POWER until it would reach untilDegPastHold (past the HOLD the salvo starts from), then at SWEEP_POWER as usual (2026-12-09, user;
     * built, NOT run). For a load that cannot reach further back than that angle (an all-pollen load: four pollen's launch-ready angle). No boost when the arm is already within
     * 15 deg of it, or APPROACH_BOOST_POWER is not above SWEEP_POWER.
     */
    public void startSalvoFastApproach(double untilDegPastHold) {
        startSalvo();
        if (state != State.SALVO || !(APPROACH_BOOST_POWER > SWEEP_POWER)) return;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double end = salvoTargetTicks - (SALVO_DEG - untilDegPastHold) * ticksPerDeg;
        double startPast = (getUnwrappedTicks() - (salvoTargetTicks - SALVO_DEG * ticksPerDeg)) / ticksPerDeg;
        if (getUnwrappedTicks() > end - 15.0 * ticksPerDeg) {
            boostReport = String.format(java.util.Locale.US, "FAST APPROACH not used: the arm is %.0f deg past the HOLD, within 15 deg of %.0f", startPast, untilDegPastHold);
            return;
        }
        boostEndTicks = end;
        boostEndDeg = untilDegPastHold;
        boostStartNs = 0L;
        lastCommand += String.format(java.util.Locale.US, "; fast approach at %.2f to %.0f deg past HOLD (from %.0f)", APPROACH_BOOST_POWER, untilDegPastHold, startPast);
    }

    /**
     * The aim-wait approach (2026-12-09, user; built, NOT run): the arm runs forward from the HOLD it rests at to untilDegPastHold the way a fast-approach salvo
     * starts (APPROACH_BOOST_POWER, handed back to SWEEP_POWER by the pusher model, see boostThisLoop) and stops there, cut like a salvo's end. For a held
     * launch of an all-pollen load on a full track while the robot turns to its aim: {@link #continueApproachAsSalvo} makes the running move the salvo
     * without a stop; one that has stopped is followed by an ordinary salvo from where it rests. False (nothing done) unless the arm is idle at rest,
     * calibrated, not faulted, and more than 15 deg short of the angle.
     */
    public boolean startApproachOnly(double untilDegPastHold) {
        if (!isCalibrated() || state != State.HOLD || Math.abs(velocityRaw) >= STOP_SPEED_TICKS_PER_SEC) return false;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double hold = nearestHoldTicks();
        double target = hold + untilDegPastHold * ticksPerDeg;
        double fromDeg = (getUnwrappedTicks() - hold) / ticksPerDeg;
        if (getUnwrappedTicks() > target - 15.0 * ticksPerDeg) return false;
        beginForwardMove(State.SALVO, target);
        salvoTargetTicks = Double.NaN;   // not a launch sweep (isInLaunchSweep) until it becomes the salvo
        approachOnly = true;
        approachHoldTicks = hold;
        if (APPROACH_BOOST_POWER > SWEEP_POWER) {
            boostEndTicks = target;
            boostEndDeg = untilDegPastHold;
            boostStartNs = 0L;
        }
        lastCommand = String.format(java.util.Locale.US, "approach only from %.0f to %.0f deg past HOLD at %.2f (the aim wait)", fromDeg, untilDegPastHold, APPROACH_BOOST_POWER);
        return true;
    }

    /** True while an aim-wait approach is still moving (it has not stopped at its angle). */
    public boolean isApproachRunning() {
        return approachOnly && state == State.SALVO;
    }

    /**
     * Turns the running aim-wait approach into the salvo from the HOLD it started from, without stopping the arm: the target becomes that HOLD plus SALVO_DEG,
     * the boost (if still on) carries on to its hand-back. False when no approach is running (start a salvo the usual way then).
     */
    public boolean continueApproachAsSalvo() {
        if (!isApproachRunning() || jamBackoffActive) return false;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double target = approachHoldTicks + SALVO_DEG * ticksPerDeg;
        targetTicks = target;
        salvoTargetTicks = target;
        approachOnly = false;
        lastCommand = String.format(java.util.Locale.US, "salvo continues the aim-wait approach without a stop at %.0f deg past HOLD (%.0f deg/s), target %.0f ticks%s",
                (getUnwrappedTicks() - approachHoldTicks) / ticksPerDeg, getVelocityTicksPerSec() / ticksPerDeg, target, Double.isNaN(boostEndTicks) ? "" : "; fast approach still on");
        return true;
    }

    /** One line about the last fast approach (its hand-back, or why it was not used) since the last call, else null; returns it once. For the run log. */
    public String takeFastApproachReport() {
        String r = boostReport;
        boostReport = null;
        return r;
    }

    /** The arm's model speed, deg/s, at this power at the battery voltage (the unloaded fit of specs/pusher.md section 8, a little faster than the loaded arm: the safe side here). */
    private double modelSpeedDegS(double power) {
        return Math.max(0.0, (power * batteryVolts / 12.7 - PID_KS_FWD) / PID_KV);
    }

    /** Fast approach: true while the boost power should still be written this loop; false hands back for good (with a report). */
    private boolean boostThisLoop(double unwrapped, double ticksPerDeg, double speedDegPerSec) {
        if (Double.isNaN(boostEndTicks)) return false;
        long now = Clock.nanoTime();
        if (boostStartNs == 0L) boostStartNs = now;   // the boost's first write is this loop
        double sinceS = (now - boostStartNs) * 1e-9;
        double vTop = modelSpeedDegS(APPROACH_BOOST_POWER), vSweep = modelSpeedDegS(SWEEP_POWER);
        double vModel = vTop * (1.0 - Math.exp(-Math.max(0.0, sinceS - MODEL_DELAY_S) / MODEL_TAU_S));   // from rest at the first write
        double vNow = Math.max(vModel, speedDegPerSec);
        double h = APPROACH_LOOP_ALLOWANCE * lastLoopS + MODEL_DELAY_S;   // until the next loop's write takes effect
        double e = Math.exp(-h / MODEL_TAU_S);
        double vThen = vTop - (vTop - vNow) * e;
        double travel = vTop * h - (vTop - vNow) * MODEL_TAU_S * (1.0 - e) + Math.max(0.0, vThen - vSweep) * MODEL_TAU_S;
        double leftDeg = (boostEndTicks - unwrapped) / ticksPerDeg;
        if (travel < leftDeg) return true;
        boostReport = String.format(java.util.Locale.US, "FAST APPROACH handed back to %.2f after %.2f s, %.0f deg short of %.0f deg past HOLD (arm %.0f deg/s, model %.0f; predicted %.0f deg more; loop %.0f ms, %.1f V)",
                SWEEP_POWER, sinceS, leftDeg, boostEndDeg, speedDegPerSec, vModel, travel, lastLoopS * 1000.0, batteryVolts);
        boostEndTicks = Double.NaN;
        return false;
    }

    /** Reverse about REJECT_DEG to reject an element, finishing on the nearest HOLD behind. Ignored until calibrated, or while faulted. */
    public void startReject() {
        if (!isCalibrated()) {
            lastCommand = "reject IGNORED: TICKS_PER_REV is not set";
            return;
        }
        if (state == State.STALLED) {
            lastCommand = "reject IGNORED: the pusher is faulted (" + faultReason + "); clear it first";
            return;
        }
        targetTicks = Math.round((getUnwrappedTicks() - REJECT_DEG * TICKS_PER_REV / 360.0 - restOffsetTicks()) / TICKS_PER_REV) * TICKS_PER_REV + restOffsetTicks();   // on the rest spot (HOLD_REST_OFFSET_DEG)
        lastCommand = String.format("reject from %s, %+.1f deg to nearest HOLD, now %.0f ticks, target %.0f ticks",
                state, getHoldErrorDeg(), getUnwrappedTicks(), targetTicks);
        gaveUp = false;
        pidMode = false;
        state = State.REJECT;
        pendingSettle = false;
        moveStartTicks = getUnwrappedTicks();
        moveTimer.reset();
        resetProgress();
        resetJam();
    }

    /**
     * Go to a given position (unwrapped ticks, from {@link #getNearestHoldTicks} plus an offset), forward or in reverse, at the
     * given power, stopping STOP_EARLY_DEG short like the other moves. For the pusher check, which parks the arm in front of CS4.
     * Ignored until calibrated, or while faulted.
     */
    public void startSeek(double target, double power) {
        if (!isCalibrated() || state == State.STALLED) return;
        double diff = target - getUnwrappedTicks();
        if (Math.abs(diff) < 1.0) {
            stopHere();
            return;
        }
        lockSeek = false;   // startLock and startLockNearest set it after this returns
        pidMode = false;
        seekDir = diff > 0 ? 1.0 : -1.0;
        seekPower = power;
        targetTicks = target;
        lastCommand = String.format("seek to %+.1f deg from the nearest HOLD at %.2f power, now %.0f ticks, target %.0f ticks",
                (target - nearestHoldTicks()) * 360.0 / TICKS_PER_REV, power, getUnwrappedTicks(), target);
        gaveUp = false;
        state = State.SEEK;
        pendingSettle = false;
        moveStartTicks = getUnwrappedTicks();
        moveTimer.reset();
        resetProgress();
        resetJam();
    }

    /**
     * Position control (PID_*): go to a given position (unwrapped ticks, from {@link #getNearestHoldTicks} plus an offset), forward or in reverse, along a motion profile with feed-forward and PID,
     * and stop there (the active hold latches where it arrives). Ignored until calibrated, or while faulted. The state is SEEK while it runs ({@link #isPositionMoveActive}); HOLD at its end.
     * The results of the last one: {@link #getPidLastFinalErrDeg}, {@link #getPidLastOvershootDeg}, {@link #getPidLastSeconds}.
     */
    public void startPositionMove(double target) {
        startPositionMove(target, PID_MAX_SPEED_DEG_S, PID_MAX_ACCEL_DEG_S2, PID_MAX_POWER, PID_TOL_DEG, PID_DONE_SPEED_DEG_S);
    }

    /**
     * The same move with its own profile (2026-12-05, the mixed salvo: its moves are limited by the acceleration, 400 deg/s2, and the arm drew only 0.3 to 0.5 A): top speed, acceleration, the power cap, and what counts as arrived
     * (within tolDeg and slower than doneSpeedDegS, so a move whose end point does not matter does not wait to settle). The next plain startPositionMove(target) goes back to the PID_* values.
     */
    public void startPositionMove(double target, double maxSpeedDegS, double maxAccelDegS2, double maxPower, double tolDeg, double doneSpeedDegS) {
        if (!isCalibrated() || state == State.STALLED) return;
        moveMaxSpeedDegS = maxSpeedDegS;
        moveMaxAccelDegS2 = maxAccelDegS2;
        movePowerCap = maxPower;
        moveTolDeg = tolDeg;
        moveDoneSpeedDegS = doneSpeedDegS;
        double diff = target - getUnwrappedTicks();
        if (Math.abs(diff) < 0.5) {
            stopHere();
            return;
        }
        lockSeek = false;
        seekDir = diff > 0 ? 1.0 : -1.0;
        seekPower = PID_MAX_POWER;
        targetTicks = target;
        lastCommand = String.format(java.util.Locale.US, "PID move to %+.1f deg from the nearest HOLD, now %.0f ticks, target %.0f ticks",
                (target - nearestHoldTicks()) * 360.0 / TICKS_PER_REV, getUnwrappedTicks(), target);
        gaveUp = false;
        state = State.SEEK;
        pendingSettle = false;
        moveStartTicks = getUnwrappedTicks();
        moveTimer.reset();
        resetProgress();
        resetJam();
        endHoldEpisode();
        pidMode = true;
        pidPos = getUnwrappedTicks();
        double vMax = moveMaxSpeedDegS * TICKS_PER_REV / 360.0;
        pidVel = Math.max(-vMax, Math.min(vMax, getVelocityTicksPerSec()));
        pidIntegral = 0.0;
        pidStartTicks = getUnwrappedTicks();
        pidPeakOvershootDeg = 0.0;
        pidArrived = false;
        pidInTol = false;
        pidInClose = false;
        pidLastNs = Clock.nanoTime();
        pidPrevTicks = getUnwrappedTicks();
        pidVelMeasTicks = getVelocityTicksPerSec();
        pidBoost = 0.0;
    }

    /** True while a position move (startPositionMove) is running. */
    public boolean isPositionMoveActive() {
        return state == State.SEEK && pidMode;
    }

    /** The battery voltage for the feed-forward's scaling (the owner reads it now and then); 12 until given. */
    public void setBatteryVolts(double volts) {
        if (volts > 5.0 && volts < 16.0) batteryVolts = volts;
    }

    /** The last position move's error at its end (degrees, + = the arm is short of the target in the move's direction), its largest overshoot past the target (degrees, 0 = none), and its length in seconds. NaN before the first. */
    public double getPidLastFinalErrDeg() {
        return pidLastFinalErrDeg;
    }

    public double getPidLastOvershootDeg() {
        return pidLastOvershootDeg;
    }

    public double getPidLastSeconds() {
        return pidLastSeconds;
    }

    /** True when the last position move ended on PID_SETTLE_TIMEOUT_S (it never held the tolerance and never stayed close) rather than by settling or ending close. */
    public boolean getPidLastTimedOut() {
        return pidLastTimedOut;
    }

    /** True when the last position move ended CLOSE (PID_CLOSE_TOL_DEG for PID_CLOSE_SEC) without holding its tolerance. */
    public boolean getPidLastEndedClose() {
        return pidLastEndedClose;
    }

    /** The profile's position in degrees past the nearest-HOLD zero (unwrapped), while a position move runs (for the log); NaN otherwise. */
    public double getPidProfileDeg() {
        return pidMode ? pidPos * 360.0 / TICKS_PER_REV : Double.NaN;
    }

    /** The profile's speed in degrees per second while a position move runs (for the log); NaN otherwise. */
    public double getPidProfileSpeedDegS() {
        return isPositionMoveActive() ? pidVel * 360.0 / TICKS_PER_REV : Double.NaN;
    }

    /** The profile's position less the arm's, in degrees (+ = the arm is behind the plan), as of the last loop of a position move; NaN when no move runs. */
    public double getPidTrackingErrDeg() {
        return isPositionMoveActive() ? pidLastErrDeg : Double.NaN;
    }

    /** The feed-forward part of the last loop's power in a position move (kS, kV x profile speed, kA x profile acceleration, scaled by the battery); NaN when no move runs. Power above it is the PID's answer to a load. */
    public double getPidFeedForward() {
        return isPositionMoveActive() ? pidLastFf : Double.NaN;
    }

    /** The power the last loop gave the motor (any state). */
    public double getAppliedPower() {
        return lastPower;
    }

    /** Moves the arm from HOLD to the 90 deg LOCK position (LOCK_DEG forward of the nearest HOLD). NO CALLERS since 2026-12-07 (kept in the code). Ignored until calibrated, or while faulted. */
    public void startLock() {
        startLock(LOCK_DEG);
    }

    /** The same to a given angle forward of the nearest HOLD (the launch-ready lock goes to LAUNCH_READY_DEG, 141: asked for by the autos only since 2026-11-21, from where a salvo turns 259 deg). */
    public void startLock(double deg) {
        if (!isCalibrated() || state == State.STALLED) {
            lastCommand = "lock IGNORED: " + (isCalibrated() ? "the pusher is faulted" : "TICKS_PER_REV is not set");
            return;
        }
        lockTargetDeg = deg;
        lockOverTolDeg = LOCK_TOLERANCE_DEG;
        startSeek(nearestHoldTicks() + deg * TICKS_PER_REV / 360.0, LOCK_POWER);
        lockSeek = state == State.SEEK;
        lastCommand = "LOCK: " + lastCommand;
    }

    /**
     * The launch-ready lock from WHEREVER the arm is (the autos only since 2026-11-21; the TeleOp does not ask for it) (2026-11-19, user: the arm position and a move in progress must not keep it from happening, and the seek ONLY MOVES FORWARD): a seek to the next
     * position {@code deg} past a HOLD that is ahead of the arm (an arm already within LOCK_TOLERANCE_DEG past it stays where it is). From the arm's rest after a salvo, 40 to 60 deg past HOLD, that is forward about 100 deg.
     * From beyond the launch-ready angle (171 to 336 deg past a HOLD, for example the pusher check's park at 326) the next one is 150 to 330 deg forward, through the launch zone: an element in the way would be
     * pushed out. It replaces any move in progress; the caller has already decided that nothing (a salvo, a jam) forbids it. Ignored until calibrated, or while faulted.
     */
    /** The forward travel (degrees) the lock to {@code deg} would make from here, 0 when it would stay; the same arithmetic as {@link #startLockNearest}. */
    public double lockTravelDeg(double deg) {
        if (!isCalibrated()) return 0.0;
        double rev = TICKS_PER_REV;
        double off = deg * rev / 360.0;
        double pos = getUnwrappedTicks();
        double sincePast = ((pos - off) % rev + rev) % rev;
        double err = sincePast > rev / 2.0 ? sincePast - rev : sincePast;
        double errDeg = err * 360.0 / rev;
        if (errDeg >= -LOCK_TOLERANCE_DEG && errDeg <= LOCK_STAY_AHEAD_DEG) return 0.0;
        double aim = off - LOCK_OVERSHOOT_DEG * rev / 360.0;
        double target = Math.ceil((pos - aim) / rev) * rev + aim;
        return (target - pos) * 360.0 / rev;
    }

    /** True when a forward move of {@code travelDeg} from here would carry the arm past {@code markDeg} (degrees past a HOLD, taken on every turn). */
    public boolean forwardMovePassesDeg(double travelDeg, double markDeg) {
        if (!isCalibrated() || travelDeg <= 0.0) return false;
        double rev = TICKS_PER_REV;
        double fromDeg = (getUnwrappedTicks() - nearestHoldTicks()) * 360.0 / rev;   // signed, around the nearest HOLD
        double toDeg = fromDeg + travelDeg;
        double k = Math.ceil((fromDeg - markDeg) / 360.0);   // the first mark at or after the start
        return markDeg + 360.0 * k <= toDeg && markDeg + 360.0 * k > fromDeg;
    }

    public void startLockNearest(double deg) {
        if (!isCalibrated() || state == State.STALLED) {
            lastCommand = "lock IGNORED: " + (isCalibrated() ? "the pusher is faulted" : "TICKS_PER_REV is not set");
            return;
        }
        lockTargetDeg = deg;
        lockOverTolDeg = LOCK_STAY_AHEAD_DEG;
        double rev = TICKS_PER_REV;
        double off = deg * rev / 360.0;
        double pos = getUnwrappedTicks();
        double sincePast = ((pos - off) % rev + rev) % rev;            // ticks past the nearest launch-ready angle behind the arm, 0 to one turn
        double err = sincePast > rev / 2.0 ? sincePast - rev : sincePast;   // signed, -180 to 180 deg worth of ticks: positive = past the angle
        double errDeg = err * 360.0 / rev;
        double target;
        if (errDeg >= -LOCK_TOLERANCE_DEG && errDeg <= LOCK_STAY_AHEAD_DEG) {
            target = pos;   // already there (within the tolerance short of it or the stay window past it): stay, never a lap
        } else {
            double aim = off - LOCK_OVERSHOOT_DEG * rev / 360.0;   // the seek stops about LOCK_OVERSHOOT_DEG past what it is aimed at
            target = Math.ceil((pos - aim) / rev) * rev + aim;
        }
        startSeek(target, LOCK_POWER);
        lockSeek = state == State.SEEK;
        lastCommand = String.format(java.util.Locale.US, "LOCK (forward only, %.0f deg to go, arm %+.1f from the launch-ready angle): %s", (target - pos) * 360.0 / rev, errDeg, lastCommand);
    }

    /** Moves the arm back from the LOCK position to the nearest HOLD (a reverse of LOCK_DEG; never forward, which would sweep the pollen into the flywheel). */
    public void startUnlock() {
        if (!isCalibrated() || state == State.STALLED) {
            lastCommand = "unlock IGNORED: " + (isCalibrated() ? "the pusher is faulted" : "TICKS_PER_REV is not set");
            return;
        }
        double target = nearestRestTicks();   // the rest spot (HOLD_REST_OFFSET_DEG)
        if (target > getUnwrappedTicks()) {   // already behind that HOLD: nothing to reverse
            stopHere();
            lastCommand = "UNLOCK: already at or behind HOLD";
            return;
        }
        startSeek(target, LOCK_POWER);
        lastCommand = "UNLOCK: " + lastCommand;
    }

    /** The degrees past the nearest HOLD (negative = before it), for the lock check and the log. */
    public double getAnglePastHoldDeg() {
        return (getUnwrappedTicks() - nearestHoldTicks()) * 360.0 / TICKS_PER_REV;
    }

    /** Idle, stopped, and within LOCK_TOLERANCE_DEG of the LOCK position. */
    public boolean isLocked() {
        return state == State.HOLD && isCalibrated() && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC
                && (getAnglePastHoldDeg() - lockTargetDeg) >= -LOCK_TOLERANCE_DEG && (getAnglePastHoldDeg() - lockTargetDeg) <= lockOverTolDeg;
    }

    /** Ends a jog where it is: the state goes back to HOLD (so {@link #isStopped} can be true) without moving to a HOLD. */
    public void stopInPlace() {
        if (state == State.JOG) stopHere();
    }

    /** Stops a salvo, return, reject or seek where it is and releases the motor (state HOLD), for a new command that replaces it, e.g. to work a jam out the other way. */
    public void cancelMove() {
        if (state == State.SALVO || state == State.RETURN || state == State.REJECT || state == State.SEEK) {
            pendingSettle = false;
            stopHere();
        }
    }

    /**
     * The opmode is ending: stops whatever the arm is doing where it is and takes the power off the motor, the active hold's too (state HOLD; a fault stays a fault, its motor is already off).
     * Written to the hub here: no update() is expected after it.
     */
    public void stopNow() {
        if (state == State.STALLED) return;
        pendingSettle = false;
        stopHere();
    }

    /** Stops a seek where it is (the arm stays put). Other moves are left alone. */
    public void abortSeek() {
        if (state == State.SEEK) stopHere();
    }

    /** False stops the small forward nudge to HOLD (the pusher check parks the arm short of HOLD on purpose). */
    public void setAutoCorrect(boolean on) {
        autoCorrect = on;
    }

    /**
     * Redefines the zero. The arm was at {@code unwrappedTicksThen} (by the old zero) when it was truly {@code trueAngleDeg}
     * ahead of HOLD; afterwards it reads that angle. The revolution count is kept (the smallest correction).
     * The new zero is saved for the next opmode, like {@link #markHoldHere}.
     */
    public void resyncAngle(double unwrappedTicksThen, double trueAngleDeg) {
        double desired = trueAngleDeg * TICKS_PER_REV / 360.0;
        double delta = desired - unwrappedTicksThen;
        delta -= TICKS_PER_REV * Math.round(delta / TICKS_PER_REV);
        homeRaw -= (int) Math.round(ENCODER_SIGN * delta);
        savedHomeRaw = homeRaw;
        savedReferenceValid = true;
    }

    public void clearStall() {
        stalling = false;
        faultReason = "";
        stopHere();
    }

    private void beginForwardMove(State moveState, double target) {
        boostEndTicks = Double.NaN;
        approachOnly = false;
        gaveUp = false;
        pidMode = false;
        targetTicks = target;
        state = moveState;
        pendingSettle = false;
        moveStartTicks = getUnwrappedTicks();
        moveTimer.reset();
        resetProgress();
        resetJam();
    }

    /** Remember how the move that is ending ended (shown on screen so a move that does nothing can be explained). */
    private void recordFinish(double remainingDeg, double speedDegPerSec, double direction) {
        if (jamRetriesUsed > 0 && !jamBackoffActive) {
            jamResolvedNotice = true;
            jamReport = String.format(java.util.Locale.US, "PUSHER JAM RESOLVED: the %s finished after %d back-off(s), %.2f s in all", state, jamRetriesUsed, moveTimer.seconds());
        }
        lastResult = String.format("%s cut off by threshold after %.2f s: travelled %.0f deg, %.1f deg left to target at the cut, speed %.0f deg/s",
                state, moveTimer.seconds(), Math.abs(getUnwrappedTicks() - moveStartTicks) * 360.0 / TICKS_PER_REV, remainingDeg, speedDegPerSec);
        cutUnwrapped = getUnwrappedTicks();
        cutSpeedDegPerSec = speedDegPerSec;
        cutRemainingDeg = remainingDeg;
        cutDirection = direction;
        pendingSettle = true;
    }

    /** Once the arm has stopped after a cut: how far it coasted, and where it came to rest relative to the target. */
    private void recordSettle() {
        pendingSettle = false;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double coastDeg = cutDirection * (getUnwrappedTicks() - cutUnwrapped) / ticksPerDeg;
        double pastTargetDeg = cutDirection * (getUnwrappedTicks() - targetTicks) / ticksPerDeg;
        lastSettle = String.format("cut with %.1f deg left at %.0f deg/s; travelled %.1f deg more after the cut; rest %+.1f deg past the target (- = short)%s",
                cutRemainingDeg, cutSpeedDegPerSec, coastDeg, pastTargetDeg,
                cutSpeedDegPerSec > 50.0 ? String.format("; COAST_LOOKAHEAD_S %.3f -> about %.3f", COAST_LOOKAHEAD_S, COAST_LOOKAHEAD_S + pastTargetDeg / cutSpeedDegPerSec) : "");
    }

    private void stopHere() {
        boostEndTicks = Double.NaN;
        approachOnly = false;
        pidMode = false;
        jamBackoffActive = false;
        jamStalling = false;
        state = State.HOLD;
        setMotorPower(0.0);
        restTimer.reset();
        resetProgress();
        endHoldEpisode();   // a new rest: the hold latches again where the arm settles
    }

    /** The active hold's push on the motor as of the last update (0 when it is not correcting), for the log. */
    public double getHoldPower() {
        return holdPowerNow;
    }

    /** One line about the last stretch the active hold was latched, when it had to correct or gave up (else null); returns it once. For the run log. */
    public String takeHoldReport() {
        String r = holdReport;
        holdReport = null;
        return r;
    }

    private void endHoldEpisode() {
        if (holdLatched) {
            if (holdActive) holdActiveSec += holdActiveClock.seconds();
            if (holdPeakErrDeg > HOLD_DEADBAND_DEG + 2.0) {
                holdReport = String.format(java.util.Locale.US, "PUSHER HOLD SERVO held the arm for %.1f s: peak drift %.1f deg, corrected for %.2f s, peak power %.2f",
                        holdEpisodeClock.seconds(), holdPeakErrDeg, holdActiveSec, holdPeakPower);
            }
        }
        holdLatched = false;
        pidHolding = false;
        holdGaveUp = false;
        holdActive = false;
        holdSaturated = false;
        holdPowerNow = 0.0;
        holdPeakErrDeg = 0.0;
        holdPeakPower = 0.0;
        holdActiveSec = 0.0;
    }

    /** The active hold's power for this loop (see HOLD_SERVO_ENABLED); 0 until the arm has been still long enough to latch. */
    private double holdServoPower(double unwrapped, double ticksPerDeg) {
        if (!HOLD_SERVO_ENABLED || !isCalibrated() || gaveUp || holdGaveUp) {
            holdPowerNow = 0.0;
            return 0.0;
        }
        if (!holdLatched) {
            if (restTimer.seconds() >= HOLD_LATCH_SEC && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC) {
                holdLatched = true;
                holdLatchTicks = unwrapped;
                holdEpisodeClock.reset();
                holdPeakErrDeg = 0.0;
                holdPeakPower = 0.0;
                holdActiveSec = 0.0;
                holdActive = false;
                holdSaturated = false;
            }
            holdPowerNow = 0.0;
            return 0.0;
        }
        double errDeg = (holdLatchTicks - unwrapped) / ticksPerDeg;   // positive: the arm has gone back from where it rested, so push it forward
        holdPeakErrDeg = Math.max(holdPeakErrDeg, Math.abs(errDeg));
        double power = 0.0;
        if (Math.abs(errDeg) > (pidHolding ? PID_HOLD_DEADBAND_DEG : HOLD_DEADBAND_DEG)) {
            double mag = Math.min(HOLD_MAX_POWER, Math.max(HOLD_MIN_POWER, (pidHolding ? PID_HOLD_KP : HOLD_KP_POWER_PER_DEG) * Math.abs(errDeg)));
            power = Math.signum(errDeg) * Math.round(mag * 100.0) / 100.0;
        }
        if (power != 0.0) {
            if (!holdActive) {
                holdActive = true;
                holdActiveClock.reset();
            }
            holdPeakPower = Math.max(holdPeakPower, Math.abs(power));
            if (Math.abs(power) >= HOLD_MAX_POWER - 1e-9) {
                if (!holdSaturated) {
                    holdSaturated = true;
                    holdSaturatedClock.reset();
                } else if (holdSaturatedClock.seconds() > HOLD_GIVE_UP_SEC) {
                    // it cannot be held: release it until the next move, and say so
                    holdActiveSec += holdActiveClock.seconds();
                    holdReport = String.format(java.util.Locale.US, "PUSHER HOLD SERVO GAVE UP after %.1f s: peak drift %.1f deg, the maximum power %.2f was needed for %.1f s without holding; released until the next move",
                            holdEpisodeClock.seconds(), holdPeakErrDeg, HOLD_MAX_POWER, HOLD_GIVE_UP_SEC);
                    holdGaveUp = true;
                    holdActive = false;
                    holdLatched = false;
                    holdPowerNow = 0.0;
                    return 0.0;
                }
            } else {
                holdSaturated = false;
            }
        } else if (holdActive) {
            holdActive = false;
            holdActiveSec += holdActiveClock.seconds();
            holdSaturated = false;
        }
        holdPowerNow = power;
        return power;
    }

    private void resetProgress() {
        progressBest = Double.NEGATIVE_INFINITY;
        progressTimer.reset();
    }

    /** metricDeg must INCREASE as the move succeeds. Faults if it stops gaining. */
    private void monitorProgress(double metricDeg) {
        if (!FAULTS_ENABLED) {
            if (moveTimer.seconds() > Math.max(MOVE_TIMEOUT_S, moveTimeoutFloorS)) {
                lastResult = String.format("%s gave up after %.2f s without finishing (no fault: faults are off): travelled %.0f deg", state, moveTimer.seconds(),
                        Math.abs(getUnwrappedTicks() - moveStartTicks) * 360.0 / TICKS_PER_REV);
                pendingSettle = false;
                gaveUp = true;
                stopHere();
            }
            return;
        }
        if (metricDeg > progressBest + PROGRESS_MIN_GAIN_DEG) {
            progressBest = metricDeg;
            progressTimer.reset();
        } else if (progressTimer.seconds() > PROGRESS_TIMEOUT_S) {
            fault("not converging: check ENCODER_SIGN and pusherDirection, or a jam");
        }
    }

    private void fault(String reason) {
        lastResult = String.format("%s FAULT after %.2f s: %s (travelled %.0f deg)", state, moveTimer.seconds(), reason,
                Math.abs(getUnwrappedTicks() - moveStartTicks) * 360.0 / TICKS_PER_REV);
        faultReason = reason;
        state = State.STALLED;
        setMotorPower(0.0);
    }

    /** Call once per loop. Reads the hub once, up front; everything below works from that snapshot. */
    public void update() {
        long nowNs = Clock.nanoTime();
        if (lastUpdateNs != 0L) lastLoopS = Math.min(0.2, Math.max(0.005, (nowNs - lastUpdateNs) * 1e-9));
        lastUpdateNs = nowNs;
        readSensors();
        double unwrapped = getUnwrappedTicks();
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        boolean moving = state == State.SALVO || state == State.RETURN || state == State.REJECT || state == State.SEEK;

        if (moving && !isCalibrated()) {
            stopHere();
            moving = false;
        }

        switch (state) {
            case HOLD:
                setMotorPower(holdServoPower(unwrapped, ticksPerDeg));
                if (pendingSettle && isCalibrated() && restTimer.seconds() > 0.25
                        && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC) {
                    recordSettle();
                }
                if (autoCorrect && !gaveUp && isCalibrated() && AUTO_CORRECT_MAX_DEG > 0.0 && restTimer.seconds() > 0.3
                        && Math.abs(velocityRaw) < STOP_SPEED_TICKS_PER_SEC) {
                    double error = getHoldErrorDeg();
                    if (error > HOLD_TOLERANCE_DEG && error <= AUTO_CORRECT_MAX_DEG) hold();
                }
                break;
            case SALVO:
            case RETURN: {
                double remainingDeg = (targetTicks - unwrapped) / ticksPerDeg;
                double speedDegPerSec = Math.max(0.0, getVelocityTicksPerSec()) / ticksPerDeg;
                // an aim-wait approach must come to rest AT its angle (past it the stack is carried forward, CS1 empties): it cuts early by the model's time constant times the speed (the robot's salvo ends: 7 to 10 deg of coast at 335 to 354 deg/s, 2026-12-09)
                double coastDeg = approachOnly ? speedDegPerSec * MODEL_TAU_S : speedDegPerSec * COAST_LOOKAHEAD_S;
                if (remainingDeg <= STOP_EARLY_DEG + coastDeg) {
                    recordFinish(remainingDeg, speedDegPerSec, 1.0);
                    stopHere();
                } else if (boostThisLoop(unwrapped, ticksPerDeg, speedDegPerSec)) {
                    setMotorPower(APPROACH_BOOST_POWER);
                    monitorProgress(unwrapped / ticksPerDeg);
                } else {
                    setMotorPower(APPROACH_DEG > 0.0 && remainingDeg <= APPROACH_DEG ? APPROACH_POWER : SWEEP_POWER);
                    monitorProgress(unwrapped / ticksPerDeg);
                }
                break;
            }
            case REJECT: {
                double remainingDeg = (unwrapped - targetTicks) / ticksPerDeg;
                double speedDegPerSec = Math.max(0.0, -getVelocityTicksPerSec()) / ticksPerDeg;
                if (remainingDeg <= STOP_EARLY_DEG + speedDegPerSec * COAST_LOOKAHEAD_S) {
                    recordFinish(remainingDeg, speedDegPerSec, -1.0);
                    stopHere();
                } else {
                    setMotorPower(-(APPROACH_DEG > 0.0 && remainingDeg <= APPROACH_DEG ? APPROACH_POWER : REJECT_POWER));
                    monitorProgress(-unwrapped / ticksPerDeg);
                }
                break;
            }
            case SEEK: {
                if (pidMode) {
                    runPositionControl(unwrapped, ticksPerDeg);
                    break;
                }
                double remainingDeg = seekDir * (targetTicks - unwrapped) / ticksPerDeg;
                double speedDegPerSec = Math.max(0.0, seekDir * getVelocityTicksPerSec()) / ticksPerDeg;
                if (remainingDeg <= STOP_EARLY_DEG + speedDegPerSec * COAST_LOOKAHEAD_S) {
                    if (jamBackoffActive) {
                        resumeAfterJam();
                    } else {
                        recordFinish(remainingDeg, speedDegPerSec, seekDir);
                        stopHere();
                    }
                } else {
                    setMotorPower(seekDir * seekPower);
                    monitorProgress(seekDir * unwrapped / ticksPerDeg);
                }
                break;
            }
            case JOG:
                setMotorPower(jogPower);
                break;
            case STALLED:
                setMotorPower(0.0);
                break;
        }

        detectStall();
        detectJam();
    }

    /** One loop of a position move: the trapezoid profile, the feed-forward and the PID (see PID_*). */
    private void runPositionControl(double unwrapped, double ticksPerDeg) {
        long now = Clock.nanoTime();
        double dt = Math.min(0.1, Math.max(0.001, (now - pidLastNs) * 1e-9));
        pidLastNs = now;
        double vMax = moveMaxSpeedDegS * ticksPerDeg;
        double aMax = Math.max(1.0, moveMaxAccelDegS2 * ticksPerDeg);

        // the profile: speed up to vMax, slow down so as to stop on the target
        double rem = targetTicks - pidPos;
        double dir = rem >= 0.0 ? 1.0 : -1.0;
        double stepA = aMax * dt;   // the speed that can still be stopped on the target at aMax with this loop's step (a plain sqrt(2 a d) overshoots in a loop of 40 ms)
        double vWant = dir * Math.min(vMax, 0.5 * (-stepA + Math.sqrt(stepA * stepA + 8.0 * aMax * Math.abs(rem))));
        double dv = vWant - pidVel;
        double accel;
        if (Math.abs(dv) <= aMax * dt) {
            accel = dv / dt;
            pidVel = vWant;
        } else {
            accel = Math.signum(dv) * aMax;
            pidVel += accel * dt;
        }
        pidPos += pidVel * dt;
        if ((targetTicks - pidPos) * dir < 0.0 || Math.abs(targetTicks - pidPos) < 1e-6) {   // never step across the target
            pidPos = targetTicks;
            pidVel = 0.0;
            accel = 0.0;
        }
        boolean arrived = pidPos == targetTicks;
        if (arrived && !pidArrived) pidArrivedClock.reset();
        pidArrived = arrived;

        double errDeg = (pidPos - unwrapped) / ticksPerDeg;                // tracking error
        double finalErrDeg = (targetTicks - unwrapped) / ticksPerDeg;      // to the target
        if (PID_USE_HUB_VELOCITY) {
            pidVelMeasTicks = getVelocityTicksPerSec();
        } else {
            double diffVel = (unwrapped - pidPrevTicks) / dt;
            pidVelMeasTicks = PID_VELOCITY_FILTER * diffVel + (1.0 - PID_VELOCITY_FILTER) * pidVelMeasTicks;
        }
        pidPrevTicks = unwrapped;
        double velDegS = pidVelMeasTicks / ticksPerDeg;
        double profVelDeg = pidVel / ticksPerDeg;
        double accDeg = accel / ticksPerDeg;
        double moveDir = Math.signum(targetTicks - pidStartTicks);
        pidPeakOvershootDeg = Math.max(pidPeakOvershootDeg, moveDir * (unwrapped - targetTicks) / ticksPerDeg);

        double scale = Math.min(1.6, PID_REFERENCE_VOLTS / Math.max(6.0, batteryVolts));
        double dirFF = Math.abs(profVelDeg) > 1.0 ? Math.signum(profVelDeg) : (Math.abs(finalErrDeg) > 0.5 * PID_TOL_DEG ? Math.signum(finalErrDeg) : 0.0);
        double ff = (dirFF * (dirFF > 0.0 ? PID_KS_FWD : PID_KS_REV) + PID_KV * profVelDeg + PID_KA * accDeg) * scale;
        pidLastFf = ff;
        pidLastErrDeg = errDeg;

        if (Math.abs(finalErrDeg) <= PID_I_ZONE_DEG && PID_KI > 0.0) {
            pidIntegral += errDeg * dt;
            double cap = PID_I_MAX_POWER / PID_KI;
            pidIntegral = Math.max(-cap, Math.min(cap, pidIntegral));
        } else {
            pidIntegral = 0.0;
        }
        double fb = PID_KP * errDeg + PID_KI * pidIntegral + PID_KD * (profVelDeg - velDegS);
        if (moveDir * errDeg < 0.0) fb *= PID_AHEAD_BOOST;
        boolean wantsMotion = Math.abs(finalErrDeg) > PID_TOL_DEG && (Math.abs(profVelDeg) > 1.0 || arrived);
        boolean stuck = wantsMotion && Math.abs(velDegS) < PID_STUCK_SPEED_DEG_S && Math.abs(errDeg) > PID_STUCK_MIN_ERR_DEG;
        pidBoost = stuck ? Math.min(PID_BOOST_MAX, pidBoost + PID_BOOST_PER_S * dt) : Math.max(0.0, pidBoost - 2.0 * PID_BOOST_PER_S * dt);
        double power = Math.max(-movePowerCap, Math.min(movePowerCap, ff + fb + Math.signum(errDeg) * pidBoost));

        boolean inTol = arrived && Math.abs(finalErrDeg) <= moveTolDeg && Math.abs(velDegS) <= moveDoneSpeedDegS;
        if (inTol && !pidInTol) pidTolClock.reset();
        pidInTol = inTol;
        boolean settled = inTol && pidTolClock.seconds() >= PID_SETTLE_SEC;
        double closeTolDeg = Math.max(moveTolDeg, PID_CLOSE_TOL_DEG);
        boolean inClose = arrived && PID_CLOSE_SEC > 0.0 && Math.abs(finalErrDeg) <= closeTolDeg;   // near the target, at any speed (see PID_CLOSE_TOL_DEG)
        if (inClose && !pidInClose) pidCloseClock.reset();
        pidInClose = inClose;
        boolean close = inClose && pidCloseClock.seconds() >= PID_CLOSE_SEC;
        boolean timedOut = arrived && pidArrivedClock.seconds() >= PID_SETTLE_TIMEOUT_S;
        if (settled || close || timedOut) {
            pidLastFinalErrDeg = moveDir * finalErrDeg;
            pidLastOvershootDeg = pidPeakOvershootDeg;
            pidLastSeconds = moveTimer.seconds();
            pidLastTimedOut = !settled && !close;
            pidLastEndedClose = !settled && close;
            lastResult = String.format(java.util.Locale.US, "PID move %s after %.2f s: %.1f deg to go (+ = short), peak overshoot %.1f deg, travelled %.0f deg",
                    settled ? "settled" : close ? String.format(java.util.Locale.US, "ended CLOSE (within %.1f deg for %.2f s, the tolerance not held)", closeTolDeg, PID_CLOSE_SEC) : "TIMED OUT (never held the tolerance)",
                    pidLastSeconds, pidLastFinalErrDeg, pidLastOvershootDeg, Math.abs(unwrapped - moveStartTicks) / ticksPerDeg);
            lastSettle = lastResult;
            double endTarget = targetTicks;
            stopHere();
            if (PID_HOLD_AFTER && HOLD_SERVO_ENABLED && Math.abs(endTarget - unwrapped) < 5.0 * ticksPerDeg) {
                holdLatched = true;   // at once, at the target
                holdLatchTicks = endTarget;
                holdEpisodeClock.reset();
                pidHolding = true;
            }
            return;
        }
        setMotorPower(Math.round(power * 200.0) / 200.0);
        monitorProgress(seekDir * unwrapped / ticksPerDeg);
    }

    private void resetJam() {
        jamRetriesUsed = 0;
        jamBackoffActive = false;
        jamStalling = false;
        jamUnresolved = false;
        jamResumeClock.reset();
    }

    /**
     * True when the arm is on a forward move that the jam resolution handles: a salvo, a return, or the LOCK seek. Other forward seeks (the pusher check's park and its 420 deg
     * sweep) are left alone: the lock's back-off to 45 deg behind a HOLD would reverse a sweep up to about 245 deg back across CS4, and the check would take that reverse pass for its
     * forward crossing and correct the zero by the sensor's delay. A jammed sweep gives up on the move timeout as before, and the check reports it.
     */
    private boolean forwardMove() {
        return state == State.SALVO || state == State.RETURN || (state == State.SEEK && seekDir > 0.0 && lockSeek);
    }

    private void detectJam() {
        if (!JAM_RESOLVE_ENABLED || FAULTS_ENABLED || jamBackoffActive || !forwardMove() || !isCalibrated()) {
            jamStalling = false;
            return;
        }
        boolean blocked = moveTimer.seconds() > JAM_GRACE_S && jamResumeClock.seconds() > JAM_RESUME_GRACE_S
                && currentA > JAM_AMPS && Math.abs(velocityRaw) < JAM_MAX_TICKS_PER_SEC;
        if (!blocked) {
            jamStalling = false;
            return;
        }
        if (!jamStalling) {
            jamStalling = true;
            jamClock.reset();
            return;
        }
        if (jamClock.seconds() < JAM_TIME_S) return;
        jamStalling = false;
        double ticksPerDeg = TICKS_PER_REV / 360.0;
        double unwrapped = getUnwrappedTicks();
        double pastDeg = (unwrapped - nearestHoldTicks()) / ticksPerDeg;   // past the nearest HOLD (negative: before it), for the log
        double backTarget;
        if (state == State.SEEK) {   // only the lock seek gets here (forwardMove)
            // a jammed LOCK: the greatest point 'JAM_BEHIND_HOLD_DEG before a HOLD' that is behind the arm (HOLDs are every revolution), on purpose past HOLD: a run-up
            double behindTicks = JAM_BEHIND_HOLD_DEG * ticksPerDeg;
            backTarget = Math.floor((unwrapped + behindTicks) / TICKS_PER_REV) * TICKS_PER_REV - behindTicks;
        } else {
            // a jammed SALVO (or return): a fixed distance back from where it is stuck, so a jam mid-sweep does not retreat far
            backTarget = unwrapped - JAM_SALVO_BACKOFF_DEG * ticksPerDeg;
        }
        backTarget = Math.min(backTarget, unwrapped - JAM_MIN_BACKOFF_DEG * ticksPerDeg);
        double backoffDeg = (unwrapped - backTarget) / ticksPerDeg;
        if (jamRetriesUsed >= maxJamRetries) {
            String why = String.format(java.util.Locale.US, "%d back-off(s) did not free it", jamRetriesUsed);
            jamReport = String.format(java.util.Locale.US, "PUSHER JAM NOT RESOLVED: the %s is stuck %.0f deg past HOLD (%.2f A, %.0f ticks/s): %s, giving up", state, pastDeg, currentA, velocityRaw, why);
            lastResult = String.format(java.util.Locale.US, "%s gave up after %.2f s: jam, %s (travelled %.0f deg)", state, moveTimer.seconds(), why,
                    Math.abs(unwrapped - moveStartTicks) / ticksPerDeg);
            jamUnresolved = true;
            pendingSettle = false;
            gaveUp = true;
            stopHere();
            return;
        }
        jamRetriesUsed++;
        boostEndTicks = Double.NaN;   // no boost after a jam back-off
        jamResumeState = state;
        jamResumeTarget = targetTicks;
        jamResumeSeekDir = seekDir;
        jamResumeSeekPower = seekPower;
        jamReport = String.format(java.util.Locale.US, "PUSHER JAM: the %s is stuck %.0f deg past HOLD (%.2f A, %.0f ticks/s, %.2f s into the move): backing off %.0f deg to %+.0f deg from HOLD, then going on (%d of %d)",
                state, pastDeg, currentA, velocityRaw, moveTimer.seconds(), backoffDeg, (backTarget - nearestHoldTicks()) / ticksPerDeg, jamRetriesUsed, maxJamRetries);
        seekDir = -1.0;
        seekPower = JAM_BACKOFF_POWER;
        targetTicks = backTarget;
        state = State.SEEK;
        jamBackoffActive = true;
        pendingSettle = false;
    }

    /** The back-off is done: go on with the move that jammed (its timer kept running, so it still gives up at MOVE_TIMEOUT_S). */
    private void resumeAfterJam() {
        jamBackoffActive = false;
        state = jamResumeState;
        targetTicks = jamResumeTarget;
        seekDir = jamResumeSeekDir;
        seekPower = jamResumeSeekPower;
        jamResumeClock.reset();
        jamStalling = false;
        pendingSettle = false;
    }

    /** The most jam back-offs per move: JAM_RETRIES in the TeleOp, JAM_RETRIES_AUTO in the autos. */
    public void setMaxJamRetries(int n) {
        maxJamRetries = Math.max(0, n);
    }

    /** One line about a jam (found, resolved or given up) since the last call, else null; returns it once. For the run log. */
    public String takeJamReport() {
        String r = jamReport;
        jamReport = null;
        return r;
    }

    /** True once, right after a jammed move finished normally (the drivers get a short notice). */
    public boolean takeJamResolvedNotice() {
        boolean n = jamResolvedNotice;
        jamResolvedNotice = false;
        return n;
    }

    /** True after a jam the back-offs could not free, until the next move starts. */
    public boolean isJamUnresolved() {
        return jamUnresolved;
    }

    public boolean isJamBackingOff() {
        return jamBackoffActive;
    }

    private void detectStall() {
        if (!FAULTS_ENABLED) {
            stalling = false;
            return;
        }
        boolean blocked = isCommanded() && moveTimer.seconds() > STALL_GRACE_S
                && currentA > STALL_CURRENT_A && Math.abs(velocityRaw) < STALL_MIN_TICKS_PER_SEC;
        if (!blocked) {
            stalling = false;
            return;
        }
        if (!stalling) {
            stalling = true;
            stallTimer.reset();
        } else if (stallTimer.seconds() > STALL_TIME_S) {
            fault("blocked: high current and no motion");
        }
    }

    /** The last command and how it went, as text (for logs). */
    public String getLastCommand() {
        return lastCommand;
    }

    public String getLastResult() {
        return lastResult;
    }

    public String getLastSettle() {
        return lastSettle;
    }

    public void log(Telemetry telemetry) {
        telemetry.addData("Pusher state", state + (referenceFromSaved ? "   (zero from saved auto reference)" : "   (zero assumed at init)"));
        telemetry.addData("Pusher angle (deg from HOLD)", isCalibrated() ? String.format("%.1f", getAngleDeg()) : "not calibrated (TICKS_PER_REV = 0)");
        telemetry.addData("Pusher ticks (unwrapped)", "%.0f   speed %.0f ticks/s", getUnwrappedTicks(), getVelocityTicksPerSec());
        telemetry.addData("Error to nearest HOLD (deg)", Double.isNaN(getHoldErrorDeg()) ? "-"
                : String.format("%+.1f   (+ = short of it, - = past it)", getHoldErrorDeg()));
        telemetry.addData("Pusher power / current", "%+.2f / %.2f A", lastPower, getCurrentAmps());
        telemetry.addData("Pusher last command", lastCommand);
        telemetry.addData("Pusher last move result", lastResult);
        telemetry.addData("Pusher last settle", lastSettle);
        telemetry.addData("Pusher ENCODER_SIGN", "%+.0f", ENCODER_SIGN);
        if (isStalled()) telemetry.addLine("PUSHER FAULT: " + faultReason);
    }

    /** Action: run one salvo and finish when the pusher has stopped, or has faulted, or times out. */
    public Action salvo(double timeoutSeconds) {
        return motion(true, timeoutSeconds);
    }

    /** Action: reject (reverse onto the nearest HOLD behind); finishes when stopped, faulted, or timed out. */
    public Action reject(double timeoutSeconds) {
        return motion(false, timeoutSeconds);
    }

    /** Action: return to the nearest HOLD, in the same loop. */
    public Action holdAction() {
        return new InstantAction(this::hold);
    }

    private Action motion(boolean salvo, double timeoutSeconds) {
        return new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                    if (salvo) startSalvo(); else startReject();
                    if (state != (salvo ? State.SALVO : State.REJECT)) return false;   // ignored: not calibrated or faulted
                }
                packet.put("pusher/angleDeg", getAngleDeg());
                boolean finished = state == State.HOLD || state == State.STALLED;
                return !finished && timer.seconds() < timeoutSeconds;
            }
        };
    }
}
