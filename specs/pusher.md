# Pusher and pusher check

The arm that sweeps the stack of elements into the flywheel, and the routine that verifies where the arm really is. When each move is requested is decided by the coordinator ([mechanisms.md](mechanisms.md)).

Hardware and angles: [robot_design/mechanisms.md](../robot_design/mechanisms.md). How CS4 sees the arm: [robot_design/sensors.md](../robot_design/sensors.md).

## 1. Position model

- The arm's position is an angle that accumulates across revolutions, measured forward from **HOLD** (0 degrees). A "HOLD" is any whole number of revolutions.
- **Rest offset (2026-12-11, user; built, NOT run; `Pusher.HOLD_REST_OFFSET_DEG` -25).** The arm RESTS 25 deg behind HOLD, closer to CS4 (which sees the arm's centre at 326.7, that is -33.3). The frame does not move: the arm is still placed at 0 at INIT and does not move there, the pusher check still anchors 0 by CS4, and every angle past HOLD (exits, launch-ready angles, the salvo's 400, sensor angles) is still counted from 0. Only the rest spot moves: the return to HOLD (`hold()`), the firm HOLD, the settle nudge, a reject's end, the unlock and re-home, the pre-ready / aim-wait / nectar-wait returns, and the "at HOLD" tests use 0 - 25 (`getNearestRestTicks`, `getAnglePastRestDeg`). The arm first goes there at its first return (after the first salvo and pusher check). `hold()` never laps forward from between the rest spot and 0 + the tolerance (it stops there), so the arm at 0 after INIT is never swept a whole turn. Gates that allowed the arm "at or just past HOLD" (pre-ready, aim-wait approach, nectar wait, the launch-ready lock) accept from the rest spot. 0 restores the old behaviour.
- All targets are absolute multiples of a revolution plus an offset, so landing errors never accumulate.
- **The zero.** The encoder is relative and is never reset. The zero is the encoder count that corresponds to HOLD.
  - *Assume at HOLD* (autos, a TeleOp with no auto before it): the zero is wherever the arm is when the pusher is built. The arm must physically be at HOLD.
  - *Continue* (the TeleOp after an auto): the zero saved by the previous opmode is reused.
  - The zero is saved in memory for the life of the robot app, with a flag **zero verified**. The flag is false whenever the zero is only an assumption and becomes true when a pusher check has seen the arm where the zero says, or has corrected it.
  - The zero can be redefined ("the arm was truly at angle A when the old zero said X"); the correction keeps the revolution count, so it is always the smallest shift.
- **Calibrated** means the ticks per arm revolution is set (greater than 0). Until then every move is ignored and the coordinator warns. With the value of section 6 the pusher is always calibrated.

## 2. Control principle

Deliberately plain: **no PID and no speed loop** for moves. A move runs the motor at a fixed power and cuts it when the position crosses a threshold; the motor brake does the rest. (A PID and a velocity loop were tried on the bench and were jerky and hard to tune.)

A move ends when the remaining distance is at most

> stop-early angle + current speed x coast lookahead

The coast lookahead is 0 at present, so the cut is a fixed 3 degrees before the target.

The hub is read once per loop (position and speed) and the motor is written only when its power changes. The motor current is read only while a move might be blocked, and otherwise every 250 ms; the coordinator can ask for it on every loop (`setCurrentEveryLoop`), which it does while a salvo or a reject runs (`Mechanisms.CURRENT_EVERY_LOOP_IN_SALVO`, 2026-12-08; in the TeleOp builds from 2026-12-08 18:46, hub clock), for the exit check ([tools.md](tools.md) section 4.2). A position move also gives the log its plan as of the last loop: the tracking error (the profile's position less the arm's), the profile's speed and the feed-forward power (`getPidTrackingErrDeg`, `getPidProfileSpeedDegS`, `getPidFeedForward`; NaN when no move runs).

## 3. States and moves

| State | Meaning |
|---|---|
| HOLD | idle and braked, wherever the arm came to rest (not necessarily at a HOLD angle) |
| SALVO | forward move that launches the stack |
| RETURN | forward move to a HOLD |
| REJECT | reverse move |
| SEEK | move to a given position, either direction, at a given power |
| JOG | open-loop power, for bring-up only |
| STALLED | faulted (only possible when faults are enabled, which they are not) |

**Salvo.** Target = the nearest HOLD plus the salvo angle (400 deg). The arm therefore turns a full revolution past a HOLD and rests about 40 deg beyond the next one, so the last element is surely out. Because the target is computed from the *nearest HOLD* and not from where the arm is, a salvo started from that rest position travels about 355 deg, one started from the launch-ready lock (141 deg) travels 259 deg, and one from the 90 deg lock would travel 310 deg (nothing asks for that lock since 2026-12-07). Nothing accumulates.

**Return (hold command).** Forward only. If the arm is short of the nearest HOLD by more than the tolerance, go forward to it. If it is past by more than the tolerance, go forward to the *next* HOLD (almost a full turn). Within the tolerance, just stop.

> Consequence: a return commanded with the arm resting past a HOLD sweeps the track and would launch anything in it. The coordinator only uses it with an empty track.

**Reject.** Reverse to the HOLD nearest to "current position minus the reject angle (330 deg)". From HOLD that is a full reverse turn.

**Forward moves** run at the sweep power and drop to the approach power for the last approach angle. **Reject** runs at the reject power with the same approach rule. All three powers are 0.30 at present.

**Approach only (2026-12-09, user; `startApproachOnly`, `continueApproachAsSalvo`; in the TeleOps of 2026-12-10 00:19 and 01:47, hub clock, three `AIM-WAIT APPROACH` lines).** The first part of a fast-approach salvo on its own: from the HOLD the arm rests at to a given angle (85 deg), at the boost power with the same predicted hand-back, then cut early by the coast (the speed times `MODEL_TAU_S`, plus the usual stop-early angle; the robot's salvo ends coast 7 to 10 deg at 335 to 354 deg/s) so it rests at the angle and not past it. Not a launch sweep until it becomes one (`isInLaunchSweep` false). `continueApproachAsSalvo` turns the running move into the salvo from the HOLD it started from, without a stop (the target becomes that HOLD plus the salvo angle, a boost still on carries on); refused during a jam back-off (the back-off resumes the approach, not a salvo). Not started within 15 deg of the angle or with the arm moving. For the coordinator's aim-wait approach ([mechanisms.md](mechanisms.md) section 3).

**Fast approach (2026-12-09, user; `startSalvoFastApproach`, `APPROACH_BOOST_POWER` 0.65; ran from 2026-12-09 19:01, hub clock, build 727b33f).** A salvo that runs at the boost power until it would reach a given angle past its HOLD, then at the sweep power as usual. The coordinator uses it only for a pollen-only fast launch ([mechanisms.md](mechanisms.md) section 3.2a), to four pollen's launch-ready angle (85 deg): no all-pollen row reaches further back, so the arm meets no element at the boost. Not used when the arm starts within 15 deg of that angle (it was moved there before the launch), after a jam back-off, or with the boost power not above the sweep power. **The hand-back is predicted** each loop from the model of section 8 (speed = (power x volts / 12.7 - `PID_KS_FWD`) / `PID_KV`, the unloaded fit, a little faster than the loaded arm; time constant `MODEL_TAU_S` 21.5 ms, delay `MODEL_DELAY_S` 8.5 ms): the speed now is the larger of the model's (from rest at the boost's first write) and the hub's; the arm hands back once, if it stayed at the boost until the next loop's write takes effect (`APPROACH_LOOP_ALLOWANCE` 1.3 times the last loop, plus the delay) and then slowed to the sweep power's speed, it would reach the angle. Why predicted and not a fixed angle: at 0.65 the arm covers about 30 deg in one 40 ms loop, and the power changes only once a loop; a hand-back at 50 deg or later reaches 85 deg at about 650 deg/s. In the PC model (loops 25 to 55 ms with +-30 % jitter, 11.5 to 13.4 V, the loaded arm 0.92 or 1.0 of the fit) the arm reaches 85 deg at 304 to 479 deg/s (335 to 395 at the sweep power alone; one-sweep salvos have run 316 to 580) and 0.06 to 0.15 s sooner than now (now 0.26 to 0.31 s from the HOLD; the logs of 2026-12-08: 0.33 s median, 43 salvos). Log line `FAST APPROACH handed back to 0.30 after T s, D deg short of 85 deg past HOLD (arm, model speed; predicted travel; loop; volts)` or `FAST APPROACH not used: ...`; the salvo's command line ends `; fast approach at 0.65 to 85 deg past HOLD (from A)`.

**Seek.** Go to a given absolute position at a given power, forward or reverse, with the same early cut. Used by the pusher check and for the lock.

**Lock and unlock.** *Lock* is a seek to an angle forward of the nearest HOLD, `startLock(deg)`: it nudges the stack forward but does not launch anything. Two angles exist. `LOCK_DEG` (90 deg, the arm across the intake entrance) was the autos' preload pre-position until 2026-12-07; `startLock()` and `Mechanisms.preparePusherForLaunch` have had no callers since the deletion of Cybugs and Primary that day, and are kept in the code. Every lock now is the launch-ready lock (the autos' before a salvo, and the TeleOp's while its switch is on), which goes to `LAUNCH_READY_DEG` (141 deg since the night of 2026-11-19, user: 15 deg further back, so as not to be quite so close to the flywheel; first 156 deg on 2026-11-19, user: right behind the stack with the first pollen pushed up to the bottom of the feed ramp; a FIRST GUESS = the 171 deg of arm travel at which the first pollen is in front of CS2 at the top of the ramp, 192 four-pollen salvos of 2026-11-18, less 15; keep it under 180). In the TeleOp it is requested only by a target lock or a Hive Dash, whatever the count says (even 0), and since 2026-11-21 not at all (next paragraph); an auto asks for it with `Mechanisms.requestLaunchReady`, one request that ends when the next salvo starts; no count or FULL ever locks the pusher (`FULL_LOCKS_PUSHER` is false). The arm counts as *locked* when it is idle, stopped and within 12 deg short of the angle it was sent to or 12 deg past it (`LOCK_TOLERANCE_DEG`), or up to `LOCK_STAY_AHEAD_DEG` 25 deg past it for the launch-ready lock. *Unlock* is a seek back to that HOLD, **reverse only**; a forward return from the lock would sweep the stack into the flywheel. If the arm is already at or behind the HOLD, unlock does nothing.

**From 2026-11-21 (the user, at the Novi Qualifier) the TeleOp does not ask for the launch-ready lock at all (`TeleOpCompetition.LAUNCH_READY_IN_TELEOP` false): the arm stays at HOLD during a target lock or a Hive Dash and no TeleOp salvo starts from the lock. A one-sweep salvo starts from the arm's rest (the HOLD, or about 40 to 60 deg past it after a salvo, or the nectar wait position 30 deg forward), and a mixed load's salvo starts from its own launch-ready angle, reached by the pre-ready or the ready move (at most 141 deg; [mechanisms.md](mechanisms.md) section 3.3). The autos keep the lock (`Mechanisms.requestLaunchReady`). What follows describes the TeleOp's request when the switch is true.** **The launch-ready lock asked for by a target lock or a Hive Dash (2026-11-19, user; it ran in the first two qualification matches at the Novi Qualifier, where the drive was held 0.61 to 0.68 s for a salvo with it, against 0.82 to 0.92 s from HOLD in the later matches).** Only a salvo, a queued launch or a reject, a jam or fault (the pusher stalled, or gave up on its last move), a jog of the pusher by hand, or two failed tries keep it from starting. The arm's position does not, and neither does a move in progress: a pusher check (running or waiting), a re-home, a seek or an unlock in progress is stopped and the arm goes to the launch-ready angle (`Pusher.startLockNearest`: FORWARD ONLY, to the next position that angle past a HOLD that is ahead of the arm, aimed `LOCK_OVERSHOOT_DEG` (9) short because the seek stops about that far past its target, and an arm up to `LOCK_STAY_AHEAD_DEG` (25) past the angle counts as locked and is never moved again (a retry once went a whole lap); from the usual rest after a salvo it is about 100 deg, from beyond the launch-ready angle it is a long move forward through the launch zone). Each refusal is logged once (`PUSHER LOCK for the target lock / Hive Dash refused: ...`). The first build of 2026-11-19 needed the arm at HOLD and refused 44 of 52 requests in the 19:53 run.

**The pusher check is ON again (2026-11-21, user: CS4 was replaced and its baseline re-measured; `Mechanisms.PUSHER_CHECK_ENABLED` true). It was on for the whole Novi Qualifier. There the check after a salvo was skipped every time, because a stale CS3 baseline kept the track from reading empty ([element-counting.md](element-counting.md) section 1.6), and the arm was re-homed by the encoder instead ([mechanisms.md](mechanisms.md) section 6); a check ran and passed only three times in a match all day. CS3 was re-measured that evening, and the check has run since: it passed 68 times in the TeleOps of 2026-12-01 to 2026-12-06. What follows describes the switch when it is false, as it was from 2026-11-19 to 2026-11-21.** CS4 no longer sees the arm the way the check expects (its empty view reads about 3 cm; the check lost the arm in 5 of 6 starts), so there is no check after a salvo, none at Start, no operator calibration sweep (left bumper + Y shows a notice) and no `PUSHER ZERO NOT VERIFIED / UNCERTAIN` warning: the robot relies on the zero set at INIT, with the arm at HOLD. With the check off, a salvo that leaves the arm 8 to 130 deg past HOLD is followed by the re-home to HOLD by the encoder (the same one as after a skipped check), unless a target lock or a Hive Dash is asking for the launch-ready lock. Setting the switch true brings the checks back unchanged.

**Other commands.** *Cancel move* and *abort seek* stop the arm where it is. *Stop now* is for the end of an opmode: it stops and removes all power, including the active hold.

**Queries the coordinator relies on.**

| Query | True when |
|---|---|
| At HOLD | idle, stopped, within 8 deg of a HOLD |
| Stopped | idle and not moving, wherever it rests. A salvo may start from here |
| Locked | idle, stopped, from 12 deg short of the lock angle to 12 deg past it (25 deg past for the launch-ready lock) |
| In launch sweep | a salvo is running and has turned less than 360 deg past the HOLD it started from |
| Gave up | the last move did not finish; cleared when the next move starts |

## 4. At rest

**Settle nudge.** If the arm comes to rest *short* of a HOLD by more than the tolerance but no more than 45 deg, it nudges forward to the HOLD after 0.3 s. It is never driven back from an overshoot. The pusher check switches the nudge off while it parks the arm on purpose.

**Active hold.** The motor brake resists motion but not a steady push, so the stack's pressure can walk the arm away. Once the arm has been still for 0.3 s, wherever it rests, that angle is latched. If it drifts more than the dead band, a proportional power pushes it back:

- power = gain x error, at least the minimum and at most the maximum, rounded to 0.01 steps (each change is a hub write);
- if the maximum is needed for 2 s without holding, the hold lets go until the next move, so the motor is not cooked;
- it is not used after a move gave up.

It reports once per rest when it had to correct more than about 4 deg, and when it gave up.

## 5. A move that cannot finish

**Faults are disabled.** There is no stall fault and no progress fault, so the drive team never has a fault to read or clear in a match. Instead, a move that has not finished within 3 s stops where it is, the pusher goes idle with *gave up* set, and nothing nudges or checks the arm until the next move is commanded. (With faults enabled, a stall above 6 A at zero speed, or a move gaining under 2 deg in 1.5 s, would enter STALLED until cleared.)

**Automatic jam resolution.** Applies only to forward moves that push elements: a salvo, a return, and the lock seek. It never applies to a reject or an unlock (backing off from those would sweep elements forward) and never to the pusher check's own seeks (a back-off would corrupt the check's measurement). **Position moves (section 8) get no jam resolution either:** they are seeks that are not the lock, so a blocked arm there is only ended by the move timeout below.

**The move timeout** is `MOVE_TIMEOUT_S` 3 s, or the longer time a caller asks for with `setMoveTimeoutFloor(seconds)` (the mixed salvo asks for its own; the floor belongs to that `Pusher` object and ends with the opmode, since 2026-12-07 code review: the earlier static value, raised and put back by the mixed salvo, stayed raised for every later opmode if a crash came between).

1. **Detect.** After 0.4 s into the move, the arm is slower than 20 ticks/s with more than 1.2 A for 0.3 s.
2. **Back off** in reverse at 0.25 power:
   - a jammed **salvo or return** backs off 45 deg from where it is stuck;
   - a jammed **lock** backs off to 45 deg *behind* the HOLD, deliberately past it, to take a run-up;
   - never less than 10 deg.
3. **Resume** the original move toward its original target.
4. At most 2 back-offs per move in the TeleOp and 1 in an auto. The move's own 3 s timer keeps running throughout, so a jam never costs more than an unresolved move did before.
5. When the back-offs are used up, the move gives up at once and the jam is flagged as unresolved until the next move starts.

Reports: a line when a jam is found, when a jammed move finishes, and when it is given up; a one-time "jam cleared" notice for the drivers.

## 6. Parameters

| Name | Value |
|---|---|
| Ticks per arm revolution | 751.8 |
| Encoder sign | -1 |
| Sweep power / approach power / reject power | 0.30 / 0.30 / 0.30 |
| Fast approach: boost power / loop allowance / model time constant / model delay | 0.65 / 1.3 / 21.5 ms / 8.5 ms (2026-12-09; ran from 2026-12-09 19:01, hub clock) |
| Approach angle | 30 deg |
| Stop-early angle | 3 deg |
| Coast lookahead | 0 s |
| Salvo angle | 400 deg |
| Reject angle | 330 deg |
| HOLD tolerance | 8 deg |
| Stopped below | 30 ticks/s |
| Settle nudge: at most | 45 deg short |
| Active hold: gain / minimum / maximum power | 0.012 per deg / 0.05 / 0.15 |
| Active hold: dead band / latch after / give up after | 2 deg / 0.3 s / 2 s |
| Default seek power | 0.2 |
| Lock angle (the autos' preload until 2026-12-07; no caller since) / launch-ready angle (the lock of a target lock or dash; asked for by the autos only since 2026-11-21) / lock power / lock tolerance | 90 deg / 141 deg (156 until 2026-11-19, moved back 15 deg by the user) / 0.25 / 12 deg (25 deg past, launch-ready) |
| Launch-ready lock aim: short of the target / stays when this far past it | 9 deg (`LOCK_OVERSHOOT_DEG`) / 25 deg (`LOCK_STAY_AHEAD_DEG`) |
| Move timeout | 3 s |
| Jam: current above / speed below / for / after | 1.2 A / 20 ticks/s / 0.3 s / 0.4 s into the move |
| Jam: grace after resuming | 0.3 s |
| Jam back-off: salvo / lock (behind HOLD) / minimum / power | 45 deg / 45 deg / 10 deg / 0.25 |
| Jam retries: TeleOp / auto | 2 / 1 |

## 7. Pusher check

**Purpose.** Verify, and if needed correct, the pusher's zero using CS4, which sees the arm once per turn. It catches a zero that was assumed wrongly at power-up and any belt slip (one tooth is 18 deg, more than the window in which the parked arm is seen).

**Preconditions.** The arm is idle and stopped, the pusher is calibrated, and the element counter is reading all four sensors. The coordinator additionally requires an empty track.

**Stages.**

1. **Park.** Seek (in reverse, from the usual rest position) to the angle where CS4 should see the arm's center: 326.7 deg forward of HOLD. The seek target is moved 4.4 deg back toward where the arm comes from, because a seek coasts about that far past its target.
2. **Look.** Wait until the arm has been still 0.25 s and CS4 has delivered 3 fresh readings (at most 1.5 s), then ask whether CS4 classifies what it sees as the pusher arm.
   - **Seen:** the zero is right. Go to step 5. Result **OK**.
   - **Not seen:** go to step 3.
3. **Sweep.** Turn forward continuously at a slow power for up to 420 deg, reading CS4 every loop, until the arm has crossed the sensor completely (not seen, then seen, then not seen again). The sweep covers more than a full turn because, wherever the belt slipped to, the arm must pass the sensor within one turn.
4. **Cross back and correct.** Reverse 90 deg to cross the sensor the other way. The sensor reports the arm late, which shifts each crossing in its direction of travel; the **average of the two crossing centers** is the true position with no delay constant. Redefine the zero so that this point reads 326.7 deg. If the return crossing is not seen, use the forward crossing alone, corrected by speed x 0.15 s. Then park and look again (step 1 and 2) to **verify**.
   - Verified: go to step 5. Result **SWEEP**, with the total correction in degrees and teeth.
   - Not verified: sweep again, up to 3 sweeps in all, then result **LOST**.
5. **Return.** Send the arm forward to HOLD.

**Other rules.**

- A sweep that ends with the arm still in view goes once more for a whole crossing.
- A sweep that never sees the arm, a pusher fault, or 25 s in total gives **LOST**: the zero is not trusted and the coordinator warns.
- **Abort** (the coordinator calls it when something else needs the pusher, or the counter stops reading): the seek stops, the arm is sent forward to HOLD, result **ABORTED**. A previous LOST stays LOST.
- **Abort in place for an element (2026-12-08, user; in the builds run from 2026-12-08 21:42, hub clock, and in the autos of 2026-12-10; whether it has acted was not read from the logs; `Mechanisms.CHECK_ABORT_ON_ELEMENT`, `CHECK_ABORT_KIND_READS` 2, `CHECK_ABORT_ON_BEAM`):** the coordinator aborts the check, look or sweep, as soon as two reads on any track sensor have classified a pollen or a nectar since the check began, or the beam break has seen an element since then, or the count reads an element. The arm **stays where it is** (`PusherCheck.abortInPlace`: the move is cancelled, no return to HOLD), result **ABORTED**; the next salvo launches the elements from there. The count alone could not do it, because the count is ignored while the check sweeps, and the forward return to HOLD would push what lies ahead of the arm into the flywheel. Why: the Solo Hat Trick of 2026-12-08 19:11 (hub clock): the check after the preload swept while the garden pollen came in (two beam break blocks, `PP..` then `..PP` for 2.5 s), the count stayed 0, and the two pollen were launched on the way to the launch spot. The same sweep over garden pollen is in the autos of 18:44 and 19:22 that day. Two reads, because two single pollen reads with the arm near CS4 were seen in the 37 sweeps of 2026-12-05 to 12-08; every other pollen or nectar read in a sweep was a real element.
- **No launch-ready lap over a load (2026-12-08, user; in the builds run from 2026-12-08 21:42, hub clock; whether it has acted was not read from the logs; since 2026-12-10 only Blaser's Gambit asks for the launch-ready lock; `Mechanisms.LOCK_GUARD_WITH_ELEMENTS`, `LOCK_GUARD_EXIT_DEG` 320):** the launch-ready lock (a target lock, a Hive Dash, the autos' request) is refused while a track sensor reads a pollen or a nectar and the lock's forward move would carry the arm past 320 deg past a HOLD (the earliest exit of a lone element). The arm stays where it is and the salvo launches the elements. In the Hat Trick run the arm rested 200 deg past a HOLD after the sweep and the lock moved it 233 deg forward with `..PP` on the track. The normal lock from the HOLD (132 deg forward) never passes 320 and is not affected. The refusal is logged once (`PUSHER LOCK for the target lock / Hive Dash refused: the track reads ...`).
- OK or SWEEP sets *zero verified*.
- **Calibration sweep** (started by the operator): skips steps 1 and 2 and goes straight to the sweep. The caller must make sure the track is empty.
- The check drives the pusher only through seeks and the hold command, and switches the settle nudge off while it runs.

**Typical durations:** about 1 s when the zero is right; 2 to 4 s when the arm is behind where the zero says; up to about 6 s when it is ahead.

| Name | Value |
|---|---|
| Arm center seen by CS4 | 326.7 deg forward of HOLD |
| Pulley teeth | 20 |
| Settle before a look | 0.25 s |
| Fresh CS4 readings for a look / look timeout | 3 / 1.5 s |
| Seek coast compensation | 4.4 deg |
| Sweep power / sweep angle / back angle | 0.15 / 420 deg / 90 deg |
| Maximum sweeps | 3 |
| Sensor delay used when only one crossing is seen | 0.15 s |
| Total time limit | 25 s |

**Status:** the check and the calibration sweep ran on the robot before Hartland. The jam resolution was in the Hartland build; excluding the check's seeks from it was added afterwards. The check itself has run many times since: the TeleOp logs of 2026-12-01 to 12-06 hold 68 passes, 7 sweeps (one of them an operator calibration sweep) and 1 LOST (2026-12-01 20:23, a sweep of 420 deg that did not see the arm). The launch-ready lock and the re-home after a skipped check ran at the Novi Qualifier of 2026-11-21.

## 8. Position control (restored 2026-12-04; run on the robot from 2026-12-05)

Restored from the deleted flywheel-servo-prototype branch (written 2026-11-15, commit `ad39e14` still in the git objects) and merged into the present `Pusher` with a three-way merge; **it has run on the robot since 2026-12-05** (the `PID move settled` lines are in 26 logs of 2026-12-05 and 12-06; the 13 logs of 2026-11-15 hold the prototype's own runs). It is for stop-and-go launching of mixed loads ([mixed-launch-study.md](mixed-launch-study.md)): the arm stops where an element has just left, while the flywheel position servo moves. The TeleOp uses it through the load keeper, the pre-ready and ready moves, the firm HOLD and the mixed salvo; the autos and the one-sweep salvo do not (they still use the threshold cut of section 3). `PID_ENABLED` (false) is not read by any code (2026-12-07): `startPositionMove` itself does not read it either, and every caller uses it directly.

- **Call.** `startPositionMove(target)` takes a target in unwrapped ticks (the nearest HOLD plus an offset), forward or in reverse. Ignored until the arm is calibrated or while it is faulted. The state is SEEK while it runs (`isPositionMoveActive`) and HOLD at the end.
- **Profile.** A trapezoid: `PID_MAX_SPEED_DEG_S` and `PID_MAX_ACCEL_DEG_S2`, both 400. **Own profile per move (2026-12-05; ran from the 21:57 TeleOp of that day):** `startPositionMove(target, maxSpeedDegS, maxAccelDegS2, maxPower, tolDeg, doneSpeedDegS)`; the plain `startPositionMove(target)` uses the `PID_*` values. The mixed salvo uses it (see `specs/flywheel.md`).
- **Power each loop** = (a static-friction term `PID_KS_FWD` / `PID_KS_REV` 0.048 by the direction, `PID_KV` 0.00068 times the profile speed, `PID_KA` 0.000015 times the profile acceleration; KV and KA refit 2026-12-05 from the Pusher Open Loop Study at 11.2 V and 13.4 V, unloaded: speed = (power x volts / 12.7 - kS) / kV within 3 %, the arm answers a power step with about 8.5 ms delay and 21.5 ms time constant; kS kept at the loaded Auto Tune value, the unloaded fit is 0.029 to 0.042) x (12.7 V over the battery voltage, `setBatteryVolts`, scale at most 1.6) + `PID_KP` 0.00973 x the tracking error + `PID_KI` (0) + `PID_KD` 0.00045 x (profile speed less the arm's speed), at most `PID_MAX_POWER` 0.45. The arm's speed is the smoothed change of position (`PID_VELOCITY_FILTER` 0.4), not the hub's own, which reads about 60 ms late in steps of 9.6 deg/s.
- **Unstick.** While the arm is slower than 15 deg/s with more than 1 deg to go, an extra power builds up (0.9 per second, at most 0.35) and falls away at twice that rate once it moves. It was added for 6 of 27 loaded steps that stopped 1.6 to 15 deg short at the same places on the track.
- **End.** The move ends when the profile has arrived and the arm is within `PID_TOL_DEG` 1.0, slower than `PID_DONE_SPEED_DEG_S` 25, for `PID_SETTLE_SEC` 0.06 s, or `PID_SETTLE_TIMEOUT_S` 0.6 s after the profile arrived. **Ended close (2026-12-06, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock):** it also ends when, after the profile arrived, the arm has stayed within `PID_CLOSE_TOL_DEG` 4.0 of the target (or the move's own tolerance, if wider) for `PID_CLOSE_SEC` 0.25 s at any speed; the log says `PID move ended CLOSE (...)`. With elements in the track the arm swings about 3 deg either side of the target and never holds 1.0 deg, so the move waited out the time-out: in the TeleOp of 2026-12-06 01:00 the nectar wait took 1.12 s against 0.67 s (2 of 7 moves) and the pre-ready move 1.71 s against 1.14 s (2 of 5), in the 00:38 Mixed Salvo Test 5 of 7 nectar waits, and the launch gate waits behind these moves. The time-out ended those moves 0.6 to 3.7 deg off, so no accuracy is given up; a move that would have timed out ends about 0.35 s sooner. `PID_CLOSE_SEC` 0 turns it off. With `PID_HOLD_AFTER` (true) the active hold then latches at the TARGET at once and pushes back past `PID_HOLD_DEADBAND_DEG` 0.5 at `PID_HOLD_KP` 0.03 per degree, because the loaded stack pushed the arm back 1 to 5 deg after a move.
- **Results** of the last move: `getPidLastFinalErrDeg` (+ = short), `getPidLastOvershootDeg`, `getPidLastSeconds`, `getPidLastTimedOut`; `getPidProfileDeg` and `getAppliedPower` for the log.
- **Measured** (the Pusher Auto Tune of 2026-11-15, a 40 ms loop; the values above are its best): a final check on 8 other moves gave the worst rest error 1.46 deg, the worst overshoot 3.2 deg, no timeouts; steps of 15 deg loaded landed within 0.6 deg. Not re-measured with the reworked intake, or with the pusher's lock and jam changes since.
- **Also added:** `stopNow()` (stops the arm and takes the power off, for an opmode's end).
- **Callers (2026-12-07):** `LoadKeeper` (the nectar wait position and back), `Mechanisms` (the firm HOLD, the pre-ready move, the ready move, the start-up move), `MixedSalvo` (every stop of a mixed salvo), and the bring-up opmodes Mixed Salvo Test, Mixed Launch Study, Pusher Open Loop Study and Track Sensor Position Study ([support-opmodes.md](support-opmodes.md)). The Pusher Index Test was one too (deleted 2026-12-07; it is in git history). The Pusher Auto Tune opmode that found the values is not restored; its commit is `ad39e14`.
- **Constants in use** (2026-12-07): `PID_KP` 0.00973, `PID_KI` 0, `PID_KD` 0.00045, `PID_KV` 0.00068, `PID_KA` 0.000015, `PID_KS_FWD` and `PID_KS_REV` 0.048, `PID_MAX_POWER` 0.45, `PID_MAX_SPEED_DEG_S` and `PID_MAX_ACCEL_DEG_S2` 400, `PID_TOL_DEG` 1.0, `PID_DONE_SPEED_DEG_S` 25, `PID_SETTLE_SEC` 0.06, `PID_SETTLE_TIMEOUT_S` 0.6, `PID_CLOSE_TOL_DEG` 4.0 and `PID_CLOSE_SEC` 0.25.
