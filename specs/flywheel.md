# Flywheel and launch speed

The launcher: one flywheel, its position servo, and the table that turns distance into speed. When a salvo may start, and which speed is asked for, is decided by the coordinator ([mechanisms.md](mechanisms.md)).

Hardware: [robot_design/mechanisms.md](../robot_design/mechanisms.md).

## 1. Flywheel speed control

**Interface.** Set a target speed in encoder ticks per second (0 or less means off). Update once per loop. Read: the speed, a filtered speed, *ready*, *in the launch band*, the last motor command, the motor current.

**Control law (bang-bang with a feedforward).** Each loop, with one fresh speed reading:

| Condition | Motor command |
|---|---|
| Target is 0 | 0 |
| Speed at or below the target | full power (1.0) |
| Speed above the target | the feedforward power |

- The feedforward must not exceed the power that holds the slowest launch speed, or the wheel creeps above its setpoint.
- The wheel is never braked. When the target drops, it only coasts down.
- **It does not wait for the speed to recover between elements.** Readiness is judged once, before the first element of a salvo; the pusher sets the spacing of the rest.
- The motor is written only when the command changes. The motor current is refreshed every 250 ms for display and logging, and on request: `requestCurrentRead()` makes the next update read it whatever the timer says (one more hub read in that loop). The coordinator's flywheel jam test asks for it only while the speed reads near 0 at full power (section 4, jam recovery).

**Seeded band (alternative control law, 2026-12-05; ran on the robot in the Shot Consistency Tests from 2026-12-05 23:49).** `Flywheel.CONTROL_MODE` is `"BANG_BANG"` (the class default, the table above; the autos and the tuners run it) or `"SEEDED_BAND"` (the competition TeleOp's law since 2026-12-06, next paragraph); `setControlModeOverride` lets an opmode (the Shot Consistency Test) switch a run. The battery voltage comes from `setBatteryVolts` (`Mechanisms` passes the log's once-a-second reading before each update; 12 V is used while it is unknown). The seed is the power the open-loop map says holds the target: seed = (target / `SEED_TICKS_PER_VOLT` 235.2 + `SEED_DEAD_VOLTS` 1.56) / volts (the 2026-12-05 power map at 12.1 to 12.3 V only: speed = 235.2 x (power x volts - 1.56 V), straight from 0.55 to 0.80 power; voltage scaling not yet checked on a worn battery). center = seed + trim; the trim follows the duty of the upper state toward 50 percent (`ADAPT_GAIN` 0.10 per second at full error, limit `TRIM_MAX` 0.15, duty time constant `DUTY_TAU_SEC` 0.6) so a wrong map or a warm motor is absorbed.

**Seeded band in the competition TeleOp (2026-12-06; ran once on the robot, in the 115 s TeleOp of 2026-12-06 01:00).** `TeleOpCompetition` calls `Mechanisms.setSeededBandAllowed(true)`, and with `Mechanisms.SEEDED_BAND_IN_TELEOP` true (the default) `Mechanisms` sets the flywheel's control-law override to `SEEDED_BAND` before each `flywheel.update()` (one `FLYWHEEL control law` log line says so). Autos and tuners never call the setter, so they keep bang-bang unless a tuner picks a law itself. The element boost and the per-element speed log live in `subsystems/ElementTracker` (boost values, windows and the no-boost-on-a-nectar-before-a-pollen rule are the `MixedSalvo` statics): `MixedSalvo` drives one for a mixed salvo (`MIXED SALVO elements` line), and `Mechanisms` drives one for a one-sweep salvo of one kind (the count is the entry count, the kind the servo's, from the salvo's progress past the HOLD; a `SALVO elements` line at the end; not for an eject or a load read as mixed that MixedSalvo refused). Set `SEEDED_BAND_IN_TELEOP` false to go back to bang-bang in the TeleOp.

| Condition | Motor command |
|---|---|
| Speed more than `FULL_AUTH_FRACTION` 0.06 below the target | full power |
| Speed within 6 percent, at or below the target | center + `UPPER_MARGIN` 0.10 (center + `BOOST_MARGIN` 0.30, or the margin set with `setBoostMargin`, while `setBoost(true)`, which also freezes the trim) |
| Speed within 6 percent, above the target | center - `LOWER_MARGIN` 0.06 |
| Speed more than 6 percent above the target | 0 |

The commands are never far from the hold power, so the lagged, 20 ticks/s-step speed readout cannot throw the wheel as far as the bang-bang's 1.0 does. A toy simulation (first-order wheel, 3-loop sensor lag, 11.5 V) gave a steady-state spread of about 80 ticks/s against about 330 for the bang-bang, and the trim recovered a 10 percent wrong map within the run; not checked on the robot. `getTrim`, `getSeedPower`, `resetTrim` are for the log. A change of the target by more than 20 ticks/s holds the trim's adaptation for 1 s (`ADAPT_HOLD_STEP`, `ADAPT_HOLD_SEC`). Whether it beats the bang-bang inside a salvo is for the Shot Consistency Test to show.

**Manual power mode (2026-12-05; the Shot Consistency Test only).** `Flywheel.setManualPower(p)`: a negative value is off (the speed control above); 0 or more writes exactly that power every update, with no speed control, no encoder-lost check (the encoder is still read and filtered, for the log) and the setpoint ignored. *Ready* and *in the launch band* are then true when the power has not changed for `MANUAL_STEADY_SEC` 2.5 and the filtered speed is at least `MANUAL_MIN_SPEED` 200 ticks/s (an open-loop wheel has no setpoint to be in a band of). A jam release still takes the power while it runs. No match opmode calls it.

**Filtered speed.** The mean of the last 5 loop readings. Readiness and the launch band use it.

| Test | True when |
|---|---|
| Ready | target above 0 and filtered speed at least 95 percent of it |
| In the launch band | target above 0 and filtered speed from 96 to 104 percent of it |

The upper limit of the band matters because a wheel still coasting down from a higher setpoint launches long.

## 2. Speed sensor failure

**Detection.** The encoder is judged lost when the motor has been commanded at 0.9 or more for 1.0 s while the speed never reached 50 ticks/s. Any reading of 50 or more restarts the window, so a slow spin-up never trips it. A reversed encoder (negative speed) trips it the same way. The detector is skipped while a jam release runs (the release ends the full power before the detector can fire), while a jam hold is on, in manual power mode, and in open loop; and (2026-12-07, built, not run) its window restarts while the motor draws `LOST_NOT_WITH_AMPS` 8.0 A or more, because a wheel held by a jam draws the stall current (9 to 10 A) and reads no speed like a dead encoder.

**Jam hold (2026-12-07, built, not run).** `setJamHold(true)`, set by the coordinator when a jam could not be freed: the power is 0 whatever the setpoint, `isReady` and `isInLaunchBand` are false. `startJamRelease` takes an optional coast time (the arm backs off during it).

**Lost mode.** The wheel runs open loop at a fixed power:

> power = base power + (target - base speed) / top speed

with base power 0.40 for base speed 1350 ticks/s and top speed 2200 ticks/s. There is no battery compensation, because the voltage reading is noisy and sags with the other motors. The drivers correct with the speed trim. *Ready* becomes a timer: 2.0 s after the switch. *In the launch band* equals *ready*.

**Recovery (added after Hartland; first seen on the robot on 2026-12-05, once each in the 20:48 and 21:57 TeleOps).** A hub that stops answering for a moment looks the same as a dead encoder. While in lost mode the speed is still read; when it has stayed at 50 percent of the target or more for 1.0 s, closed-loop control resumes. This happens at most 2 times per run, after which lost mode stays for the rest of the run.

**Manual open loop.** An older switch runs the wheel at power = target / top speed and treats it as ready 1.5 s after it is turned on. No control is bound to it at present.

**Reports.** The flywheel says once when it enters lost mode (with the numbers that tripped it) and once when it recovers; the coordinator logs both and raises a screen alert.

## 3. Parameters

| Name | Value |
|---|---|
| Feedforward power | 0.35 |
| Ready fraction | 0.95 |
| Launch band | 0.96 to 1.04 of the target |
| Filter length | 5 readings |
| Encoder sign | +1 |
| Lost detection: command at least / for / speed below | 0.9 / 1.0 s / 50 ticks/s |
| Lost mode: base power / base speed / ready after | 0.40 / 1350 ticks/s / 2.0 s |
| Recovery: speed at least / for / at most | 50 percent of target / 1.0 s / 2 times |
| Open loop top speed / ready after | 2200 ticks/s / 1.5 s |
| Current refresh | 250 ms, and on request (`requestCurrentRead`) |
| Jam release: coast before the reverse | `JAM_COAST_SEC` 0.4 s (the coordinator passes `FLY_JAM_COAST_SEC` 0.8 s when the arm backs off) |
| Encoder not judged lost at / above | `LOST_NOT_WITH_AMPS` 8.0 A |
| Manual power: steady after / speed at least | `MANUAL_STEADY_SEC` 2.5 s / `MANUAL_MIN_SPEED` 200 ticks/s |
| Seeded band adaptation: gain / trim limit / duty time constant | `ADAPT_GAIN` 0.10 per s / `TRIM_MAX` 0.15 / `DUTY_TAU_SEC` 0.6 s (`ADAPT_ENABLED` true) |
| Adaptation held after a target step of more than / for | `ADAPT_HOLD_STEP` 20 ticks/s / `ADAPT_HOLD_SEC` 1.0 s |
| Seeded band (the competition TeleOp's law since 2026-12-06; off everywhere else): ticks per volt / dead volts | 235.2 / 1.56 (12.1 to 12.3 V map only) |
| Seeded band: upper / lower / boost margin / full-power fraction | 0.10 / 0.06 / 0.30 / 0.06 |

## 4. Flywheel position servo

**Purpose.** Hold the flywheel in the position the launch speeds were measured at.

- Two named positions, POLLEN and NECTAR. **Nectar mode (2026-12-05, `Mechanisms.NECTAR_MODE`, default on; ran on the robot from 2026-12-05):** while idle (no launch queued, no salvo running) the element counter decides the load: any sensor reading nectar of either colour (a mixed load too) is a NECTAR load, else POLLEN. The servo follows it, and a NECTAR load adds `NECTAR_SPEED_DELTA` ticks/s to the launch speed (100: the Launch Grid Tuner's nectar pass of 2026-12-05 14:29 gave +60, +120, +100, +100, +100, +100 at its first six spots, so one flat value; the Launch Tuner that was meant to find it was deleted 2026-12-07). A launch request and a salvo keep the decision. The tuning opmodes (those that turn the launch map off or set the speed themselves) are not touched. With the switch off only POLLEN is commanded. **Mixed salvo in the competition TeleOp (2026-12-05, `Mechanisms.MIXED_SALVO_ENABLED`, default on, `setMixedSalvoAllowed(true)` only in the TeleOp; ran on the robot from the 20:13 TeleOp of that day):** when the track sensors CS1 to CS4 read both pollen and nectar steadily for `MIXED_STEADY_SEC` 0.25 (`ElementCounter.sensedLetters`, first out first, CS4 first; a `?` counts as nectar, an arm in the stack means not mixed), the load is launched by `MixedSalvo` instead of one sweep: the idle decision above follows the FIRST element's type (servo and speed for it), the queued launch waits for that speed as before, and the salvo then stops the arm where the type changes, moving the servo and the speed (pollen = the launch speed, nectar = + `NECTAR_SPEED_DELTA`) before it goes on. The salvo starts from the HOLD (no launch-ready move yet). A refusal from `MixedSalvo.start`, or a reading that is still changing at the launch, falls back to the one-sweep salvo with a log line. A reject, a faulted pusher or the end of the opmode cancels it; a stalled flywheel or a failed move counts as a salvo not completed (counts put back). The flywheel and servo are the salvo's while it runs. **Load keeper in the TeleOp (2026-12-05, `subsystems/LoadKeeper`, `Mechanisms.setLoadKeeperAllowed(true)` only in the TeleOp; ran on the robot from the 20:13 TeleOp of that day; the three jobs of the Mixed Salvo Test, from CS1 to CS4 only):** (1) NECTAR WAIT POSITION: a nectar firmly seen (a sensor reads red or blue nectar for `NECTAR_WAIT_CONFIRM_SEC` 0.2, OTHER does not count) moves the arm `NECTAR_WAIT_DEG` 30 forward of the HOLD (never beyond the launch-ready angle of the load) while the robot is idle and no check, re-home, reject or lock has the arm; it goes back to the HOLD when no nectar is sensed and the track reads empty; an arm within 3 deg of the wait angle counts as waiting, one pushed more than 10 off it goes back, and the move starts from the HOLD or up to 20 deg past the wait angle. A launch, a reject, a check, a re-home or a lock drops the wait (the salvo starts from wherever the arm is: a one-sweep salvo still ends at the HOLD plus 400). (2) TRACK FULL BY WIDTH: the sensed load (W_POLLEN 57.5, W_NECTAR 85.1, `?` a pollen) plus one more pollen past `TRACK_CAPACITY_DEG` 270 (a first guess) stops the intake (not while the driver forces it IN or an auto's flower gather holds it IN); four pollen stop it, three pollen do not. (3) AUTO CLEAR of a fourth element that does not fit (the sensed load has four letters and three or more nectars, or two nectars with the fourth not a nectar; NNNN is three nectars and not a problem): after `AUTO_CLEAR_HOLD_SEC` 0.5 of the same reading the feed wheel runs backward `CLEAR_WHEEL_BACK_SEC` 2.0 with the intake stopped, then the wheel stops and the intake runs out `CLEAR_INTAKE_OUT_SEC` 0.10, then the wheel runs forward again; one try per load (reset when the sensors read fewer than four or a salvo starts), a launch or reject drops it. (4) LAUNCH-READY MOVE (`Mechanisms.READY_MOVE_ENABLED`, mixed loads only): at the launch request the steady mixed load is remembered (the arm's own move through the track disturbs the sensors afterwards), and while the launch waits for the flywheel the arm goes forward to `MixedSalvo.launchReadyDeg` of that load (the first element's predicted exit less 30, at most 141, never backward); the salvo starts when the arm has stopped and the flywheel is in its band. Every other salvo starts from the HOLD as before; a launch dropped after the move sends the arm back to the HOLD. (5) FIRM HOLD MOVE (`FIRM_HOLD_ENABLED`, TeleOp only): after a mixed salvo that finished (not one that stalled; `FIRM_HOLD_AFTER_EVERY_SALVO` adds ordinary salvos) the arm goes to the nearest HOLD and again, up to `FIRM_HOLD_TRIES` 3, until it rests within `FIRM_HOLD_TOL_DEG` 1.5 of it, and the pusher check is wanted only then; after a pusher check that leaves the arm more than the tolerance off the HOLD with the track empty (`FIRM_HOLD_AFTER_CHECK`) the same move is made. A launch, reject or fault drops it. Ran in the TeleOp from 2026-12-05 20:13. **Load tracker (2026-12-05, `LoadTracker`; ran in the TeleOp from the 20:48 run of that day):** in the competition TeleOp the load string is no longer the instant CS1 to CS4 reading but a per-element confidence: one signed score per element (first out first), a pollen read adds the elapsed time, a nectar read subtracts it, clamped to +/- `CAP_SEC` 1.0; pollen at +`DECIDE_SEC` 0.15 or more, nectar at -0.15 or less, undecided counted as nectar (the safe side). The element count is the number of occupied sensors (arm excluded, four nectar letters = three) after it has read the same for `COUNT_STEADY_SEC` 0.25; elements are added at the back, removed from the back, and adjacent same-kind letters merge when the sensors show more letters than elements. It is frozen while the arm moves, a launch is queued or a salvo runs, and cleared when a salvo starts. It feeds the mixed-salvo load, the load type, the nectar wait trigger and the auto clear; a launch uses the load only when the count has settled. `LoadTracker.ENABLED` false returns to the instant reading. Replay: the failed 20:13 load read PNP, 27 of 32 labelled loads right against 21 for the instant reading. **Launch gate, safe fallback, flywheel jam recovery (2026-12-05; ran from the 21:29 TeleOp of that day, the jam release in the 21:29 and 21:57 runs):** the 20:48 TeleOp run launched 0.1 to 0.6 s after elements arrived: two nectars went out at the pollen position (the count was unsettled, so the one-sweep fallback followed the first element) and jammed the flywheel, two mixed loads went out as all nectar (undecided counts as nectar), and a pollen-only salvo jammed it too. Now a launch request waits (`LAUNCH_GATE_MAX_SEC` 0.8) until the tracker's count has settled and every element is firm (`LoadTracker.isFirm`: score at least `FIRM_SEC` 0.30 from zero, or tracked `FIRM_AGE_SEC` 0.70 s), and only then fixes the load: a settled count with both kinds is a mixed salvo; anything else is one sweep at the NECTAR position and speed if any nectar was seen (tracker, or the sensors while the count is unsettled), else at the pollen position. The launch timeout starts when the gate ends. The flywheel jam recovery (`FLY_JAM_*`, TeleOp only): full power with the speed under 150 ticks/s for 0.3 s within 2.5 s of being above 800, **and (2026-12-07, built, not run) the motor drawing at least `FLY_JAM_MIN_AMPS` 6.0 A** (a stopped wheel drew 9.0 to 10.3 A in the four jams of 2026-12-05; a wheel that still spins with a dead encoder reads no speed but draws little, and reversing it would be wrong: the encoder-lost test takes that case; [mechanisms.md](mechanisms.md) section 3.6), stops the salvo (the arm stays) and runs `Flywheel.startJamRelease` (power off 0.4 s, then reverse -0.35 for 0.5 s); if the speed is not back to half the setpoint 0.9 s later, one more try at 1.6 times the reverse; then a notice (reject, LB + B). The release ends the full power before the encoder-lost detector (1.0 s) can fire. **Tracker versus sensors (2026-12-05 21:29 run; ran from the 21:57 TeleOp):** both stalls there were a nectar sent at the pollen position because the tracker's order was wrong while the sensors were right (#8: the arm move hid the FRONT element and the tracker dropped the BACK one, PPN against PNP; #20: a phantom nectar at element 2 from a CS2 misread, the tracker frozen during the launch-ready move while the sensors settled to NPPP). Now: a count drop removes the front or back element, whichever fits the letters read; an element whose letter reads the opposite for `FLIP_SEC` 0.3 s is turned round (`FLIP_TO_SEC`); the gate needs `isFirmForLaunch` (firm, tracker running unfrozen `GATE_ACTIVE_SEC` 0.3 s, no contradiction by the sensors), its wait only counts unfrozen time (`LAUNCH_GATE_HARD_SEC` 2.5 overall); a disagreement left at the end of the wait is a warning and the safe one sweep at the nectar position; LAUNCH SUMMARY says `tracker vs sensors agree` or `DISAGREE`. **Faster mixed salvo (2026-12-05; ran from the 21:57 TeleOp of that day):** the 21:29 run's mixed sweep averaged 3.5 s against 1.2 s for a one-sweep; about 80% was arm moves, limited by the 400 deg/s2 acceleration (a 160 deg move peaks near 250 deg/s). `MixedSalvo.FAST_MOVES` gives the salvo's moves their own profile: `MOVE_SPEED_DEG_S` 500, `MOVE_ACCEL_DEG_S2` 1000, `MOVE_MAX_POWER` 0.65 (the 0.45 cap left no room above the feed-forward); the last move ends loosely (`TAIL_TOL_DEG` 6, `TAIL_DONE_SPEED_DEG_S` 120, no waiting to settle at 1 deg) and `FINISH_DEG` is 380 (was 400; the last pollen stop is 353). Expected: about 1 s off a two-group salvo, 0.2 to 0.4 s more from the tail. **Early flip (built 2026-12-05; ran on 2026-12-06 in the Mixed Salvo Tests of 00:38 and 00:53 and the TeleOp of 01:00):** `MixedSalvo.EARLY_FLIP` commands the servo AND the flywheel's next speed together when the arm comes within `EARLY_FLIP_DEG` 4 of a type-change stop (at least 11 deg past the predicted exit), instead of after the arm has stopped and settled (the 21:29 log: 0.2 to 0.3 s settle, then 0.3 to 0.7 s waiting for the servo and the flywheel band). The stall check keeps the group's own speed. The group's logged DIP now includes the coast-down to a lower next speed. **CS4 gate (2026-12-07, built, NOT run; `MixedSalvo.CS4_GATE`, `CS4_GONE_READS` 1, `CS4_CREEP_MAX_DEG` 28, `CS4_CREEP_SPEED_DEG_S` 100):** the 23:15 TeleOp's two nectar-at-pollen-position jams (NPPN #2, PPNP #9) were the early flip firing on the predicted exit angle while CS4 still read the nectar (the elements lag the model when there are gaps in the train). Now the early flip, and so the next group, waits until CS4's last read (`ElementCounter.readSlot`, the raw kind without the 150 ms presence debounce, a fresh read told by `readCount`) is something other than the group's type (empty, the pusher arm or the other type; OTHER counts as still there). If the arm has come to the stop and CS4 still reads the element, it creeps on at 100 deg/s up to 28 deg past the stop and stops where CS4 shows it gone; if the creep ends without that, the salvo goes on as before. Not applied to the last group or without the counter/with the flywheel open loop or encoder lost. Log lines `MIXED SALVO CS4 gate: ...` (creep start, gone, creep ended). **Rulings of 2026-12-05 (user); the load type and PRE-READY ran in the TeleOps from 21:29 that day, the automatic eject after a freed jam ran twice in the 21:29 TeleOp (at 116.7 s and 283.2 s: the jam was freed at the first try and the eject's sweep ran to its end, with 2 and 3 elements held):** (1) the load type (the position servo and the +100 nectar speed) changes only when the load is CONFIDENT: the tracker is firm with at least one element and the track is full (width stop, or 4 elements) or an aim lock is held (the driver's target lock, a Hive Dash; `Mechanisms.setAimLockHeld`); a launch request still fixes it at the gate (`LOAD_TYPE_CONFIDENT_ONLY`). (2) PRE-READY: in the same situation (from 2026-12-07 on a full track only, not for an aim lock alone: [mechanisms.md](mechanisms.md) section 3.3) the arm goes to the load's launch-ready angle by itself (`MixedSalvo.launchReadyDeg`, at most 141 deg), and back to the HOLD 0.6 s after the situation ends unless a launch or another job takes the arm (`PRE_READY_*`; the load keeper's nectar wait is dropped while it holds the arm). This is separate from `LAUNCH_READY_IN_TELEOP`, which stays false. (3) After a flywheel jam is freed, an automatic eject clears what the salvo did not launch (`FLY_JAM_AUTO_EJECT`; not after a give-up). (4) `FIRM_HOLD_TOL_DEG` is 2.0. (5) The TeleOp's drive lock cap is a 6.0 s backstop (the lock ends with the sweep, which the pusher bounds). Logs: one `LAUNCH SUMMARY` line per launch (kind, load, tracker kinds, sensors, CS5 order, gate wait, servo, setpoint, sweep time, lowest flywheel speed, what is left, outcome) and 12 new sample columns (`fly_pos,load_type,trk,trk_kinds,trk_state,gate,fly_jam,eject,mixed,pre_ready,keeper,aim_lock`).
- Nothing is commanded when the object is built: the servo's position is unknown until the first command.
- Who commands POLLEN first:
  - the autos and the tuning opmodes, when their mechanisms are built at INIT;
  - the competition TeleOp, at Start (nothing may move in its INIT, rule G403);
  - as a safety net, the first mechanisms update if nothing has.
- With no feedback, "in place" is a timer from the last command: 0.10 s for a move to POLLEN, 0.25 s for a move to NECTAR, and the longer one for the first command. A launch waits for it.
- If the servo is not configured, the robot runs without it.

| Name | Value |
|---|---|
| POLLEN position | 0.45 |
| NECTAR position | 0.30 |
| Travel to POLLEN / to NECTAR | 0.10 / 0.25 s |

**Status:** added after Hartland; the hold has run on the robot since 2026-11-17, the Novi Qualifier included, and the switching between POLLEN and NECTAR since 2026-12-05 (nectar mode, above).

## 5. Launch map (speed from distance)

**Purpose.** The flywheel speed for a launch from a given distance to the hive cell. The hood is fixed, so distance is the main input (the 2-D launch grid shows that where the robot stands matters too). **This table is at the OLD launch angle** (measured 2026-11-01, before the angle change of 2026-12-04) and is a fallback only: at the present angle the grid's speeds are 40 to 100 ticks/s higher between 26 and 52 in (1385 to 1410 at 26 to 40 in, 1435 to 1474 at 43 to 51 in).

**Rule.** Linear interpolation between measured points; the first and last speeds are held outside the table.

| Distance to the cell (in) | Speed (ticks/s) |
|---|---|
| 28.6 | 1325 |
| 32.0 | 1350 |
| 35.8 | 1350 |
| 42.3 | 1350 |
| 46.7 | 1375 |
| 62.0 | 1450 |
| 82.2 | 1650 |

Measured 2026-11-01 with a charged battery and real pollen, four-element salvos, at one cell. To a first approximation the speed depends only on distance, so the table serves all four cells. Distance is from the robot's origin to the cell point.

- The operator's speed trim is added on top of the table's speed.
- If the table were empty, the coordinator would fall back to a manual setpoint of 1350 ticks/s.

The two-dimensional launch grid (speed and aim per field position, [aiming.md](aiming.md) section 4) takes this table's place wherever it is switched on: from Start in the competition TeleOp since 2026-11-18 and in the shown autos since 2026-11-19 to 21. This table still gives the speed where the grid is off: backup mode, and the bring-ups that leave the coordinator's launch map on. The Launch Grid Tuner, Launch Trim, Shot Consistency Test and Intake Count Study switch it off and set the speed themselves (the Launch Grid Tuner starts a spot from this table's speed). No auto uses the table: the Cybugs and Primary autos, which kept it, were deleted on 2026-12-07.

- **Pre-ready release timer and loose group stops (2026-12-05; ran once, in the TeleOp of 2026-12-06 01:00).** `Mechanisms` no longer lets the PRE-READY release timer (`preOffClock`, `PRE_READY_RELEASE_SEC` 0.6) run while the arm is moving to the ready angle: it ran for the whole 1.1 to 1.4 s move and released the arm the moment it arrived (12 of 18 in the 22:00 log), so the arm went back to the HOLD and the gate waited for the frozen tracker; now the 0.6 s counts from the arrival, and the "PRE-READY move done" line says why the load was no longer wanted (confident, aim lock, full track). `MixedSalvo.LOOSE_STOPS` (default true): the stop between two groups ends within `STOP_TOL_DEG` 5 and slower than `STOP_DONE_SPEED_DEG_S` 100 instead of settling at 1 deg (group 1 took 0.97 s for 44 deg in the 22:00 log, the profile needs 0.45 s); the next group still waits for the servo and the flywheel band.
