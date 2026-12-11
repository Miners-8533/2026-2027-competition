# Competition TeleOp

`TeleOp - Competition`: the driver-controlled period. A driver (gamepad 1) moves the chassis; an operator (gamepad 2) looks after the mechanisms. Most of what happens is automatic, and this page says what.

Building blocks: [drive.md](drive.md), [mechanisms.md](mechanisms.md), [aiming.md](aiming.md), [dashes.md](dashes.md), [motion.md](motion.md) (hold position).

## 1. INIT

Everything is built during INIT. **Nothing is driven**: no motor, no servo. Only the Pinpoint and the slot count are read.

With CS5 switched on (it is OFF from 2026-12-06, the user; [element-counting.md](element-counting.md)), the CS5 held count starts from the count the last opmode saved, when that is no more than 300 s old, and from 0 otherwise ([element-counting.md](element-counting.md) section 2.5). The TeleOp saves its count on every loop.

### 1.1 Start pose

1. If a pose was saved in the last 30 s (300 s until 2026-12-10, user) (by an auto, or by a TeleOp that was stopped), take the alliance from it and **adopt** the Pinpoint's own pose ([drive.md](drive.md)). The robot may be anywhere.
2. Otherwise **reset and seed** the default start for the alliance: blue (-63.4, 16.0, 0 deg), back against the rear wall; red (63.4, -16.0, 180 deg), back against the audience wall. The robot must be on that spot and still from INIT until Start.

The x of the default start is computed from the wall position and the robot's origin-to-back distance.

### 1.2 Controls during INIT (gamepad 1)

| Control | Effect |
|---|---|
| D-pad right / left | choose BLUE / RED. Only when no saved pose is in use; a saved pose fixes the alliance |
| D-pad up | discard what the last opmode saved: the pose (the default start is used, and the alliance choice then works), the remembered aims that went with it, and the CS5 held count (it starts at 0) |

Changing the alliance or discarding the saved pose re-seeds the position on the device at once, without recalibrating its IMU.

### 1.3 INIT screen

It reports: where the start pose came from and how old a saved pose is; the Pinpoint pose and whether it is acceptable; which mechanisms were found; the remembered aims, when they were continued; the CS5 held count it will start with, its load order ([element-counting.md](element-counting.md) section 2.8) and how old the save is; that the ramp position is unknown; what the flywheel position servo will do; the FULL mode (COUNT ONLY unless the code was changed); that the launch speed and aim come from the 2-D launch grid; whether the slot count is reading; whether both gamepads are assigned; and a warning if no hub is registered.

The pose is **acceptable** when, after an adoption, the device reports READY, or, after a seed, the pose is within 1.5 in and 3 deg of the start pose and the seed was confirmed. After an adoption, a difference of more than 3 in or 5 deg from the saved pose is flagged for the drivers to check.

### 1.4 At Start

In this order: stow the ramp; command the flywheel position to POLLEN; set the target cell to the one nearest the start; switch on "target follows the pose", "intake always on" and "flywheel runs from Start"; allow the FULL actions only if `FULL_AUTO` was set in the code (it is false: COUNT ONLY); turn on the 2-D launch grid. The setup is logged: profile, alliance, start pose, mechanisms found, FULL mode, gamepad assignment, and the launch grid line.

## 2. Controls

Neither controller uses Start or Back. The driver's stick buttons are unused. Anything risky needs a second button held.

### 2.1 Driver (gamepad 1)

| Control | Effect |
|---|---|
| Left stick | drive, field-oriented: up is away from the driver, right is the driver's right |
| Right stick X | turn |
| Left trigger (hold) | precision: translation and turn scaled to 30 percent |
| A | launch a salvo. Also cancels a running reject |
| Right bumper (hold) | target lock |
| Left bumper + right stick X, while locked | nudge the aim, up to 15 deg either way |
| D-pad left / right (hold) | Hive Dash to the cell on the driver's left / right |
| D-pad up / down (hold) | Park Dash to the park corner on the driver's left / right |
| B, gamepad 1 (press, instant) | WALL SNAP: a face squared on a wall; heading to the nearest 90, the coordinate across the touched wall(s) set (section 9; 2026-12-10 late, built, not run) |
| Left bumper + right trigger (hold 1 s) | reseed the pose to the default start |
| Left bumper + X (hold 1 s) | enter backup mode |

### 2.2 Operator (gamepad 2)

| Control | Effect |
|---|---|
| Left trigger (hold) | intake OUT |
| Right trigger (hold) | unlock a locked pusher and keep the intake IN through a FULL sequence |
| Left bumper + B | reject. Also cancels a queued launch or a running salvo |
| Left bumper + A | EJECT (first called the clear sweep): one full sweep at the nectar servo position and the nectar speed from the launch map, whatever the sensors read (the track is emptied without driving backwards). Same path as a launch, but never held back by the flywheel: lost, open loop or given up on a jam it goes at once, otherwise it waits for the band at most 1.5 s and then goes at whatever speed there is; not blocked in a no-shot zone; refused without nectar mode, the launch map or the position servo (2026-12-05; used three times in the 21:29 TeleOp of that day) |
| X | deploy the ramp |
| Y | stow the ramp, at once |
| Left bumper + Y | pusher calibration sweep; again to stop it. (Refused from 2026-11-19 to 2026-11-21 while `Mechanisms.PUSHER_CHECK_ENABLED` was false; on again with the new CS4.) |
| Right bumper | auto-launch on / off (off at Start) |
| D-pad left / right | report: the last salvo landed LEFT / RIGHT |
| D-pad down / up | report: the last salvo landed LOW / HIGH |
| Left bumper + D-pad left or right | clear the remembered aim of the last-launched cell |
| Left bumper + D-pad up or down | clear the speed trim |

There is no control for the intake (always in), the flywheel (always running), the target cell (always the nearer one), or the pusher lock.

## 3. Driving

**Field-oriented.** The stick is interpreted in the field frame using the direction the alliance's drivers face (blue -90 deg, red +90 deg), then rotated into the robot frame by the current heading. Turn stick power is scaled by 0.5. Precision mode scales translation and turn by a further 0.30.

**Who commands the chassis.** Each loop the translation and the turn are decided separately, later rows overriding earlier ones.

| Priority (low to high) | Translation | Turn |
|---|---|---|
| 1 | the driver's stick | the driver's turn stick |
| 2 | a Hive Dash that is driving | the Hive Dash, until the lock takes over |
| 3 | a Park Dash that is driving | the Park Dash |
| 4 | zero, inside an auto-launch zone | the target lock, whenever it is on |
| 5 | zero, during the drive hold of a salvo | |
| 6 | hold position, when active | hold position, only when the lock is off |

## 4. Target lock

The lock is on while any of these holds, and never in backup mode:

- the driver holds the right bumper;
- a Hive Dash asks for it;
- (switched off) the robot is full by the slot count.

While on, the robot aims at the current target cell as in [aiming.md](aiming.md), using the far-cell extra for that cell and the operator's remembered correction for it. The driver's turn stick only nudges, and only with the left bumper held.

Log lines mark the lock coming on (and why), becoming aligned, and going off.

## 5. Launching

There are four ways a salvo is requested. Each logs a full aim line: pose, cell, distance, bearing, predicted miss, setpoint and trim, lock state, the remembered correction, and what the launch grid, the formula aim and the launch map say.

1. **Driver A.** Launches at once, with any number of elements, locked or not. If the lock is on but not yet aligned, the launch **waits** for aligned, at most 1.5 s; it is dropped if the lock is released or the time passes. **Getting ready while aligning (2026-12-09, user; `LAUNCH_READIES_WHILE_ALIGNING`; ran from 2026-12-09 19:01, hub clock, build 727b33f: 5 held launches in that day's TeleOp logs and 5 on 2026-12-10):** the waiting launch is handed to the coordinator at the press with its **start held** (`Mechanisms.requestLaunchHeld`), so the launch gate or the pollen-only flag, the servo, the flywheel's band and a mixed salvo's ready move happen while the robot turns; at aligned only the start is released (`releaseLaunchStart`); a dropped wait drops the launch (`cancelHeldLaunch`). Before, nothing started until aligned: in the TeleOps of 2026-12-08 evening 85 of 218 launches waited for the lock (24 s), 45 of them then waited on the gate too (about 11 s that could overlap). A second press while held changes nothing (50 second presses during the wait in the TeleOps of 2026-12-05 to 12-08, a median 0.21 s after the first). The screen still says WAITING FOR AIM. See [mechanisms.md](mechanisms.md) section 3 for the load being fixed again during the hold. A launch from a no-shot zone of the launch grid is refused ([aiming.md](aiming.md) section 4.3). **Every press counts:** a press while a salvo is running is ignored, and a press after it has ended starts another salvo, whatever is held. **Except a press on a surely empty track just after a salvo (2026-12-10, user; `Mechanisms.EMPTY_PRESS_GUARD`, built, not run):** within `EMPTY_PRESS_WINDOW_SEC` (1.0 s) of a cleanly finished salvo, the press is ignored when the beam break saw nothing enter since that salvo started and no track sensor has read an element since it ended (the pollen-only flag's reads: clear of the arm, above its faint floor). The screen's notice says `Launch press ignored: the track is empty.`; the log `COMMAND launch IGNORED (empty press guard): ...`. Without a beam reading, after a give-up or failed salvo, or after the window, the press counts as before. Why: at Novi 100 of 217 salvos started within 1 s of the previous one ending, most of them empty, and each held the drive (about 4.6 s a match while the driver was steering). The autos never use it (they always launch).
2. **Hive Dash**, on arrival ([dashes.md](dashes.md)).
3. **Auto-launch**, when armed (section 6).
4. From a FULL robot, by way of auto-launch being armed (section 7). With CS5 switched off, as it was from 2026-11-20 to 2026-12-03 ([element-counting.md](element-counting.md)), the robot is never FULL and this way never happens; it was on from 2026-12-03 to 2026-12-06 and is off again since (the user dropped CS5 as a count), so this way does not happen now.

> **Seen at the Novi Qualifier (2026-11-21).** The driver presses A several times for one launch, so 5 to 15 salvos a match were second salvos that started 0.1 to 0.2 s after the first had ended. Each holds the drive for the sweep again (about 0.85 s from HOLD, 0.65 s from launch-ready), and in about two thirds of them the driver was already at full stick. By the flywheel's speed about half of them launched nothing and about a quarter launched a leftover element. Nothing was changed for it.

What happens after the request is the coordinator's queued launch ([mechanisms.md](mechanisms.md)).

**A nectar load's speed (2026-12-09 late, user; `NECTAR_DELTA_BY_DISTANCE` true; in the TeleOp of 2026-12-10 01:47, hub clock, build 1f77514).** The TeleOp calls `Mechanisms.setNectarDeltaByDistance`: a nectar load, and a nectar element of a mixed salvo, is launched at the grid's pollen speed plus 18.5 + 2.21 x the distance to the cell in inches, kept between 60 and 200 ticks/s, instead of the flat +100 ([aiming.md](aiming.md) section 4.1; [mechanisms.md](mechanisms.md) section 2). The autos keep +100.

### 5.1 Operator reports

After a salvo the operator can report where it landed, as seen from behind the robot. A report applies to the cell of the **last launch**.

| Report | Effect |
|---|---|
| Landed LEFT | that cell's remembered aim turns 3 deg clockwise |
| Landed RIGHT | that cell's remembered aim turns 3 deg counterclockwise |
| Landed LOW | speed trim +10 ticks/s |
| Landed HIGH | speed trim -10 ticks/s |

- The remembered aim is kept per cell, limited to 10 deg either way, used by every later lock on that cell, and cleared for all cells by a driver reseed (it was correcting the drift of the old pose). This is the team's chosen answer to drift, which cannot be predicted in a match.
- **The remembered aims are saved on every loop beside the pose** (built 2026-11-17; restarted TeleOps continued with them 20 times from 2026-11-17 to 2026-12-01). A TeleOp that is restarted in a match and adopts the device's pose starts with them, because they correct that pose. They are not continued when the pose is reseeded or discarded, or after an auto, which drops them. They stop being saved in backup mode.
- The speed trim is one value shared by all cells.
- Every report is logged together with the aim line of the launch it refers to.

## 6. Auto-launch

**Armed** when the operator has switched it on, or when the robot is FULL in FULL AUTO mode. Never in backup mode.

While armed and the target lock is on:

1. Nothing happens if the robot reads empty: the higher of the CS5 entry count and the slot count (CS1 to CS4) is 0 (`Mechanisms.getHeldEstimate`). While CS5 is switched off (since 2026-12-06) that is the slot count alone. When neither count is reading, the robot is taken to hold something and the launch goes ahead.
2. When the robot enters the launch zone of the locked cell, the driver's translation is ignored and the chassis stops.
3. Once the lock is aligned and the robot has been slower than 4 in/s for 0.15 s, one salvo is requested.
4. If that has not happened 2.5 s after entering the zone, auto-launch gives up for this lock and the driver has the robot back.
5. It acts at most once per lock. Releasing the lock re-arms it.

## 7. FULL AUTO and COUNT ONLY

**FULL in this section is the CS5 entry FULL, which is never declared while CS5 is off (from 2026-12-06).** What full means now, and what acts on it in the TeleOp (the intake stop by width, the pre-ready move), is in [load.md](load.md); auto-launch when full has no source and is not to be actioned yet (the user, 2026-12-06).

Not chosen at INIT any more (removed 2026-11-18, user): the TeleOp always runs COUNT ONLY. `TeleOpCompetition.FULL_AUTO` (false) turns FULL AUTO on, in the code or on the Dashboard before Start; it is not switchable after Start.

| | FULL AUTO | COUNT ONLY |
|---|---|---|
| Entry count shown and logged | yes | yes |
| FULL sequence (intake, pusher lock) | yes ([mechanisms.md](mechanisms.md)) | no; the CS5 FULL does not touch the intake |
| Intake stop while the track is full by CS1 to CS4 (the load keeper, since 2026-12-05; [load.md](load.md)) | yes | yes |
| Auto-launch armed by FULL | yes | no |
| Operator's own auto-launch toggle | works | works |

COUNT ONLY reproduced how the robot behaved at Hartland until 2026-12-05. Since then the load keeper stops the intake while the track is full, in either mode, so the intake is no longer IN the whole time. The INIT screen, the `SETUP CS5 FULL mode` log line and the screen's small `COUNT ONLY (no CS5 FULL sequence)` line say so (worded 2026-12-07; before, they read "nothing acts on FULL"); the INIT screen and the log line also say whether the stop on a full track is switched on (`LoadKeeper.ENABLED` and `CAPACITY_STOP_ENABLED`).

### 7.1 Manual load control (2026-12-09 late, user; ran 2026-12-10 00:19 and 01:47, hub clock, builds ab41d8b and 1f77514)

`TeleOpCompetition.MANUAL_LOAD_CONTROL` (true) calls `Mechanisms.setManualLoadControl`. The user: get rid of the fifth-element outtake and rely on the drive team's manual control; the pusher stays at HOLD until a launch is commanded; the intake always runs unless the operator outtakes; the feed wheel runs forward when the intake runs forward and is stopped while the intake runs out. While it is on (the TeleOp; since 2026-12-10 the Solo, Solo Hat Trick and Daryl autos set it too, `AutonSolo.TELEOP_LOAD_CONTROL` and `DuoAutos.D_TELEOP_LOAD_CONTROL`, where it governs the feed wheel and the autos make no launch-ready request; Blaser's Gambit does not):

- **No fifth-element outtake** (`BEAM_FIFTH_OUTTAKE_ENABLED` is not acted on).
- **The load keeper does nothing** ([load.md](load.md)): no nectar wait position, no intake stop by the full rule or by width, no automatic clear of a fourth element. The table above (intake stop while full) does not apply.
- **The intake is IN** unless the operator's left trigger, a reject (LB + B) or an eject (LB + A) runs it OUT; a manual calibration sweep (LB + Y) still stops it while it runs.
- **The feed wheel runs forward exactly while the intake runs IN** and stands still otherwise: no full-track stop or slow bias, no backward run with the outtake.
- **The arm stays at HOLD until a launch is commanded:** no nectar wait position (the load keeper's) and no pre-ready move. The pusher checks stay (after a salvo once the track is empty, and at Start when the zero is unverified), as do the operator's calibration sweep (LB + Y), the firm HOLD move after a mixed salvo and the reject (the user, 2026-12-09 late: "I do want the pusher check and calibrations to still happen"). A flywheel jam during a salvo can still end in its automatic eject.

Full detection still runs and is still shown and logged (the FULL warning, the load type); nothing above acts on it.

## 8. Automatic motion control around a salvo

**Drive hold during the sweep.** From the start of a salvo until the pusher has turned 360 deg past the HOLD it started from (about 1.0 to 1.3 s):

- the driver's translation is ignored;
- hold position brakes the robot and then holds its pose, and the sticks do not cancel it;
- the turn is not affected, so the lock and the nudge keep working;
- a fail-safe releases it after 6 s, so a sweep that never ends cannot hold the driver. It is a backstop only: the hold ends by itself when the sweep ends, and the pusher bounds the sweep (a salvo gives up after about 3 s, a jam after about 2.4 s). It was 2 s until 2026-12-05; a mixed salvo takes 2.0 to 3.4 s, and at 2 s the hold was released in the middle of 10 of the 16 mixed salvos of that day's 20:48 run;
- it does not apply while a launch is only queued, nor in backup mode.

Reason: salvos fired while moving shifted the robot several inches during the launch, which is several degrees of aim. This is a build-time switch, currently on. A log line records how long it lasted, how far the robot moved and how hard the driver pushed.

**Hold position.** Wanted while a launch is queued or a salvo runs, or while a Park Dash is parked. Cancelled by the driver moving a stick (the turn stick counts only when the lock is off), by a dash driving, by a Pinpoint fault and in backup mode. It holds the heading too when the lock is off. See [motion.md](motion.md).

## 9. Reseed

Holding the driver's left bumper and right trigger for 1 s sets the pose to the alliance's default start pose. The robot should be on that spot. It also clears every remembered aim. The screen counts the hold down. It is the fix for a drifted pose or a wrong heading. Not available in backup mode.

**Wall snap (2026-12-10 late, the user: "square the bot on the wall in any orientation ... snap to the nearest 90 and know the x or y depending on the wall touched", any side; built, not run).** The driver squares ANY face (front, back, left, right) flat on a perimeter wall, or two faces into a corner, and presses B on gamepad 1: instant (`WALL_SNAP_HOLD_SEC` 0 since the same night, the user; it was a 0.5 s hold). `drive/WallSnap`:
- The heading snaps to the nearest multiple of 90 deg; refused beyond `MAX_HEADING_ERR_DEG` (35) from one.
- The face pointing at each wall follows from the snapped heading. A wall counts as touched when the pose puts that face within `MAX_GAP_IN` (10 in) of it; the coordinate across it becomes the wall (`FieldGeometry.HALF_IN`, 71) less the origin's distance to that face (ChassisProfile, ROBOT_1: back 7.598, front 9.88, sides 6.85 in). The coordinate along the wall is kept; in a corner both are set.
- No wall that close: refused, nothing changes (the hive and the flower stands are not walls). Refused in backup mode.
- On a snap the remembered aims of every cell are cleared, as a reseed does. The screen shows the result for 5 s; the log has a `WALL SNAP` line with the pose before and after (or the refusal).
- The face distances are CAD (the back one is checked by every start; the sides by the drift test's corner; the front never squared). Check: right after a fresh start, square each face on a wall and snap: the corrections in the `WALL SNAP` lines are each face's error.

## 10. Backup mode

For when the pose or heading cannot be trusted. **One way: it lasts until the opmode ends.**

**Entered** by the driver holding left bumper + X for 1 s, or automatically when the Pinpoint has reported a fault status, or thrown a read error, for 0.5 s. A shorter fault is logged as a blip and nothing changes.

**Effects.**

- Drive becomes robot-oriented: stick up is the robot's front.
- No target lock, no dashes, no auto-launch, no reseed, no drive hold, no hold position.
- The pose is no longer read or saved.
- The flywheel speed is the launch map's speed for a fixed 42 in plus the speed trim. The driver drives to that distance to launch.
- The screen shows BACKUP MODE in red.

## 11. Driver screen

Two screens, switched by a Dashboard value: the **match screen** (default) and a **verbose screen** with every value and the full mechanism readout, for the pit.

The match screen uses the Driver Station's HTML display mode, which is the only mode that formats text. It has about 15 lines of about 36 characters, and nothing may wrap. From the top:

| Line | Content |
|---|---|
| Alerts | at most three, red first. Blank when all is well |
| Alliance | `BLUE` or `RED`, the largest text, in the alliance color |
| Flywheel and count | `READY` (green), `SPIN UP` or `SLOWING` (yellow), `NO FLY` (red); then `N HELD` (since 2026-12-07, in the TeleOp builds from 23:15 that day, hub clock: the length of the load the tracker holds, white when firm; `~N HELD` in yellow while the tracker settles, a salvo runs or it has been frozen over 4 s), green when the robot is full (one more pollen would not fit, [load.md](load.md) section 5.4: the same answer that stops the intake, so a load that is full with three elements is green too; from 2026-12-07, in the TeleOp builds from 2026-12-07 22:16, hub clock), or `? HELD` in yellow when the count is not reading |
| Activity | only when there is one (below) |
| Target | `REAR 36 in` or `AUDIENCE 34 in`; `FIXED 42 in` in backup mode |
| Pose | x, y, heading |
| Small lines | `N SHOT`; `PUSHER LOCKED`; `COUNT ONLY`; the speed trim when not zero; `aim REAR +3  AUD -6 deg`, the remembered aim of each of the alliance's cells, while either is not zero (built 2026-11-17; in every TeleOp build since, the logs do not show the screen) |

- `READY` means the flywheel is in the launch band.
- `N HELD` is the count in use: from 2026-12-07 (user; in the TeleOp builds from 23:15 that day, hub clock) the number of letters of the load the tracker holds (`Mechanisms.getDriverCount`; a small line `load PNPP` under the pose shows them, `?` for an undecided element), because the raw slot count read a full four as 1 to 3 (TeleOp 2026-12-07 22:52: 42 % right while FULL by fit); before that the slot count (CS1 to CS4) from 2026-12-06 (the user dropped CS5 as a count; [element-counting.md](element-counting.md)); it was the CS5 entry count from 2026-11-15.
- `DRIVE HELD` during a mixed salvo ends when the last element has left, about a third of a second before the arm ends its travel (2026-12-06, the user; `Mechanisms.DRIVE_HOLD_ENDS_AT_LAST_ELEMENT`; in the TeleOp builds from 2026-12-07 22:16, hub clock). A one-sweep salvo is unchanged.

**Activity**, first match wins: `DASH: REAR` / `DASH: AUDIENCE`, `DASH: AIMING`, `DASH: LAUNCHING`; `PARK DASH`, `PARKED`; `LAUNCHING`; `WAITING FOR AIM`; `REJECTING`; `LOCKING`, `LOCK ALIGNED` (green).

**Alerts.**

| Color | Alerts |
|---|---|
| Red | `BACKUP MODE`, `PINPOINT FAULT`, `DRIVE WHEEL LB?` (a wheel drawing too little current), `FLYWHEEL LOST`, `FLY OPEN LOOP`, `PUSHER STALLED`, `PUSHER NOT CALIBRATED`, `PUSHER JAMMED` |
| Largest red text, above the alerts | `NO SHOT` with `LAUNCH BLOCKED: MOVE`: the robot stands in a no-shot zone of the launch grid and the launch is refused (2026-11-19) |
| Yellow | `BACKUP IN 0.6 s` and `RESEED IN 0.4 s` (hold countdowns), `DASH REFUSED`, `PARK DASH REFUSED`, `CS5 NOT ANSWERING` (only while CS5 is the count, `Mechanisms.COUNT_BY_ENTRIES`: it cannot appear now that this is false), `PUSHER ZERO?`, `OPPONENT NECTAR: REJECT`, `COUNTER NOT READING`, `COUNTER OVERRIDE` (the counter is ignored by an override; `Mechanisms.toggleCounterOverride` has no caller now, so it cannot appear), `LAUNCH MAP EMPTY`, any current notice (cut to 26 characters), `CHECK ROBOT (verbose)` for a warning with no alert of its own |
| Cyan | `DRIVE HELD`, the FULL sequence step, `AUTO-LAUNCH ARMED` |

The alerts are chosen from the coordinator's warning **codes**, not their wording. Five warnings are deliberately not shown: the Full warning (the count line already turns green), stow waiting, zero not verified yet, the coordinator's own backup warning, and the ramp not being configured (the ramp is not on this screen).

The controllers have no rumble, so every signal to the drivers is on this screen.

## 12. Loop order

Each loop, in this order:

1. Read the pose (unless in backup mode) and watch for a Pinpoint fault; save the pose.
2. Read the driver's sticks.
3. Update the Park Dash, then the Hive Dash; apply the Hive Dash's cell override and launch distance.
4. Decide the target lock and compute its turn; run auto-launch.
5. Decide the drive hold; update hold position.
6. Send the drive command.
7. Handle the hold chords (backup, reseed).
8. Read the operator's controls and the driver's launch; request launches, rejects, ramp moves.
9. Update the mechanisms.
10. Give the run log its tick; draw the screen.

On stop: stop the drive, then stop all mechanisms (not a final mechanisms update).

## 13. Logging

Kind TELEOP ([logging.md](logging.md)). Sample columns: pose; the driver's stick; the drive command; drive mode (field, robot or backup); lock error; the coordinator's columns; the four wheel currents; the launch grid's zone, speed and residual; the Pinpoint's own state (`pp_*`, [logging.md](logging.md) section 1.5, in the TeleOp logs from 2026-12-07 22:16, hub clock). A crash is written to the log before it is re-thrown.

## 14. Parameters

| Name | Value |
|---|---|
| Saved pose freshness | 30 s (300 s until 2026-12-10) |
| Default start y / heading (blue) | 16.0 in / 0 deg |
| Driver forward direction: blue / red | -90 deg / +90 deg |
| Turn scale / precision scale | 0.5 / 0.30 |
| Trigger threshold | 0.3 |
| Launch waits for aligned, at most | 1.5 s |
| Report: aim step / aim limit / speed step | 3 deg / 10 deg / 10 ticks/s |
| Reseed hold / backup hold | 1.0 s / 1.0 s |
| Wall snap hold / gap / heading limit | 0 (instant) / 10 in / 35 deg |
| Backup: Pinpoint fault for / fixed distance | 0.5 s / 42 in |
| Drive hold during the sweep / fail-safe | on / 6.0 s (2.0 s until 2026-12-05) |
| Auto-launch armed by FULL (`AUTO_LAUNCH_WHEN_FULL`) | on; with CS5 off nothing declares the CS5 FULL, so it never arms (section 7) |
| Automatic lock when full (slot count) | off |
| Manual load control (`MANUAL_LOAD_CONTROL`) | on (section 7.1) |
| Nectar speed by distance (`NECTAR_DELTA_BY_DISTANCE`) | on: 18.5 + 2.21 x in, 60 to 200 ticks/s (section 5) |
| Launch data (`LAUNCH_MAPS_1D`) | false: the 2-D launch grid (true from 2026-12-08 to 2026-12-09: the 1-D maps) |
| Sample period | 100 ms |

## 15. Status

Used at Hartland: field-oriented drive, the lock on the right bumper, launch waiting for aligned, the operator's auto-launch, the reports, hold position, backup mode, reseed, the match screen, the Pinpoint adoption. In the build at Hartland but not pressed in any match there: the dashes (no dash is in the event's TeleOp logs). Added after Hartland: the drive hold during the sweep (run in practice, not at speed), FULL AUTO with its auto-launch arming (the present sequence has not run), COUNT ONLY, the launch grid switch. **At the Novi Qualifier (2026-11-21, on `integration`):** the 2-D launch grid from Start with its no-shot block, the drive hold during the sweep, hold position and COUNT ONLY ran in every match; the launch-ready lock ran in the first two and is off since; no Hive Dash or Park Dash was started; CS5 was switched off, so the screen showed `? HELD`.
