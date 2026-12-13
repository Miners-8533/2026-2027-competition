# Drive base and localization

The lowest layer that moves the robot and knows where it is. Everything above it (the TeleOp, the autos, the dashes, the aim) reads one pose per loop from here and sends one drive command per loop to here.

Hardware: [robot_design/chassis.md](../robot_design/chassis.md). Frames: [field.md](field.md).

## 1. Chassis profile

**Purpose.** One build runs on every chassis the team has. Everything that differs between chassis is a named profile, chosen automatically from the identity of the Control Hub.

**A profile holds:** the drive motor directions (left side, right side); the two odometry pod directions and offsets; the footprint (depth, width, origin distance from the back edge); the intake, flywheel and pusher motor directions; the four ramp servo positions (stowed and deployed, left and right).

**Selection rules.**

1. Read the hub's hardware serial and its Android id.
2. If either matches an id registered to a profile, use that profile.
3. If no profile has any id registered at all (first-time setup), use the default profile and report "no hub registered yet" on INIT screens.
4. Otherwise stop the opmode with an error that lists the hub's ids. A known robot must never run with another chassis's directions.

Only `ROBOT_1` has ids registered, so rule 4 is in force for every other hub.

**The profiles.** `PROTOTYPE` and `DRAFT_1` are earlier drive bases with no mechanisms tuned; they have no hub registered.

| | `PROTOTYPE` | `DRAFT_1` | `ROBOT_1` |
|---|---|---|---|
| Hub ids | none | none | registered |
| Drive motors, left / right | FORWARD / REVERSE | REVERSE / FORWARD | REVERSE / FORWARD |
| X pod / Y pod direction | REVERSED / REVERSED | FORWARD / FORWARD | FORWARD / REVERSED |
| Pod offsets, x / y (mm) | -55.0 / -75.6 | -55.0 / -75.6 (the prototype's, never tuned here) | -133.7 / 9.5 |
| Footprint, depth x width (in) | 18 x 14 | 18 x 14 (assumed) | 17.48 x 13.70 |
| Origin from the back edge | half the depth | half the depth | 7.598 in |
| Intake / flywheel / pusher motor | REVERSE / REVERSE / FORWARD | REVERSE / REVERSE / FORWARD | FORWARD / REVERSE / FORWARD |
| Ramp servo positions | not set | not set | set ([robot_design/](../robot_design/mechanisms.md)) |

- The default profile of rule 3 is `DRAFT_1`.
- The hub's hardware serial is the Android build serial, ignored when it is empty or reads `unknown`. The Android id is the system's secure Android id. Ids are compared without regard to case.
- A profile still carries a direction for the second flywheel motor, which was removed from the robot. It is FORWARD in all three.

## 2. Mecanum drive

**Purpose.** Turn one robot-frame command into four wheel powers, and own the localizer.

**Command.** Three numbers from -1 to 1: forward, left, and counterclockwise turn. This is an open-loop power command; there is no wheel speed control.

**Mixing.** As in [robot_design/chassis.md](../robot_design/chassis.md): left front = f - l - t, left back = f + l - t, right back = f - l + t, right front = f + l + t. If the largest magnitude exceeds 1, all four are divided by it. A global power scale (default 1.0) multiplies the result.

**Hub write saving.** Each motor write blocks the loop for a few milliseconds, so a wheel power is sent only when it matters:

| Rule | Value |
|---|---|
| Skip a power within this of the last one sent to that wheel | 0.01 |
| Always send a stop (zero after non-zero) | yes |
| Re-send at least this often even if unchanged | every 200 ms |

**Other behavior.**

- All hubs are put in automatic bulk-read mode when the drive is built.
- The drive remembers the last command it was given, for the run log.
- The drive is built in one of two ways: *reset and seed* (the autos and test opmodes) or *adopt* (the TeleOp after an auto). See section 4.

## 3. Drive wheel check

**Purpose.** Notice a drive wheel that is not loaded (a broken or slipping belt). Added after a belt broke in a match and nothing on the robot showed it.

**Sampling.** Every 100 ms, read the motor current of **one** wheel, taking the wheels in turn and skipping any wheel commanded below 0.3 power. A robot standing still is never read. Each read costs 2 to 3 ms.

**Judgement, per wheel.**

1. Compute amps per unit of commanded power and keep a running average (a new sample weighs 0.3).
2. A wheel is judged only after 6 samples, against the median of the other wheels that also have 6.
3. A wheel whose average stays below 45 percent of that reference for 4 of its own samples in a row is **flagged**.
4. The flag clears when the wheel is back above 70 percent.

**Outputs.** A log line when a wheel is flagged and when it recovers; a short screen text naming the flagged wheels (for example `DRIVE WHEEL LB?`); the last current of each wheel as log columns.

Setting the sampling period to 0 turns the check off.

**Status:** in the Hartland build; the flagging has not been exercised with a real broken belt. What the logs hold (counted 2026-12-07): 164 distinct `LOW CURRENT` and `current back to normal` lines in 49 log files on 11 days (2026-11-07 to 2026-12-05), 85 flags and 79 recoveries, 6 flags never cleared by the end of their run, with no known broken belt in that time. Most are almost certainly false alarms during acceleration, direction changes and pushing: the flagged wheel's command had jumped by a median of 0.88 just before (the audit's figure, not recomputed here); the median flag lasted 2.8 s; by wheel the flags are RF 40, LF 20, LB 13, RB 12. The thresholds (45 and 70 percent, 4 samples) are untuned. In steady driving the amps per unit of power are a median 2.69 (middle half 2.04 to 3.79), which matches the 2.4 to 2.9 of [robot_design/chassis.md](../robot_design/chassis.md). The logs have no per-wheel speed, so a momentary real slip cannot be excluded.

## 4. Localization

**Purpose.** One field pose and one field-frame velocity per loop, from the Pinpoint.

**Contract.** `update` is called exactly once per loop, before anything reads the pose. It returns the velocity (inches per second in field x and y, radians per second) and stores the pose (inches, heading wrapped to (-180, 180] degrees). `setPose` forces the estimate and writes it to the device.

The Pinpoint keeps its pose for as long as it is powered, across opmodes. That allows two ways of bringing it up.

### 4.1 Reset and seed

Used by every auto, every test opmode, and a TeleOp with no fresh pose from an auto. **The robot must be still.**

1. Write the pod offsets, pod type and pod directions from the chassis profile.
2. Command the device to zero its position and recalibrate its IMU.
3. Wait at least 0.3 s, then until the device reports READY, at most 2 s. (A pose written before the reset finishes is lost.)
4. Write the start pose and read it back; repeat up to 5 times until it reads within 0.5 in and 2 deg.
5. Report whether the seed was confirmed. An unconfirmed seed means the pose is not trustworthy and INIT screens say so.

### 4.2 Adopt

Used by the TeleOp when an auto saved a pose recently (section 5). **Nothing is written to the device**, so the pose it kept through the transition, including any bump, is used as it is and the IMU is not recalibrated.

The device's pose is adopted unless one of these holds, in which case the device is reset and seeded with the saved pose instead:

| Check | Meaning |
|---|---|
| Not READY within 0.5 s | the device is not answering |
| A reading is not a number | bad data |
| It reads within 1 in and 2 deg of (0, 0, 0) while the saved pose is more than 3 in or 5 deg from zero | the device restarted |
| It reads more than 6 in outside the field walls | nonsense |

The result is one of three modes, each with a one-line note for the INIT screen and the log: `RESET_AND_SEED`, `ADOPTED`, `RESEEDED_AFTER_FAILED_ADOPT`. The note carries the device status, how long READY took, the device pose, its loop rate and firmware, both encoder counts, and how far the saved pose differs.

**INIT watch** (user, 2026-12-10: "the robot should not be moving at all during init. If we see movement we can recalibrate"; `drive/PinpointInitWatch`, the competition TeleOp, Solo and the Duo autos; built, not run). Every INIT loop: a position change over `MOVE_IN` 0.25 in or a turn faster than `MAX_CREEP_DPS` 5 deg/s is a move, and once the robot has been still `STILL_SEC` 1.0 s the IMU is recalibrated (`resetPosAndIMU`) and the pose reseeded; a heading change over `CREEP_DEG` 0.5 deg with the position still is a bad gyro bias, recalibrated at once. The reseed is the expected start pose in the autos and the pose before the recalibration in the TeleOp (a continued auto pose is kept). At most `MAX_RECALS` 10, then a warning. The INIT screen shows `Pinpoint INIT watch`; the log has `PINPOINT INIT WATCH ...` lines and one at Start. Why: the 2026-12-10 20:01 Daryl auto's heading gained a steady 0.70 deg/s against the hub IMU (21 deg by the park, the same rate on through the TeleOp that adopted it) after a 2.2 s INIT. The Duo autos log `PINPOINT START` at Start as Solo does (2026-12-10).

**Heading guard** (user, 2026-12-12: "build the warning and adoption behind a switch, on by default"; `drive/HeadingGuard`, the competition TeleOp only; built, not run). The 2026-12-12 Pinpoint study found that on bad sessions the Pinpoint's data freezes for 0.1 to 0.5 s while driving fast and its heading comes back wrong in one step (up to 26 deg, either sign), while the hub IMU stays within 1 to 3 deg of the walls. The guard compares the Pinpoint heading with the hub IMU's turn about the fitted axis (`HubImu.axisYawDeg`, 4.06 deg off the hub's x axis) at QUIET hub reads (both turn rates under `QUIET_DEG_S` 15 deg/s; no speed or tilt limit, user: the robot is on the ground). The ANCHOR (Pinpoint minus hub) is taken at the first quiet read and again after a wall snap, corner square, reseed or adoption. A change of the divergence of `STEP_DEG` 5 deg or more against the quiet read at least `REF_MIN_AGE_SEC` 0.7 s old is a JUMP (screen `HEADING JUMP +N: SNAP`, yellow); a fresh read on the next loop, still quiet and within `CONFIRM_DEG` 2 deg, confirms it, and with `ADOPT` true (default) the heading becomes anchor + hub turn (screen `HEADING FIXED +N`, cyan, 4 s). x and y are never changed (a wall snap still repairs them) and the remembered aims are kept. LAUNCH GATE: at the driver's launch press a forced hub read (and a confirming one) checks the same; a jump found there is adopted and the launch waits for the lock to align again. This lifts the "no drift correction in the pose" ruling for the TeleOp heading only (user, 2026-12-12). Replay of the bad sessions: salvos 5 deg or more off 33 of 143 -> 14, 8 deg or more 13 -> 2; no adoption in the clean TeleOps or the autos. It does not fix the short-INIT creep (keep INIT 10 s hands off). Log: `HEADING GUARD ...` at INIT and the end, `HEADING JUMP flagged ...`, `HEADING ADOPTED from the hub ...`, the `hg_d_deg` column (the divergence at the last hub read); the hub reads are shared with the log's (`HubImu.readIfDue`).

**PP2 heading witness** (user, 2026-12-13; `drive/Pp2Watch`, the competition TeleOp only; LOG ONLY; built, not run). A second, older Pinpoint with no pods, hub config name `pp2`, on its own I2C bus. It is read every loop with the heading-only read (`ReadData.ONLY_UPDATE_HEADING`), with one full read every `STATUS_EVERY_SEC` 1 s for its status and device loop time. Nothing acts on it. Logged: the columns `pp2_hdg_deg`, `pp2_minus_pp_deg`, `pp2_read_us`, `pp2_same_reads`; `PP2 STEP` when main minus pp2 changes `STEP_DEG` 3 deg or more within `STEP_WINDOW_SEC` 0.5 s (not after a snap, square, reseed or adoption, which re-anchor it); `PP2 FROZEN` when pp2 gives `FROZEN_READS` 4 identical reads while the main Pinpoint turns faster than 30 deg/s; `PP2 HEALTH` every minute and at the end (read time mean and longest). `Pp2Watch.ENABLED` (true) turns it all off; a missing `pp2` or a failed read is logged once and pp2 is skipped for the rest of the run. Purpose: see when the main Pinpoint or pp2 jumps, and whether the two jump together (a shared cause) or apart. **2026-12-13 after Q47 (user; built, not run):** in Q47 PP2 never jumped (it confirmed both main-Pinpoint jumps) but drifted a steady -21 deg against the hub over the TeleOp (about 0.18 deg/s, an uncalibrated gyro), so its IMU is now recalibrated in INIT (`RECALIBRATE_AT_INIT`, not compared for `IMU_CAL_SEC` 0.5 s; the main Pinpoint is not touched), and the step threshold grows with the turn rate, `STEP_DEG` + |turn| x `STEP_LAG_SEC` (0.025 s: about 6 deg at 120 deg/s; the two devices are read a few ms apart). The PP2 read added about 6-10 ms to the TeleOp loop (55.9 ms mean in Q47 against 45.7 in Q41).

**Status:** used at Hartland; in use since 2026-11-05 (`PINPOINT START mode ADOPTED` is in 64 logs, 2026-11-05 to 2026-12-01). The Pinpoint's status and sample columns (`pp_status` and the others, 2026-12-07) are in [logging.md](logging.md) section 1.5.

## 5. Pose hand-over between opmodes

**Purpose.** An auto hands its final pose and alliance to the TeleOp.

- One saved pose, one alliance flag and a save time, held in memory for the life of the robot app. An app restart empties it.
- A saved pose is used only while it is **fresh**; the caller states the oldest age it accepts (the TeleOp uses 30 s since 2026-12-10 late, user; 300 s before: the AUTO-to-TELEOP transition is a fixed 8 s). A pose left from an hour-old practice run must not start a match.
- Autos save at their end. The TeleOp saves every loop, so a TeleOp restarted mid-match resumes where the robot is.
- The TeleOp stops saving in backup mode, when the pose is no longer trusted.

**The CS5 held count travels the same way** (built 2026-11-17; 13 TeleOp starts took a saved count over between 2026-11-17 and 2026-11-19; with CS5 switched off, since 2026-12-06, there is no count to carry). The autos and the TeleOp save it on every loop; it has its own save time, because the TeleOp stops saving the pose in backup mode and still knows its count. A TeleOp starts from it while it is no older than the pose may be. Discarding the saved pose in the TeleOp's INIT discards the count too. The load order (what each held element is, [element-counting.md](element-counting.md) section 2.8) is saved and discarded with the count. Details: [element-counting.md](element-counting.md) section 2.5.

**The operator's remembered aims travel too** (built 2026-11-17; run: 20 restarted TeleOps continued with them). The TeleOp saves them on every loop beside the pose, and stops with the pose in backup mode. A TeleOp starts with them only when it adopts the device's pose, because they correct that pose's drift. An auto drops them: it has reseeded the Pinpoint. Details: [teleop.md](teleop.md) section 5.1.

A driver reseed clears the remembered aims, and so the saved ones on the next loop, and leaves the held count.

## 6. Parameters

| Name | Value | Meaning |
|---|---|---|
| Power scale | 1.0 | global multiplier on wheel powers |
| Write deadband | 0.01 | smallest change of a wheel power that is sent |
| Refresh | 200 ms | longest time a wheel goes without a write |
| Current check period | 100 ms | one wheel current per period; 0 = off |
| Check: minimum wheel power | 0.3 | below this a sample is ignored |
| Check: low fraction / recover fraction | 0.45 / 0.70 | of the other wheels' median |
| Check: samples before judging / to confirm | 6 / 4 | |
| Seed tolerance | 0.5 in, 2 deg | read-back after seeding |
| Seed attempts | 5 | |
| Reset wait | 0.3 s minimum, 2 s maximum | |
| Adopt READY wait | 0.5 s | |
| Pose freshness for the TeleOp | 30 s (300 s until 2026-12-10) | |
