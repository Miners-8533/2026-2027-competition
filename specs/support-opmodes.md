# Support opmodes

Opmodes that are not run in matches: checks, tuners, studies and build aids. Each exists to produce a number, a table or a verdict that goes back into the code or into [robot_design/](../robot_design/README.md). They are specified by purpose, procedure and output, not control by control.

**Visibility.** An opmode can be hidden from the Driver Station list without removing its code. Hidden opmodes are brought back by removing one marker line and reinstalling. The list is kept short for competition. Since 2026-12-07 (the user) the support opmodes shown are Pit Check, Launch Grid Tuner, Mixed Salvo Test, Pollen Camera Calibration and Track Sensor Position Study; the study opmodes and the component checks were hidden that day.

| Opmode | Group | Shown | Log kind |
|---|---|---|---|
| Pit Check (robot on blocks) | Bring-up | yes | pitcheck |
| Launch Tuner | Bring-up | hidden | bringup |
| Launch Grid Tuner | Bring-up | yes (again from 2026-12-04, for the retune after the launch angle changed) | bringup |
| Intake Count Study (the CS Pass Study, renamed 2026-12-03) | Bring-up | hidden (2026-12-07) | bringup |
| Flywheel Step Study | Bring-up | hidden | bringup |
| Color Sensor Study | Bring-up | hidden | bringup |
| Color Sensors Test (CS1-CS4) | Bring-up | hidden | none (device log) |
| Pusher Calibration Test | Bring-up | hidden for now (2026-11-21) | bringup |
| Ramp Test | Bring-up | hidden (2026-12-07) | bringup |
| Flywheel Position Test (restored 2026-12-04) | Bring-up | hidden (2026-12-07) | bringup |
| Launch Trim (2026-12-05) | Bring-up | hidden (2026-12-07, its job is done) | bringup |
| Mixed Launch Study (restored 2026-12-04) | Bring-up | hidden (2026-12-07) | bringup |
| Mixed Salvo Test (2026-12-05) | Bring-up | yes | bringup |
| Shot Consistency Test (2026-12-05; section 7) | Bring-up | hidden (2026-12-07) | bringup |
| Pusher Index Test (restored 2026-12-04) | Bring-up | hidden (2026-12-07) | bringup |
| Pusher Open Loop Study (2026-12-05; ran four times that evening, from 22:20; since the same day also constant-power sweeps and a start-angle zone pass, each with the feed wheel off and on, to find the friction zones: the ramp and the feed wheel) | Bring-up | hidden (2026-12-07) | bringup |
| Pollen Camera Calibration (a prototype, 2026-12-03) | Bring-up | yes | bringup |
| Track Sensor Position Study (2026-12-07, built, not run) | Bring-up | yes | bringup |
| Launcher Offset Finder | Bring-up | hidden | bringup |
| Pinpoint Push Test | Bring-up | hidden | bringup |
| Pinpoint Offset Check | Bring-up | hidden | bringup |
| Telemetry Font Test | Bring-up | hidden | none |
| Auto Waypoint Marker | Auto build | hidden | waypoints |
| Drive Acceptance | Tuning | hidden | bringup |
| Tune - Axial, Lateral, Heading | Tuning | hidden | bringup |
| Drive Characterization | Tuning | hidden | drivetest |
| Auton Verify - Forward 48 and back, Lateral 48 and back | Auto verify | hidden | none |

**Common rules.** No opmode uses Start for a function. **Six support opmodes use Back,** which the match opmodes never do: Launch Tuner and Launch Grid Tuner (clear a pusher fault; held 1 s, reseed the pose), Intake Count Study (clear a pusher fault), Pit Check (stop everything and end), Pinpoint Push Test (apply the settings again and restart) and Color Sensors Test (clear the baseline). Anything that moves waits for a button. Opmodes that seed the pose need the robot on the start spot and still at INIT.

## 1. Pit Check

**Purpose.** The one check to run after a repair, a rewiring or a hub swap, and before a match day. The running code does not watch for wiring and sign faults, so this is where they are found.

**Setup.** Robot on blocks, wheels clear, ramp free to move, track empty. Nothing moves until a button is pressed for that step; every move is short and slow.

**Controls (gamepad 1).**

| Button | Meaning |
|---|---|
| A | run the step, or "what I saw was right" |
| B | "what I saw was wrong" |
| X | skip the step, or "I could not tell" |
| Back | stop everything and end |

| Step | Checked | Judged by |
|---|---|---|
| Configuration | every required device name and type; a stale second flywheel motor; the hub and port of each device; configured devices the code does not use | automatic |
| Battery | at least 12.0 V on every hub | automatic |
| Pinpoint | status READY and a device loop time of 300 to 1500 us | automatic |
| CS1 to CS4 | each answers and matches its stored empty reading (CS2 back in the track since 2026-12-05: its stored baseline is the old one and needs a re-measure) | automatic |
| CS5, the flywheel position servo | whether each is configured, and the state of each sensor's switch in the code (`EntryCounter.CS5_PRESENT`): a switched-off sensor is reported as switched off, not failed; CS5's raw proximity is read ten times whether or not its switch is on (a switched-off sensor that answers passes with its range shown, which is how to check it before switching it on) | automatic |
| CS5 color sum (added 2026-12-04) | the signal the entry counter counts on (`EntryCounter.COUNT_BY_COLOR`): with the counter's two presets applied, about 1 s of 15-byte bursts with the view EMPTY gives the empty sum (green + blue + red), its range and its upward noise; FAIL when it cannot be read, reads 0, or the empty noise reaches `COLOR_EDGE_HI` (60); a note when it is over the re-arm level `COLOR_EDGE_LO` (30). Then, after A, an element is held in front of CS5 and taken away within 6 s: the sum must rise by at least `COLOR_EDGE_HI` and come back under `COLOR_EDGE_LO` | empty level and noise automatic; the rise by hand |
| Beam break (added 2026-12-03) | whether `BeamBreak.DEVICE_NAME` is configured as a digital device; that it reads clear with the intake empty (a "blocked" reading there means the polarity, `BeamBreak.BLOCKED_IS_HIGH`, is the wrong way round or the beam is obstructed); then 8 s in which the hand is passed through the beam and the blocks are counted | configured and empty reading automatic; the hand-break count by eye |
| Flywheel | spins at 0.3 power for 1.5 s: the encoder must read at least 100 ticks/s the right way | encoder automatic; launching direction by eye |
| Pusher | turns about 60 deg forward and back: encoder sign, and return to the start | sign and return automatic; pushing direction by eye |
| Intake | pulses in, then out, at half power; the motor current is shown | by eye |
| Feed wheel (added 2026-12-04; a prototype, optional) | whether `FeedWheel.DEVICE_NAME` is configured as a continuous-rotation servo (not configured is reported, not failed; configured as another type fails; `FeedWheel.FEED_WHEEL_PRESENT` false is reported as switched off); then runs it IN for 1.5 s and OUT for 1.5 s at `FeedWheel.POWER` (0.5, OUT at half of it); no feedback exists, so the direction is asked: the top must move elements toward the hold on the IN pulse, else flip `FeedWheel.REVERSED` | by eye |
| Ramp | deploys and stows | by eye |
| Each drive wheel | one wheel at a time at 0.3 power | by eye: only that wheel turns, its top toward the front |

**Output.** Each failure names the fix (for example "flip `Pusher.ENCODER_SIGN`" or "check the cable on the encoder port"). The result goes to the screen, to the robot's system log (`adb logcat -s PitCheck`) and to the run log of kind `pitcheck` ([logging.md](logging.md)). Its last line is `PIT CHECK ALL PASS`, `FAILED` or `INCOMPLETE`, with the counts. A skipped step is not a pass. The ports line is the source for [robot_design/hub-configuration.md](../robot_design/hub-configuration.md).

**Limits.** It drives the raw hardware, not the subsystem classes, so it does not disturb the pusher's saved zero; it returns the arm to where it started; if it cannot, the report says by how much, and the arm must be put back at HOLD by hand before any other opmode runs. The drive wheels have no encoders and on blocks the Pinpoint sees nothing, so the wheel directions are judged by eye. From 2026-11-20 it reports CS5, CS2 as the launch sensor and the flywheel position servo (configured or not, and the state of each sensor's switch in the code) without exercising them. It does not test behavior that needs real elements.

### 1.1 Ramp Test

**Purpose (2026-11-21, the user, at the Novi Qualifier).** Move the ramp by hand and nothing else, to check the two servos and their end positions after a repair.

- X deploys, Y stows, on either gamepad, as often as wanted. Start and Back are not used.
- Nothing else on the robot is built or run: no drive, intake, flywheel or pusher.
- Nothing moves in INIT or at Start. The ramp servos are first commanded when a button is pressed; until then the screen says the position is unknown.
- The positions are the chassis profile's ([robot_design/mechanisms.md](../robot_design/mechanisms.md)). The screen shows all four and the number of deploys and stows.
- A ramp that is not configured is reported at INIT and does not move.
- Log kind `bringup`: one `COMMAND ramp DEPLOY` or `COMMAND ramp STOW` line per press, with the two servo positions.

**Status:** ran five times at the Novi Qualifier on 2026-11-21.

### 1.2 Pusher Calibration Test

**Purpose (2026-11-19, the user, after the pusher check stopped finding the arm at CS4).** With no elements in the robot, record what the pusher arm looks like to each color sensor, CS1 to CS5, at every pusher angle, and the empty reading of each.

| Step | What happens |
|---|---|
| Baseline | track empty, pusher at HOLD, robot still for 4 s: the empty reading of every sensor (distance, alpha and color shares for CS1, CS3, CS4; proximity for CS2 and CS5) |
| Forward | the pusher turns forward at 0.15 power, open loop (about 120 deg/s), 420 deg past HOLD, and stops |
| Back | the pusher turns back to HOLD |

- Gamepad 1: A starts the step shown and stops a running one; D-pad left and right choose the step; right bumper writes a note to the log. Start and Back are not used. Nothing else moves.
- The pusher must be at HOLD at INIT (the zero is assumed there) and the robot empty and still. An aborted sweep leaves the arm where it stopped: initialize again with the arm at HOLD.
- It switches CS5 and CS2 on in the code while it runs and restores the switches when it ends.
- The log (kind `bringup`, about 25 rows a second) has the raw readings by pusher angle, a `RESULT` line for every stretch in which a sensor sees something, and `PROFILE` lines with the strongest signal per bin of pusher angle. CS4 is compared with where the pusher check parks the arm.

**Status:** ran on 2026-11-21 at the Novi Qualifier; the CS4 and CS3 baselines in the code came from those runs ([element-counting.md](element-counting.md) section 1.6). Hidden for now.

### 1.3 Pollen Camera Calibration

**Purpose (2026-12-03, a prototype; [vision.md](vision.md)).** Record, for one pollen at a known field position, where it really is from the robot beside what the Limelight reports, at 30 looks from 64 in down to 18 in. The camera's three mounting angles are fitted from that, and it shows how a pollen on the tiles appears in the picture. The robot drives the whole run by itself.

**Setup, as for an auto.** The robot at the standard rear-wall start (the Solo auto's). ONE pollen on the tile seam crossing in the middle of our half, field (0, 48) for blue, (0, -48) for red. The garden beside the start empty, nothing else yellow on that half. Keep the robot still from INIT to Start.

**Controls (gamepad 1).**

| Control | Effect |
|---|---|
| D-pad right / left, in INIT | BLUE / RED |
| Right bumper (hold) | the deadman: the robot drives only while it is held; letting go stops it and the step in progress is done again |
| X | skip the current step |

No Start, no Back, no sticks. The intake, the flywheel and the pusher are never built, so the robot cannot swallow the pollen.

**The run.**

1. **First look:** 8 in ahead of the start (the robot cannot turn with its back on the wall), turned to the pollen, 64 in away.
2. **Seam stops:** it goes to the seam the pollen is on and stops 54, 45, 36, 27 and 18 in from it.
3. **At every stop, five looks:** it turns in place so the pollen is 20 and 10 deg to either side of straight ahead, and straight ahead. For each look it waits until it has been still for 0.4 s (below 0.5 in/s and 2 deg/s), then averages 10 camera frames (at most 2 s).
4. **Turning test:** at 36 in it swings 18 deg to either side of the pollen, 4 swings at 0.22 power and 4 at 0.4, with the camera watched on every loop.
5. **Home:** it drives back to 2 in ahead of the start and backs onto the wall at 0.2 power until it has stopped. How far the pose then reads from the wall line and from square is the drift of the run.
6. **Fit:** the fit of [vision.md](vision.md) section 4.1 is run on the looks in which the blob was at least 4 deg inside the picture, and shown: the three angles to enter, how far the pollen was from where it was said to be, the residual, and whether the camera's ty has the other sign.

**Without the camera** (the switch off, as it is until the camera is mounted, or no device configured) the whole run is driven and logged the same, with where the pollen should appear for the assumed mount in place of what the camera saw. Nothing is fitted.

**INIT screen.** The alliance; the Pinpoint pose against the start pose; the camera (off, not configured, or its status and what it sees now); the assumed mount; the plan (looks, stops, the nearest approach, in how many looks the pollen should be well inside the picture); whether the plan passed its safety check.

**Safety.** The plan is checked before Start (section 4.2 of [vision.md](vision.md)) and the robot does not drive a refused plan. While driving, a pose more than 3 in outside the allowed rectangle, or nearer the pollen than the keep-out less 2 in, stops the run. Legs are driven at no more than 0.5 power, each with a 6 s limit.

**Options.** Take the blob nearest the prediction in place of the camera's first (off). Save a picture on the camera at the center look of every stop, `cal_stop1` and so on, for tuning the pipeline in the web interface (off).

**Log** (kind `bringup`).

- `CALSETUP ...`: the alliance, the start, the pollen, the plan, the camera.
- `CALMOUNT,<lens forward>,<left>,<height>,<pitch down>,<yaw>,<roll>,<picture width deg>,<height deg>,<pollen diameter>,<pollen x>,<pollen y>,<ty_up or ty_down>`: what the opmode assumed.
- `CAL SAMPLE <n> <label> | pose ... | pollen <ahead>, <left> (<range>, bearing) | predicted tx, ty | camera ...`: one per look, to read.
- `CALDATA,<n>,<label>,<x>,<y>,<heading deg>,<pollen ahead>,<pollen left>,<predicted tx>,<predicted ty>,<frames with a blob>,<frames>,<tx>,<ty>,<tx sd>,<ty sd>,<size>,<width px>,<height px>,<most blobs>,<capture ms>,<targeting ms>,<parse ms>,<stale ms>,<tx from the crosshair>,<ty from the crosshair>,<1 = used for the fit>`: the same for the PC tool.
- `CALBLOB,<look>,<frames it was in>,<frames of the look>,<tx>,<ty>,<size>,<width px>,<height px>,<floor ahead>,<floor left>,<field x>,<field y>,<distance from the calibration pollen's place>` (2026-12-06; ran once, in the 01:36 run): one line per group of blobs of a look (blobs within 1.5 deg of each other are one), every blob of every frame, not only the first; the floor and field positions use the assumed mount. The PC tool merges them over all looks into a list of the OTHER pollen in view (seen in two or more looks, within 4 in of each other, the calibration pollen and the picture's edge left out).
- **Nectar scan** (2026-12-06; ran in the 01:57 and 01:59 runs; `NECTAR_SCAN`, `NECTAR_FRAMES` 6, `NECTAR_STAGE_TIMEOUT_SEC` 1.2): after the pollen look at every stop the opmode switches the camera to pipeline 1 (red nectar, `PollenCamera.PIPELINE_RED_NECTAR`), reads frames of it, then pipeline 2 (blue), and selects pipeline 0 again before the next look. Only frames whose pipeline index is the one asked for count (the first frames after a switch are the old pipeline's). Lines: `CALSCAN,<look>,<pipeline>,<seconds until the first frame of that pipeline>,<frames>,<frames with a blob>,<most blobs>,<seconds>` and `CALNECTAR,<pipeline>,<look>,<frames it was in>,<frames>,<tx>,<ty>,<size>,<width px>,<height px>,<floor ahead>,<floor left>,<field x>,<field y>,<distance from the pollen's place>` (field positions for a 3.6 in ball, centre 1.8 in up). The PC tool lists RED and BLUE NECTAR IN VIEW. The calibration fit uses only pipeline 0.
- `CAL TURN start / done`, `CAL DRIFT ...`, `CAL FIT ...`, `CAL paused ...`, `CAL step skipped ...`, `CAL STOPPED: ...`.
- A row on every loop: `x`, `y`, `hdg_deg`, `vx`, `vy`, `w_dps`, `cmd_fwd`, `cmd_left`, `cmd_turn`, `phase`, `step`, `pred_tx`, `pred_ty`, `ll_new`, `ll_valid`, `ll_n` (blobs), `ll_tx`, `ll_ty`, `ll_ta`, `ll_cap_ms`, `ll_tgt_ms`, `ll_parse_ms`, `ll_stale_ms`.
  - `ll_new` is 1 when the row's picture is read for the first time (`PollenCamera.isNew`: a picture is known by its capture and targeting times, blob count and first blob, [vision.md](vision.md) section 7.3). In the logs up to 2026-12-06 it was 1 for every new time of arrival at the hub, which every poll has: 35 to 47 % of those rows are the last picture again. The frame counts of the looks and of the nectar scan count pictures in the same way from this change on (a look of 10 frames is 10 pictures, about 0.2 s; before, about 6).
  - `ll_tx`, `ll_ty`, `ll_ta` are the blob nearest to where the pollen should be in that picture, for the pose the robot had when the picture was taken (the pose history, as the floor map). In the logs up to 2026-12-06 they were the camera's first blob, which changes from one pollen to another with several in view: the turning tests of those runs give the camera's delay only when one pollen was in view (01:11 and 01:24). `pred_tx` and `pred_ty` are for the pose of the row's loop, as before.
  - Built 2026-12-06, not run.

The PC tool reads these and gives the report ([tools.md](tools.md) section 7).

| Name | Value |
|---|---|
| Start y / pollen | 16 in / (0, 48) |
| First look ahead of the start | 8 in |
| Seam stops: far / near / how many | 54 in / 18 in / 5 |
| Sweep: either side / looks | 20 deg / 5 |
| Still for / below | 0.4 s / 0.5 in/s and 2 deg/s |
| Frames per look / time limit | 10 / 2.0 s |
| Edge margin for the fit | 4 deg |
| Turning test: range / swing / powers / swings each | 36 in / 18 deg / 0.22 and 0.4 / 4 |
| Leg power / time limit / tolerance | 0.5 / 6 s / 1.5 in and 1.5 deg |
| Keep-out margin | 3 in |
| Allowed rectangle, blue frame | x -64 to 0, y 8 to 62; stop 3 in outside |
| Backing onto the wall: power / at most | 0.2 / 1.5 s |
| Pollen position prior | 0.25 deg per in |

**Status:** built 2026-12-03; ran on the robot six times on 2026-12-06, 01:11 to 01:59.

## 2. Launch tuning

### 2.1 Launch Tuner

**Purpose.** Re-measure the launch map (speed from distance) after a flywheel change or a mechanical adjustment.

**Procedure.** Drive as in the TeleOp, with the intake always in. The cell follows the pose. The speed is the saved map's speed for the distance plus a **speed trim**; the aim is the target lock plus an **aim trim**. Fire, adjust the trims until the salvo scores, then **record** the point (distance, speed, both trims, pose, cell, battery). Recording resets both trims, and each point keeps its own. **Undo** removes the last point and restores the trims. The speed base can be switched between the saved map and the points recorded this session.

**Output.** One log line per salvo (launch speed, lowest speed and dip, battery, flywheel current, distance, pose, lock error, trims), and a table line ready to paste into the launch map.

**Controls.**

| Who | Control | Effect |
|---|---|---|
| Driver | sticks; left trigger | drive as in the TeleOp; precision (30 percent) |
| Driver | right bumper | target lock on / off (a toggle here; held in the TeleOp) |
| Driver | D-pad up / down | speed trim, 20 ticks/s a step |
| Driver | D-pad right / left | aim trim, 0.5 deg a step (right aims left, counterclockwise) |
| Driver | A | fire. With the lock on it waits for aligned |
| Driver | Back | clear a pusher fault; held 1 s, reseed the pose to the start |
| Operator | left trigger | intake OUT |
| Operator | D-pad | the TeleOp's landed low / high / left / right reports, with these steps |
| Operator | A / B | record (it replaces a point within 1 in) / undo |
| Operator | Y | fire, without waiting for the lock |
| Operator | left bumper | speed base: the saved map / the points recorded this session |

Log lines: `TUNER SALVO`, `TRIM`, `RECORD`, `UNDO`, `TUNER TABLE`.

The alliance is assumed blue: the start is the blue default start against the rear wall, and the cell is the closer of blue's two.

### 2.2 Launch Grid Tuner

**Purpose.** Collect the data for the two-dimensional launch grid ([aiming.md](aiming.md)): aim and speed per field position for one hive cell.

**Procedure.** Choose the near or far cell at INIT; the alliance is assumed blue. While a trigger is held the robot drives itself to the next spot of the grid, already pointed at the cell with today's aim and at the launch map's speed. The operator loads, fires, and trims the angle (the robot re-aims by itself) and the speed until the salvo scores, then accepts the spot, or marks it as "no shot possible", or goes back one spot.

- The route to each spot comes from the dash planner; where the planner refuses a spot beside a flower stand, a short straight hop is used if it is clear, otherwise the operator drives by hand.
- Small re-aims use *drive to pose* with its static friction term, and each reports whether it turned or stuck.
- A sweep can be continued from a later spot, restricted to a list of spot numbers, or extended with extra positions, by settings read at INIT.
- **The nectar pass (2026-12-04; ran in the tuner runs of 2026-12-05; the user: a nectar is also tested at every spot, only its speed is trimmed, pollen is always done first).** Left bumper switches a spot between the POLLEN pass and the NECTAR pass. In the nectar pass the flywheel position servo goes to the nectar position (`FlywheelPosition.NECTAR_POSITION`; back to pollen when the pass ends, at the next spot, or when the opmode ends; a launch waits until the servo has settled), the speed is the spot's pollen speed plus a **nectar delta** (starts at 0; D-pad up / down trim it, 20 ticks/s a step), the **aim is locked** to the pollen aim (D-pad left / right is refused with a notice), and Y fires a nectar salvo (a red or a blue nectar: the user says they fly the same). A takes the pollen result and, when a nectar salvo was fired at the spot, the nectar's. The results are not used by the TeleOp: they are the data for the nectar speed of a mixed salvo ([mixed-launch-study.md](mixed-launch-study.md)), where a nectar speed different from the pollen's means the flywheel must change speed between elements. A miss to one side in the nectar pass is the thing to watch: the servo position may change where the shot exits, and the aim stays unadjusted unless asked.

- **Marked points (2026-12-07, built, not run; the user: pick very specific points, such as near a flower or at the edge of the launchable range).** The operator drives the robot by hand to the place, holds the left bumper and presses A. The position becomes a spot of its own, put in front of the spot the screen showed (the sweep goes on with that one afterwards; at the end of a finished sweep it is added last). The robot turns in place (0.5 power, at most 4 s, `MARK_TURN_POWER`, `MARK_TURN_TIMEOUT_SEC`) to the same aim as at every spot, the speed is the launch map's, and the usual work follows (load, Y, trims, A / B). **Nothing is refused:** the grid's rules (open side, 12 in out, the angle limit, supports, flower stands, walls) are only checked and the result is shown and logged (`MARK spot ... inside the grid's rules` or `OUTSIDE the grid's rules (<reason>), kept anyway`), since the place is one the robot really stands at. A marked spot is numbered 201, 202, ... in its run; `log_to_csv.py` renumbers it from its position (100000 + (x + 100) * 1000 + (y + 100), rounded to inches) so another run's marked spots never replace it and the same place measured again replaces itself. `make_table.py` takes it as an extra spot (a number above 100). The left bumper's tap is still the nectar pass; the marks use the bumper as a guard, as the TeleOp's risky actions do.

**Output.** One line per spot (speed split into map and trim, aim heading split likewise, distance, salvos fired, pose; a good spot with no salvo is marked unverified; since 2026-12-04 a `| NECTAR speed ... (pollen ... delta), n nectar salvo(s) fired` or `| NECTAR not tested` segment before the pose), a line per salvo (a nectar salvo says NECTAR and its delta), and a table at the end (`GRID TABLE`, and `GRID TABLE NECTAR` with the pollen speed, the nectar speed, the delta and the nectar salvos). The sample rows have `nectar_pass` and `nectar_delta` columns. `tools/launchgrid/log_to_csv.py` writes the nectar speed, delta and salvos as the last three CSV columns (blank when not tested); `make_table.py` does not use them yet. A PC tool turns the log into the generated grid table.

**Controls** (gamepad 1). At INIT, D-pad left / right chooses NEAR (the rear cell) / FAR (the audience cell); the start is against the rear wall, at (-63.4, 16.0, 0 deg) (16.5 until 2026-11-18; the same y as the TeleOp and the autos).

| Control | Effect |
|---|---|
| Right trigger (hold) | drive to the next spot; letting go stops at once |
| Sticks; right bumper | drive by hand, robot-oriented, while the trigger is not held; precision (30 percent) |
| D-pad left / right | aim left / right by 0.5 deg; the robot turns by itself |
| D-pad up / down | speed, 20 ticks/s a step (in the nectar pass: the nectar delta) |
| Left bumper (tap) | POLLEN / NECTAR pass at this spot (the nectar pass locks the aim); acts when the bumper is let go, unless A or X was used with it |
| Left bumper (hold) + A | **mark a point here** (2026-12-07, built, not run): the robot's position becomes a spot of its own and the robot turns to its aim |
| Left bumper (hold) + X | remove the marked spot on the screen, when no salvo or result is recorded for it |
| Y | fire |
| A / B / X | accept the spot / no shot is possible here / back one spot |
| Left trigger (hold) | intake OUT |
| Back | clear a pusher fault; held 1 s, reseed the pose to the start |

**The default sweep: 20 spots a cell** (2026-12-04, the user; the full grid has 30 and 29). The launch angle of the robot was changed, so every spot has to be tuned again. The user's rule for the cut: keep the important spots, and spread the rest so that the extremes of the full grid are still explored. The important spots are where the 217 match salvos of the Novi Qualifier (2026-11-21) were launched (blue frame) and the spots beside the autos' launch spots. The spots keep their numbers in the full grid, so the log lines and the data tools are unchanged.

| Cell | Wall column | Middle column | Column nearest the cell | Extra spots | Left out |
|---|---|---|---|---|---|
| Near (rear), `NEAR_SPOTS` (1-6 re-measured 2026-12-05, no longer in the default; add `1-6,` to repeat them) | ~~1-6~~ (y 58 to 0: where nearly every salvo went from), 8, 10 (y -36, -58) | every other spot: 11, 13, 15, 17, 19, 21 (y -58 to 58), and 18 (beside the autos' rear launch spot) | every other spot: 22, 24, 26, 28, 30 (y 58 to -36) | none | 7, 9, 12, 14, 16, 20, 23, 25, 27, 29 |
| Far (audience), `FAR_SPOTS` | 21-25 (y 58 to -12), 27, 29 (y -36, -58) | every other spot: 10, 12, 14, 16, 18, 20 (y -58 to 58) | every other spot: 1, 3, 5, 7, 9 (y 59 to -36) | (58, 10) and (56, 20), numbered 101 and 102 | 2, 4, 6, 8, 11, 13, 15, 17, 19, 26, 28 |

Every corner of the full grid is visited, and every spot left out lies between two that are.

- **Why the two extra spots.** Half of the salvos into the audience cell went from x 55 to 62, y 5 to 25. The full grid has no spot there (its lattice points beside the audience-wall flower fail on the flower stand), so the grid only interpolated across that gap, with the no-shot spots that blocked launches in the playoffs beside it.
- **What the Novi launches also show.** Every salvo into the rear cell went from x -67 to -54: on or behind the wall column, where the grid extrapolates. The tuner cannot put a spot nearer the wall than its 3 in margin allows.
- **A spot that is not visited** gets an estimate from its measured neighbours when the table is made ([tools.md](tools.md)), marked as estimated. The estimate always says a shot works, so a no-shot limit that runs between two visited spots is only known to the nearer one.
- **Before the new table is made, the runs of 2026-11 must be taken out of `tools/launchgrid/data`:** the table maker takes every run in that folder and a later run only replaces the spots it measured again, so the old launch angle's values would stay for every spot that was left out.
- A `RETEST_SPOTS` list replaces the default sweep and its extra spots; set `NEAR_SPOTS` or `FAR_SPOTS` empty for the whole grid.

**Settings read at INIT.** `START_INDEX`: start the sweep at this position in the list of spots that will be visited, counted from 0, so 0 is its first spot; a value past the end means the last spot. The earlier spots stay in the list, and X can go back to them. `RETEST_SPOTS`: visit only these spots, a comma list of spot numbers with ranges, such as `8-10,22-30`; the spots keep their numbers; empty (the default) means the cell's default sweep below. `EXTRA_SPOTS`: extra positions as `x,y;x,y`, visited last and numbered from 101; each must pass the grid's rules. `CARRY_TRIMS` (off): start a spot with the previous spot's trims; otherwise they start at 0.

**Visiting order.** A serpentine over the columns (x), the column nearest the start first. Inside a column the spots are taken along y, beginning at the end nearer to where the column before finished.

**Driving.** At most 0.5 power to a spot. A spot driven to by hand counts as reached within 4 in. An angle trim is limited to 20 deg either way. A re-aim turns at no more than 0.3 power to within 0.25 deg, keeping the position within 1 in, for at most 2.5 s, and reports `RE-AIM OK` or `RE-AIM STUCK` (more than 0.4 deg left), with the degrees asked, turned and left. A (accept) is ignored, with a notice, unless the robot is at the spot; B (no shot) works from anywhere.

**The short straight hop** is clear when the robot's rectangle, grown by the planner's margin and turning steadily from its present heading to the spot's, touches no support and no flower stand (the stands not grown) at any half inch of the line, and stays inside the walls less 3 in.

**Log lines.**

- `FIRE spot <n> salvo <k>: pose (<x>, <y>, <deg> deg), aim heading <deg> deg (trim <t>), <d> in from <cell>, setpoint <s> (map <m>, trim <t>) | the slot counter holds <c>`, then `, the CS5 entry count <e>`, or `, CS5 is switched off (no entry count)` while `EntryCounter.CS5_PRESENT` is false (worded 2026-12-07; before, the tail named a `CS2 LAUNCH SENSOR` line that no longer exists since 2026-12-05)
- `GRID POINT <n> of <N>: spot (<x>, <y>)[ slid], <d> in, GOOD: speed <s> ticks/s (map <m> <t> trim), aim heading <deg> deg (geometric <g> <t> trim), <k> salvo(s) fired[ (UNVERIFIED)], pose (...)`, or with `NO SHOT possible` in place of the `GOOD: ...` part
- `GRID TABLE (x, y, distance in, speed ticks/s, angle trim deg, status G good / N no shot / - not done, salvos fired): {<x>, <y>, <d>, <speed>, <trim>, '<status>', <k>}, ...`
- `TRIM spot <n>: angle <t> deg, speed <t> ticks/s (aim heading <deg> deg)` at every trim

In the table, x and y are the spot's, and the speed is written only for a good spot; for any other it is `NaN`. `<N>` in `GRID POINT` is the number of spots that will be visited.

### 2.3 Launcher Offset Finder

**Purpose.** Measure the launcher's sideways offset, and separate it from any error in where the hive's cells are.

**Procedure.** No target lock. Drive by hand to a wall, line the launcher up with a cell's centerline by eye, launch, and **mark** a salvo as good, or as landed left or right. Repeat for all four cells, ideally at two distances each, reseeding the pose after long drives.

**Output.** Marks in the log with the pose at each launch. A PC tool computes, per cell, how far the cell center sat from the robot's front line; the offset is the mean of a hive's two cells, the hive error half their difference, and the trend with distance is an angle error.

## 3. Studies

Each study was built to answer one question from logged data.

| Study | Question | Method | Result so far |
|---|---|---|---|
| Launch Salvo Speed Study (removed 2026-11-17) | How fast should the pusher turn a salvo? | A copy of the competition TeleOp in which the driver's D-pad changed the pusher's power live | 0.37 turned a salvo in 1.0 s against 1.2 s at 0.30 with no change in flywheel dip; the team chose 0.30 |
| Flywheel Step Study | How fast does the flywheel follow a setpoint change? | The flywheel alone steps through a list of setpoints; each change is timed until the speed is in the launch band and has stayed there | ran twice on 2026-11-12 |
| Intake Count Study (was CS Pass Study) | Can CS5 count entering elements without slowing the loop? (2026-11-14) And, since 2026-12-03: do CS5 and the beam break in the reworked intake count the elements that really went in? | The real mechanisms with the intake in; CS5 read on its own thread; the operator presses a button per element fed as ground truth | the 2026-11-14 answer: yes at a 20 to 25 ms period with a small read, which led to the entry counter; the 2026-12-03 question was answered by 17 runs (2026-12-03 and 2026-12-05): CS5 does not count what goes in (74 of the 130 presses of 2026-12-05 got no CS5 entry, 27 entries had no press), the beam break read once per loop undercounts, and the beam break read on the CS5 thread (`BEAM_THREAD`) came closest (47, 18, 16 and 4 blocks for 46, 16, 16 and 4 fed in four runs); CS5 was then dropped as the count (2026-12-06, `COUNT_BY_ENTRIES` false) |
| Color Sensor Study | What do the track sensors CS1, CS3 and CS4 read after the track or lighting changes? | Four guided steps: empty baseline, an empty pusher sweep, a full baseline with 4 pollen, a slow reject | prints the new empty readings to paste into the element counter |
| Track Sensor Position Study (2026-12-07) | Where are the track sensors CS1 to CS3, in arm degrees, and how far is the arm's back behind its centre? The load fit needs both to about 3 deg ([load.md](load.md) section 7.1) | One pollen rests against the back of the arm. The arm goes backward from the HOLD in 2 deg steps, pushing the pollen past CS4, CS3, CS2 and CS1; all four sensors are logged at every stop | built, not run on the robot |

### 3.1 The match loop exists once

**The Launch Salvo Speed Study was removed on 2026-11-17** (target T6). It was a copy of the competition TeleOp, about 830 lines, made to change one number from the gamepad, and it had fallen behind the TeleOp: it lacked the FULL AUTO or COUNT ONLY choice, FULL arming the auto-launch, the launch grid switch, the flywheel position at Start and the stop of all mechanisms at the end. Its question is answered. The number it varied, the pusher's salvo power, is a live tunable value, so the same experiment is the competition TeleOp with that value edited in the Dashboard, and every run logs the value in force ([logging.md](logging.md)). The code is in the repository history.

**The rule from here on.** The match loop is written once and no opmode copies it.

- A study that needs match behavior with a variation is the competition TeleOp started with a **study option** chosen at INIT. The option may add bindings only on controls the TeleOp leaves free, add log columns, and change tunable values. It may not change the loop. The log's `SETUP` line names the option, so no study run can be mistaken for a match run. No study needs this today, so the option is not built.
- A study that needs only part of the robot (the Flywheel Step Study, the Intake Count Study, the Color Sensor Study) stays its own small opmode built on the subsystems.

**Color Sensors Test** is an older tool that measures the empty baseline and scores the classification thresholds against hand-set labels; the Color Sensor Study replaced it for baselines.

### 3.2 Controls and details of the studies and checks

All on gamepad 1.

| Opmode | Details |
|---|---|
| Flywheel Step Study | Setpoints in ticks/s: 1350, 1650, 1350, 1450, 1350, 1375, 1325, 1650, 1450, 1650, 1325; the list is run 2 times. The loop is padded to 28 ms, about the length of the TeleOp's loop (the TeleOp itself is not padded). A step has settled when the speed has stayed in the launch band 0.3 s; it ends 1.5 s after that, or after 8 s with `NEVER SETTLED`. A runs the sequence (again: restarts it); B stops it and the wheel. With it stopped, D-pad up / down steps the setpoint by 100 and right / left by 25; from off, any D-pad press spins up to 1350. One `STEP` line per change and a `STEP TABLE` at the end |
| Intake Count Study | **Since 2026-12-03 (ran four times that evening):** the three counts go side by side. B = one element fed is the ground truth; CS5 gets four live edge counts on the thread's samples, side by side (rules under test, 2026-12-03, the user): PROX (a rise of `PROX_HI` 7 over the empty proximity, re-armed at `PROX_LO` 5), COLOR (the same on the sum of the green, blue and red rises over their empty levels, `COLOR_HI` 60, `COLOR_LO` 30), EITHER (counts when either rises, re-armed when both are down) and BOTH (counts when both are up together, re-armed when either is down); the empty levels are measured in the first second, so start with the track EMPTY; `CS5 EDGE <rule> #n` lines with the rises that triggered them. The first numbers come from the hand tests of 2026-12-03 (a quiet color sum was at most +30; elements held in front gave +80 to +870; proximity rose only 5 to 31 over 95); the beam break is read by the mechanisms (`beam_blocked`, `beam_count`, `BEAM BREAK` lines). The screen shows `fed | CS5 edges | beam break`, the beam break's state and shortest block; each `FED` line and the final `COUNT SUMMARY` carry all three. At INIT it shows the beam break's pin level, so the polarity can be checked by hand before Start. CS5 is read whatever its switch says. Feed 1, 2, 3, 4 singly and in clumps. Otherwise as before: Intake IN throughout, flywheel at 500 ticks/s, loop padded to 28 ms. CS5 on its own thread every 20 ms, one 15-byte burst read per cycle; a `CS5 THREAD` line every 5 s. Sticks drive robot-oriented, right bumper precision. B = one pollen fed, A = one red nectar, X = one blue nectar (a `FED n (kind)` line, the ground truth; changed 2026-12-04). Y salvo; D-pad right automatic clear on / off (was X until 2026-12-04; while on, a salvo fires by itself when the slot count reads 4 or more, and not within 2 s of the last salvo); D-pad up / down setpoint by 20; left trigger intake OUT; left bumper intake on / off (added 2026-12-03, to hold an element in front of CS5 and the beam break by hand); Back clears a pusher fault. The A mark was removed 2026-12-04 (user: not useful); A now feeds a red nectar. **Since 2026-12-04 (ran from 2026-12-05), the feed wheel and the CS1 full flag (a hypothesis under test, user):** D-pad left turns the feed wheel (`FeedWheel`, the continuous-rotation servo `feedWheel`; it runs while the intake runs in, backwards at half of that while it runs out, and not while the pusher is locked; not in the hub configuration = not there) on and off. The question: with the wheel running, does CS1 reading an element for `CS1_FULL_DWELL_SEC` (1.0 s, a first guess) without a clear reading mean the track is full, so that a full flag needs neither CS2 to CS4 nor the CS5 count? The study logs every full signal side by side and judges them against the truth, `held_truth` = the B presses since the last salvo (press B for every element put in, also by hand; a salvo resets it; turn D-pad right off to keep four in): the CS1 flag (`cs1_occ`, `cs1_full` columns), the CS5 colour count since the last salvo (`cs5_color_held`), the counter, the beam break, and the wheel's power (`wheel_pw`). CS1 is read as in the TeleOp (a new reading about every 160 ms; a fast read was ruled out, the flag is about what lasts, not about a brief slosh). CS1 is not judged during a salvo and `CS1_IGNORE_AFTER_SALVO_SEC` (1.5 s) after it, and the pusher arm does not count as an element. Log lines: `CS1 OCCUPIED #n` and `CS1 CLEAR #n after s` (every stretch in which CS1 read an element, with the condition: wheel on or off, driving or still), `CS1 FULL on` (TRUE or FALSE against the truth, with the truth, the CS5 colour count, the counter and the beam break) and `CS1 FULL off`, `CS1 FULL NOT SEEN` (a salvo began with four really in and no flag), and at the end a `CS1 FULL SUMMARY` per condition (false-full times and seconds, stretches that never raised the flag and the longest, true onsets) and one for all, with the seconds from the fourth element to the flag. Nothing acts on the flag; AUTO_CLEAR still uses the counter. Planned runs: wheel on and off, 0, 2, 3 and 4 elements loaded, still and driving, each pair twice; later one with nectar. **The kind test (2026-12-04; ran on 2026-12-05):** the production color pipeline and `EntryClassifier` (with `EntryCounter`'s constants) run on the study's own CS5 samples; each entry is matched to a press by time (`MATCH_WINDOW_SEC` 1.5 s, judged `MATCH_SETTLE_SEC` 2.0 s after), and the log gets `KIND OK` / `KIND WRONG` per entry (truth, CS5's kind, shares and rise), `KIND EXTRA ENTRY` (no press), `KIND MISSED` (a press with no entry), a `LOAD ORDER` line before every salvo (the order fed against the order CS5 gave, and what CS1 to CS4 read) and a `KIND SUMMARY` confusion matrix with the nectar-read-as-pollen count (the error that jams) and the order matches. Since 2026-12-05 the beam break is also read fast (`BEAM_THREAD`, on): the loop reads it only once per loop (about 45 ms; blocks of 42 to 72 ms, and in the run of 12:15 six of 14 CS5 entries had no beam block), so the CS5 thread reads it with one hub command right after each burst (`BEAM_IN_CS5_THREAD`, default; `BEAM_POLL_MS` for a thread of its own), on the CS5 clock, and logs `BEAM THREAD blocked #n` / `clear after ... ms` lines, the `beam_thr` and `beam_thr_n` columns, `BEAM THREAD` statistics and a `BEAM COUNTS` line; the loop's own `BEAM BREAK` lines stay; ran from the 12:37 run of 2026-12-05. Each salvo picks its flywheel position from the presses since the last salvo (`POSITION_BY_LOAD`, true, 2026-12-05: the user saw the last pollen fall back down the track at the nectar position, and the pusher jammed at the first pollen's exit in the run of 11:38): a pollen-only load launches at the POLLEN position, a nectar-only load at the NECTAR position, a mixed load or nothing fed at `LAUNCH_AT_NECTAR_POSITION` (true, nectar; one position cannot serve a mixed load); a `LAUNCH POSITION` line logs the choice and the launch waits for the servo to settle; Start commands the pollen position. **Wheel rejection (2026-12-05; ran in the study's four runs of 12:57 to 13:29 that day: the gate rejected 15 stretches that never raised the flag, and the ungated flag went up 29 times falsely and 4 times truly; the same gate ran in 12 Mixed Salvo Test runs, 2026-12-05 17:45 to 2026-12-06 00:38):** CS1 can see the feed wheel (a passing paddle reads alpha up to 0.27 and 4 cm on an empty track; a wheel stopped in view failed the Pit Check), so the CS1 full flag counts only the time CS1 reads an element AND every sensor in `CS1_GATE_MASK` (default 12 = CS3 and CS4; not the pusher arm) does too (`CS1_GATE_DOWNSTREAM`); the ungated flag is still computed (`cs1_raw_full`, `CS1 FULL RAW on`, `CS1 FULL REJECTED by the gate`, `CS1 FULL GATE SUMMARY`) so both can be judged against the truth. **Colour shares in the samples (2026-12-05):** each sensor also logs its red, green and blue shares (`cs1_r`, `cs1_g`, `cs1_b` ... `cs4_b`) after its alpha, shift and distance, so the OTHER reads can be set against the classifier limits. **Colour-confirmed CS1 flag (2026-12-05; ran from the 13:29 run):** a third CS1 flag, CS1 ONLY (OTHER reads at CS2 to CS4 are real elements, 31 to 52 % of the nectar reads there): its dwell starts at the first POLLEN / RED / BLUE read of a stretch, OTHER reads then keep it going, a clear read ends it (`cs1_conf_full`, `CS1 FULL CONF on`, `CS1 FULL CONF SUMMARY`). In the 13:10 run all 8 false blips with three elements in read OTHER only. **Feed wheel assessment (right trigger, 2026-12-05; ran once, in the 12:57 run; `FeedWheelAssessment`):** with the track empty, a routine of about a minute blocks the loop (robot, intake and flywheel stand still), drives the wheel (stopped; 12 pulsed-and-parked positions; running forward at 0.25 / 0.5 / 1.0; backwards; stopped again) and reads CS1 directly at about 100 Hz (the counter reads it about 6 times a second), then optionally one hand-held pollen (B to go on; remove it afterwards) with the wheel stopped and running. It logs `WHEEL ASSESS` lines: per phase a RESULT (alpha, distance, element-like stretches by the counter's presence rule against an empty reference taken from the clearest stopped readings, their lengths and period), PARKED (how many stopped positions read as an element), SEPARATION (wheel against pollen per quantity) and every SAMPLE; right trigger again stops it. **What was fed (counted from the 17 runs' logs, 2026-12-07; the series was NOT fed as planned):** the 13 runs of 2026-12-05 hold 130 presses (72 pollen, 31 blue nectar, 27 red nectar) and 50 salvo loads, of which 15 had nothing fed; the loads were whole loads of one kind (PPPP 12, BBB 8, RRR 7, PPP 1, PPPPP 1), four mixed loads of three (BRB, RBB, RBR, RPP), BP once and a single red nectar once. The four runs of 2026-12-03 add 14 presses (no `LOAD ORDER` lines yet). So no kind was fed singly 10 times (a single element was a load once), no mixed load of four was fed, and the intake speed was never varied (the study has no setting for it: its intake is IN at the TeleOp's power); whether pairs touched is not in the logs. Kind result of those runs: 60 entries right, 4 wrong (one nectar read as pollen, three red nectar read as unknown), 74 presses with no entry, 27 entries with no press. The rest of that plan (10 or more of each kind singly, mixed loads of four in different orders, slower intake, touching pairs) was not fed; CS5 is no longer the count (2026-12-06) and the study is hidden (2026-12-07), so it is not continued unless asked. |
| Flywheel Position Test | Restored 2026-12-04 (first written 2026-11-15 on the deleted flywheel-servo-prototype branch). Sets and adjusts the two positions of the servo that moves the flywheel (`FlywheelPosition.SERVO_NAME` `fly_pos`): pollen and nectar. It starts from the SAVED values (`FlywheelPosition.POLLEN_POSITION` 0.45, `NECTAR_POSITION` 0.30, `REVERSED`) and shows each position against its saved value. INIT: D-pad left / right picks the servo (not the ramp's `depolLeft` / `depolRight`). Nothing moves until the first A, B or Y. A pollen, B nectar, Y switch; D-pad up / down changes the position being adjusted by 0.01 (left bumper 0.05, right bumper 0.002) and the servo follows at once; D-pad left puts it back to the saved value; X reverses the direction; right trigger held swings between the two about every `SWING_SEC` (1.0 s) to time the travel (`TRAVEL_TO_NECTAR_SEC`, `TRAVEL_TO_POLLEN_SEC`). The screen and a `FLYWHEEL POSITIONS` log line give the values to paste into `FlywheelPosition`; a change lasts only until the app restarts. It fires nothing: to judge a position by launching, set it here, then launch from the Intake Count Study or the TeleOp. Not run since it was restored |
| Launch Trim | **2026-12-05; ran three times that day, 13:51 to 14:13.** To check the launch angle and speed by hand: field-oriented driving and manual aim (no target lock) from an auto start pose picked in INIT (D-pad: the REAR wall start of Solo and Daryl, or the AUDIENCE wall start of Blaser's Gambit; blue assumed). The flywheel runs at the TeleOp's speed for the pose (2-D grid, else 1-D map, else 1350) plus a speed trim kept separately for POLLEN (X) and NECTAR (B), D-pad up / down; D-pad right / left trims that type's flywheel position (the launch angle) live. Y fires, A records a `LAUNCH POINT` line, RB is fine aim, LB makes the steps coarse. Log: `TRIM`, `LAUNCH requested`, `TRIM SALVO`, `LAUNCH TRIM AT THE END` (the two trims and the two positions to paste into FlywheelPosition). |
| Mixed Launch Study | Restored 2026-12-04 from the deleted flywheel-servo-prototype branch; not run. Launches a hand-loaded, typed mix of pollen and nectar either in small steps (STEP: where each element leaves, and the room at each type change) or whole (RUN: stopping only where the type changes); see [mixed-launch-study.md](mixed-launch-study.md) for the controls and the tests. Uses the pusher position control ([pusher.md](pusher.md) section 8) and the flywheel position servo (`FlywheelPosition.toggle`, added for it) |
| Mixed Salvo Test | 2026-12-05; ran 16 times, 2026-12-05 17:00 to 2026-12-06 00:53. Fires the production mixed salvo (`subsystems/MixedSalvo`) on a load labelled by hand, in one loop: the intake runs from Start, X pollen / B nectar label each element, RB is the one button (the intake stops, the flywheel spins up for the first type, the salvo runs, the arm goes back to the nearest HOLD, the flywheel stops, the labels clear and the intake runs again). In the salvo the arm goes forward in one move per run of one type, stops only where the type changes (predicted exit of the last element + MARGIN 15), and the servo and the flywheel speed (pollen, or + NECTAR +) follow the type; the last move goes to FINISH 400 (a pollen salvo's end). Stall of the flywheel or a pusher fault stops it. D-pad left / right give the verdict. The load order is typed for now: the sensed order is not yet trusted for nectar (the track sensors' kind accuracy on nectar has not been measured, CS2's baseline is provisional) and a wrong order puts an element at the wrong servo position. Same numbers as the study's RUN (OFFSET -20, slow default 750 / +0). It also reads the track color sensors CS1 to CS4 (not CS5) and logs the stored baselines, each stack change with every sensor's shift, alpha and distance, an ORDER CHECK (labels against the sensed order) at each launch, and the track after the salvo; when a nectar is sensed (or a B labelled) the arm waits `NECTAR_WAIT_DEG` (30) forward of the HOLD so the track is longer, and returns to the HOLD after the salvo. Any one firmly seen nectar triggers it: a track sensor reading a coloured nectar (red or blue, not OTHER) for `NECTAR_WAIT_CONFIRM_SEC` 0.2 without a break, or a B label at once (`NECTAR_WAIT_ON_UNCLASSIFIED`, off, would also count OTHER, which an all-pollen load shows for a moment); the move starts from the HOLD or from anywhere up to `NECTAR_WAIT_BEYOND_DEG` 20 past the wait angle (an arm within `NECTAR_WAIT_TOL_DEG` 3 of it counts as waiting, an arm further beyond logs NECTAR WAIT NOT POSSIBLE), and an arm pushed more than `NECTAR_WAIT_DRIFT_DEG` 10 off the wait position goes back to it. The pusher's zero is ASSUMED at HOLD at every init (`Reference.ASSUME_AT_HOLD`, not the saved zero of the previous opmode). After every finished salvo the arm must come to rest within `FIRM_HOLD_TOL_DEG` 1.5 of the HOLD (the move is repeated up to `FIRM_HOLD_TRIES` 3 times; a halted salvo still waits for Back + Y), and then the production pusher check (`PUSHER_CHECK_AFTER_SALVO`, `PusherCheck`: park in front of CS4, sweep and correct the zero if a belt tooth skipped) runs once the track reads empty (skipped after `CHECK_WAIT_SEC` 5 if it does not); the intake comes back on after it. The track holds arc length, not four elements: the intake stops when the held elements (the larger of the labelled and the sensed width, W_POLLEN 57.5 and W_NECTAR 85.1 deg each) plus one more pollen would pass `TRACK_CAPACITY_DEG` (270, a first guess between 257, which launched, and 285, which failed: two nectars and two pollen), so two nectars stop at three (`CAPACITY_STOP_ENABLED`; `TRACK FULL BY WIDTH` in the log). A load of four that does not fit (three or more nectars, or two nectars with a pollen labelled fourth) is not launched as it is: at RB the fourth is cleared first (`CLEAR_FOURTH_ENABLED`, `CLEAR 4TH` in the log). `CLEAR_RETAIN` (the user's sequence, untested): the feed wheel backward with the intake stopped `CLEAR_WHEEL_BACK_SEC` 2.0, the wheel stops and the intake runs out `CLEAR_INTAKE_OUT_SEC` 0.10, then the wheel runs forward again with the intake stopped; the three are launched and the fourth is labelled again after the salvo, when the intake takes it. Not retain: the wheel backward and the intake out until CS1 reads clear (at most `CLEAR_EJECT_SEC` 2.0), the fourth is gone. A cancels it. The LAUNCH-READY angle depends on the load (`MixedSalvo.launchReadyDeg`: the first element's predicted exit less `READY_MARGIN_DEG` 30, at most `Pusher.LAUNCH_READY_DEG` 141, at least 0; NNNN 45, PNPN 91, PPPP 141): on RB the arm goes forward to it while the flywheel spins up, the nectar wait angle is never beyond it, and `MixedSalvo.start` refuses when the arm already rests within `START_MARGIN_DEG` 15 of the first element's predicted exit. The beam break is read like the Intake Count Study does, so the data lines up with the other counts and the full detection: a `BeamThread` (`subsystems/BeamThread`, `BEAM_THREAD` true, `BEAM_POLL_MS` 3) sends the hub's digital-input command itself and logs each change as `BEAM THREAD blocked #n at clock ...` / `clear after ... ms`, paused whenever the flow is not INTAKE; the sampler has `beam_blocked, beam_count` (once per loop) and `beam_thr, beam_thr_n` (thread); at each RB the log gives the thread's count and the once-per-loop count since the last launch beside the label count, and `BEAM THREAD SUMMARY` at the end. It also logs the CS1 FULL FLAG of the Intake Count Study (`subsystems/Cs1FullFlag`: CS1 reads an element for `DWELL_SEC` 1.0 with the feed wheel running; three flags: gated by `GATE_MASK` 12 (CS3 and CS4 must agree), raw (CS1 alone) and colour-confirmed): `CS1 OCCUPIED` / `CS1 CLEAR` stretches, `CS1 FULL ... on / off`, columns `cs1_occ, cs1_raw, cs1_full, cs1_conf`, and at each RB a `CS1 FULL CHECK` that judges the whole load since the last launch against the label count (a full load is 4: FULL SEEN / FULL MISSED; a smaller load with the flag up: FALSE FULL), because the labels come long after the elements; `CS1 FULL SUMMARY` at the end. CS1 is not judged while a salvo runs or for `CS1_IGNORE_AFTER_SALVO_SEC` 1.5 after the arm is back. Nothing acts on the flag. SENSORS ONLY (`SENSED_ONLY`, default true; the user, 2026-12-05: no labelling): the load is the steady reading (`STACK_STEADY_SEC` 0.25) of CS1 to CS4, first out first (P pollen, N nectar of either colour, ? unclassified, launched as a nectar and shown as ?; the pusher arm is not an element), rebuilt every loop while the flow is INTAKE and frozen from the RB press until the load is done. RB is the single launch button, pressed only when the displayed DETECTED LOAD looks right (it is ignored while the reading still differs from the steady one, and refused when the sensors read nothing); the 4th-element clear, the launch-ready angle, the nectar wait and the width stop all use that load (a label no longer triggers the nectar wait). X logs `DETECTION BAD #n` at any time (the steady and the instant reading, the stack, the count, the beam break counts since the last launch, the CS1 flags, each sensor's shift, alpha, distance and shares); B and Y do nothing. After a clear the load is read as the sensors show it at that moment; if they still read a problem load of four the opmode neither clears again nor launches (it waits for RB). The clear of a fourth that does not fit starts by itself in this mode (`AUTO_CLEAR_ENABLED`, the user 2026-12-05 after a 19:39 run that read NPNP for 40 s and did nothing, because the clear waited for RB): the steady load is a problem load for `AUTO_CLEAR_HOLD_SEC` 0.5 with the arm at rest and no move running; one try per load (`AUTO CLEAR 4TH` in the log), and the three that stay wait for RB; if the sensors still read a problem load after the try, `AUTO CLEAR: the sensors still read ...` is logged and nothing more happens by itself. `SENSED_ONLY` false restores the hand labels | SEEDED BAND AND ELEMENT BOOST (2026-12-06; ran in the runs of 00:38 and 00:53 that night, hub clock: `control SEEDED_BAND, boost on` in their `MIXED SALVO elements` lines): the numbers (Back + D-pad) gain SEEDED BAND (0 bang-bang, 1 seeded; applied with `Flywheel.setControlModeOverride`, cleared at the end) and ELEMENT BOOST (0 / 1; `MixedSalvo.BOOST_ENABLED`); the defaults are now the real speeds (pollen 1450, nectar +100, seeded and boost on) instead of 750 / +0. `MixedSalvo` turns the flywheel boost on while the arm moves, from `BOOST_PRE_*_DEG` before each element's predicted exit to `BOOST_POST_*_DEG` after it with that element's own margin (the Shot Consistency Test values: pollen 0.35, 25 / 40; nectar 0.40, 30 / 40), off in a WAIT, and writes a `MIXED SALVO elements` line when the salvo ends: per element the filtered speed met when the arm is `MEAS_PRE_DEG` 25 before its exit (against the target of its type) and the dip to `MEAS_POST_DEG` 50 after it. The seeded trim holds its adaptation for 1 s after the target steps by more than 20 ticks/s (`Flywheel.ADAPT_HOLD_*`), so pollen/nectar steps do not drag it. The comp TeleOp selects the seeded band too since 2026-12-06 (`Mechanisms.SEEDED_BAND_IN_TELEOP`); its one run since, 2026-12-06 01:00, logged the seeded band with the boost on in its mixed salvos. RAW SPEED GATE (2026-12-06; ran in the 00:53 run and in the 01:00 TeleOp that night, hub clock; the log has no line of its own for the gate, but all 24 group starts of those two runs (9 and 15) had the raw speed within 0.98 to 1.02 of the group's speed, where the 00:38 run, built without the gate, started 5 of 19 outside that, two of them at 1300 of 1450): a group starts only when the latest raw flywheel reading is at least `MixedSalvo.RAW_START_FRACTION` 0.98 of the group's speed as well as the filtered speed being in the band (the 00:38 NPNN run moved on with the wheel at 1300 of 1450 because the 5-reading mean still read in-band, and the pollen met 1392 and 1372); not used with the speed sensor overridden or lost; `BAND_TIMEOUT_SEC` still ends the wait; `RAW_GATE_ENABLED` false returns to the band alone. The gate also checks from above (`RAW_START_HIGH_FRACTION` 1.02: after a nectar the wheel is above the pollen speed and only coasts down; the 00:38 NPPN pollen met +30 and +42), and a nectar that is followed by a pollen gets NO boost (the target steps down after it and the wheel only coasts down; the pollen elements keep theirs; `BOOST_BEFORE_DOWN_STEP` true restores it).
| Track Sensor Position Study | **2026-12-07; builds, not run.** A starts a pass (the arm must be at rest at a HOLD); B stops it where it is; Y takes the arm forward to the HOLD; X clears a pusher fault; right trigger held runs the intake and the feed wheel IN (to send the pollen up to the arm), left trigger held runs the intake OUT. **Procedure:** track empty, arm at the HOLD; one pollen in, hold the right trigger until CS4 reads it; A. The pass takes about 80 s and the arm then returns forward to the HOLD by itself, leaving the pollen near the entrance; hold the right trigger again before the next pass. **What is measured:** a sensor stops seeing the pollen when the pollen's front, which is the arm's back, has passed it; that arm angle is the sensor's edge. The pollen moves with the arm, so each sensor is at 326.7 + (its edge less CS4's edge), and the arm's back is 360 + CS4's edge - 326.7 behind the arm's centre (the GAP). The sensors' places do not depend on the pusher's zero; the GAP does, so the pass also logs where CS4 saw the arm itself (expected centred at -33.3 deg). **"Sees the pollen"** is judged from the raw values (a colour change of 0.05 or more, green at least 1.40 times blue, red at most 0.35), not from the slot letter, which is debounced. **Reading the result:** two or three passes that agree to a few degrees are a measurement; passes that differ mean the pollen did not stay on the arm's back. The screen shows the last pass; `python tools/logs/load_fit.py positions <log>` gives every pass and the median ([tools.md](tools.md) section 4.1). **Settings:** `STEP_DEG` 2, `END_DEG` -206 (the pollen's back end is then about 14 deg short of the entrance), `READS_PER_STEP` 3 fresh reads of each sensor per stop, step speed 60 deg/s at 0.35 power at most, `FEED_WHEEL_RUNS` true (as in a match). The flywheel is never run and the arm never brings the pollen near it. A pusher stall ends the pass. Not known until it is run: whether the arm's back pushes a pollen backward cleanly all the way to CS1 |
| Pusher Index Test | Restored 2026-12-04 from the same branch; not run since the merge. Steps the arm by the position control (PID) in small steps with a flywheel running and elements loaded, to see where they leave and how the arm lands; it was the test that found the loaded steps stopping short and the hold latch ([pusher.md](pusher.md) section 8) |
| Color Sensor Study | A starts the step shown, and stops a running one. D-pad left / right goes to the previous / next step, between steps only. Right bumper logs a note. Holding X runs the intake IN to load pollen, between steps only. The baselines hold still about 8 s; the sweep and the slow reject turn the pusher backward one full turn at 0.15 power, open loop, and are given up after 25 s, or after 2 s if the arm has not moved 5 deg. One sensor is read every 25 ms. The pusher must be at HOLD at INIT |
| Color Sensors Test | A captures the empty baseline; Back clears it. B turns the sensor LEDs on / off. X switches between one sensor per loop and all four every loop. D-pad up / down selects a sensor and left / right sets its label; left bumper sets every label to NOTHING. Y starts / stops recording against the labels; right bumper clears the counts |
| Launcher Offset Finder | At INIT, D-pad right / left chooses the BLUE / RED default start. Sticks drive as in the TeleOp; left bumper is precision. Right trigger: intake IN, even when full; left trigger: OUT. A launches. Y marks a good salvo; D-pad left / right marks one that landed left / right. X held 1 s reseeds. The speed is for the nearest of all four cells; the flywheel runs from Start; there is no speed trim. Each launch logs a `LAUNCH` line with the pose, the nearest cell, the distance, the bearing and how far to the left of the robot's front line the cell's center sits. A mark logs `MARK good`, `MARK landed LEFT` or `MARK landed RIGHT`, then ` | AT THE LAST LAUNCH: <that launch line> | NOW: <the same for the present pose>` |
| Pinpoint Push Test | Three guided pushes with the drive motors floating: forward about 6 in (expect +x), left about 6 in (expect +y), counterclockwise about 45 deg (expect + heading). A step is judged once the push reads 6 in, or the turn 45 deg. A skips a step; Back applies the settings again, zeroes the pose and restarts |
| Pinpoint Offset Check | A starts or reruns the spin; B stops at once. The robot spins 3 turns at 0.25 turn power (45 s at most) and the position is sampled at every half turn. Each sample taken half a turn into a revolution, less the mean of the samples before and after it (which removes a steady drift), is the far point of the offset error's circle, (-2 ey, 2 ex): ex is the error along the forward axis, which follows the x offset, and ey along the strafe axis, which follows the y offset. The net drift per full turn is reported apart. The sign of the correction has not been verified on hardware |
| Pit Check | A runs a step, or says what was seen was right; B says it was wrong; X skips; Back stops everything and ends |
| The tuners | B is the kill switch. Axial: (0, 0) and (48, 0) in turn. Lateral: (0, 0) and (0, 48). Heading: 0, 135, -135, 20, -20, 175, -175, 90, -90 deg in turn |

## 4. Drive and odometry

### 4.1 Pinpoint Push Test and Pinpoint Offset Check

For when a pod or the Pinpoint is moved or rewired.

- **Push Test:** push the robot forward, sideways and around by hand; the opmode checks the sign of each axis and so the pod directions.
- **Offset Check:** spin the robot in place several turns; the wobble of the reported position and the per-axis error estimates give the pod offsets to put in the chassis profile.

### 4.2 Tune - Axial, Lateral, Heading; Auton Verify

- **Tuners:** each drives a repeating pattern (48 in forward and back, 48 in strafe, a turn pattern) with *drive to pose* so its gains can be adjusted live in the Dashboard. One button is a kill switch.
- **Verify autos:** drive 48 in and back, forward or sideways, to confirm the tuned gains by the final error.

These have **not** been used to tune `ROBOT_1`; the drive-to-pose gains are still starting values.

**Logging (built 2026-11-17, not run on the robot).** The three tuners write a run log, kind `bringup`: the gains at the start and again whenever a Dashboard edit has changed them (`TUNE gains` lines), every leg's `DRIVE` lines with its time, final error and overshoot, and a row every 50 ms with the pose and the command sent. The verify autos still write no log. They stay for what they are good at: comparing the Pinpoint's answer with a tape mark on the floor.

### 4.2.1 Drive Acceptance

**Status:** built 2026-11-17 for target T2 ([motion.md](motion.md) section 2.1). **Run on the robot 2026-11-19 21:32 (build 60e5cbe, 119 s): ALL PASS, 6 tests of 10 runs, with the gains of 2026-09-14 and the static friction term on** (results in motion.md section 2.1). It is shown on the Driver Station.

**Purpose.** Drive the acceptance test of *drive to pose* and report every number of it, so a tuning session ends with a verdict and a record. The tuners find the gains; this opmode judges them.

**Setup.** Any clear floor. The start is (0, 0, 0 deg) wherever the robot stands at INIT, and it must stand still from INIT to Start. It needs 48 in clear ahead and to its left, with a margin, and room to spin. No mechanism moves.

**Tests.** Each is one move driven 10 times, out and back in turn. Every run is one leg with the static friction term on, and is measured.

| # | Move | Time allowed |
|---|---|---|
| 1 | 48 in forward | 3.2 s (48 in at 22 in/s, plus 1.0 s) |
| 2 | 48 in strafe, to the robot's left | 3.8 s (a strafe is taken as 0.78 of that speed) |
| 3 | turn 90 deg | 1.75 s (at 120 deg/s, plus 1.0 s) |
| 4 | turn 180 deg | 2.5 s |
| 5 | 12 in forward (the stall case) | 1.5 s |
| 6 | turn 5 deg (the stall case) | 1.5 s |

**Controls (gamepad 1).**

| Control | Effect |
|---|---|
| D-pad up / down, in INIT | the first test, to go on from an earlier run |
| Hold right bumper | the robot drives only while it is held. Letting go stops it at once; the run in progress is void and is driven again |
| X | skip the current test. It is reported as SKIPPED, never as a pass |

**Behavior.**

- Before each run the robot rests 0.6 s and the battery is read at rest. A run below 12.0 V is driven and logged but **not counted**.
- If the robot is not within tolerance of a run's start, an unmeasured leg takes it there first, so every run starts from the same place.
- A leg's time cap is the larger of the default cap and its time allowed plus 1 s, so a slow leg is told apart from one that never settles.
- **Fence:** a robot more than 15 in outside the rectangle between a test's two poses ends that test as a FAIL and is driven back to the start.

**Verdict for each test.**

| Verdict | When |
|---|---|
| PASS | 10 counted runs, all settled, and the worst final error, overshoot and time are inside the limits |
| FAIL | any of those is outside its limit, or the fence ended the test. The reasons are listed |
| INCOMPLETE | fewer than 10 runs counted (the battery) |
| SKIPPED | the operator skipped it |

**Output.**

| Line | Content |
|---|---|
| `ACCEPT run` | one per run: settled or timed out, the time and its limit, the final error, the overshoot, the battery at rest |
| `ACCEPT TEST` | one per test: the verdict and its reasons; settled and timed-out counts; worst and mean final error; worst overshoot; worst time against its limit; lowest battery at rest; runs not counted and void |
| `ACCEPT RESULT` | ALL PASS, FAILED or INCOMPLETE, with the tests that are not a pass |
| `ACCEPT GAINS` | the gains and limits of *drive to pose* in force, as one line ready to paste into the code, with the hub's date |

The settings dump at Start records the gains and this opmode's limits. A row is written on every loop: the pose, the command sent, and the test, run and phase. The screen shows the current test and run, the last run's numbers and one line per finished test.

| Name | Value |
|---|---|
| Runs per test | 10 |
| Long move / short move / small turn | 48 in / 12 in / 5 deg |
| Final error limit | 1.0 in, 2.0 deg |
| Overshoot limit | 1.5 in, 5.0 deg |
| Time allowed: travel speed / strafe ratio / turn rate / margin | 22 in/s / 0.78 / 120 deg/s / 1.0 s |
| Time allowed, short tests | 1.5 s |
| Battery at rest, at least | 12.0 V |
| Rest before a run | 0.6 s |
| Fence | 15 in |
| Time cap of an unmeasured leg | 6.0 s |

All are tunable values with these proposed numbers as defaults. They are to be settled at the tuning session, and every log records what they were.

**Where it differs from the first proposal.** The log kind is `bringup`, not `drivetest`, because the drive model tools read the latest `drivetest` log. The verify autos are kept. The battery limit is Pit Check's 12.0 V at rest, not 12.5 V: a battery sags below 12.5 V within one session.

### 4.3 Drive Characterization

**Purpose.** Measure the drive itself (speed, acceleration, braking, coasting, turning, dead zones) to build the simulation model behind the grid routes.

**Procedure.** The robot drives 34 open-loop tests by itself on one alliance's half, along a lane parallel to the wall, each run starting where the last ended. The tests cover stops from speed (braking at zero power, coasting on a small power, dropping to a lower power, reversing), turning while rolling, direction changes, steady speeds forward and strafing, spins, creeping at small powers, and two random sequences as a check.

**Safety.**

- The driver must **hold** a bumper the whole time; letting go zeroes the power at once. Holding again restarts the current test.
- A **geofence** ends a run when the footprint, or the footprint where the robot would stop, would cross a wall, the center line, the hive or a flower.
- No mechanism moves.

**Output.** A log row on every loop (section 1.5 of [logging.md](logging.md)). PC tools fit the drive model from it.

**Controls.** At INIT, D-pad right / left chooses the blue / red half (nothing moves until one is chosen) and up / down the first test. The bumper to hold is the right one. X skips a test.

**Events the tools read:** `DRIVE TEST <n> of 34: <name>; start ...`, `DRIVE TEST <n> segment <k> of <m>: ... -> robot powers forward <f>, left <l>, turn <t>`, `DRIVE TEST <n> GEOFENCE (<reason>)`.

**The area** (blue frame; a red robot's pose is rotated first). A lane along x at y = 46, from x = -54 to +54: a run starts at the end the robot is nearer and drives to the other, so one test ends where the next starts. Spot tests are at x = +40 or -40 on the lane, whichever is nearer.

**A test:** drive to its start under position control (at most 0.6 power, to within 2 in and 2 deg), wait until the robot is still (slower than 2 in/s and 10 deg/s for 0.25 s; the wait is at most 1.5 s), then run its segments. The robot is seeded at the TeleOp's default start of the chosen half. At a spot it faces along the lane. Every test ends with a zero-power segment. When that is over the next test begins at once, with its own drive to the start and its own wait for stillness: there is no other pause between two tests. A geofence stop jumps to the test's closing zero-power segment, which is still run and logged, and the test counts as stopped. Letting go of the bumper pauses; holding it again resumes a drive to the start, and restarts from its start a test that was resting or running. The `phase` column is one of `MOVE`, `REST`, `RUN`, `PAUSED`, `DONE`. A segment is one constant command, turned into robot-frame powers once, when it starts. On the lane the command is (along the lane, across it toward the alliance wall, turn toward the alliance wall); at a spot it is the robot's own (forward, left, turn). A segment ends after its time (3.0 s unless stated), or earlier on its own condition.

**The geofence** stops a run at once when the footprint, or the robot where it would stop at 200 in/s², would cross a wall (68 in), the center line (y = 4), the hive (|x| under 22.5 with y under 28) or a flower stand grown by 3 in.

**The 34 tests**, most important first. *Heading* is the robot's heading against the direction of travel: 0 front first, 180 rear first, 90 or -90 strafing. A single number is the power along the lane. *Until the stop needs N* means until the lane left, less 6 in, is the distance to stop at N in/s². *Stop* is zero power.

| # | Test | Heading | Segments |
|---|---|---|---|
| 1 | stop: brake from 0.85, front first | 0 | 0.85 until the stop needs 250; stop 0.8 s |
| 2 | stop: brake from 0.85, rear first | 180 | as test 1 |
| 3 | stop: coast on 0.2 from 0.85 | 0 | 0.85 until the stop needs 80; 0.2 until slower than 12 in/s (0.1 to 2.0 s); stop 0.6 s |
| 4 | stop: coast on 0.2 from 0.85, rear first | 180 | as test 3 |
| 5 | stop: drop from 0.85 to 0.45 | 0 | 0.85 until the stop needs 55; 0.45 for 0.6 s; stop 0.6 s |
| 6 | stop: reverse 0.4 from 0.85 | 0 | 0.85 until the stop needs 160; -0.4 until slower than 10 in/s (0.05 to 0.6 s); stop 0.6 s |
| 7 | stop: brake from 0.85, strafing | -90 | as test 1 |
| 8 | stop: coast on 0.2 from 0.85, strafing | -90 | as test 3 |
| 9 | stop: brake from 0.6 | 0 | 0.6 until the stop needs 250; stop 0.8 s |
| 10 | stop: coast on 0.2 from 0.6 | 180 | 0.6 until the stop needs 80; 0.2 until slower than 12 in/s (0.1 to 2.0 s); stop 0.6 s |
| 11 | roll at 0.85 + turn 0.5 for 0.25 s | 0 | 0.85 for 80 in; (0.85, 0, -0.5) for 0.25 s; stop 0.8 s |
| 12 | the same, rear first | 180 | as test 11 |
| 13 | roll at 0.85 + turn 0.3 for 0.3 s | 0 | 0.85 for 80 in; (0.85, 0, -0.3) for 0.3 s; stop 0.8 s |
| 14 | roll at 0.85, then zero power + turn 0.5 | 0 | 0.85 for 80 in; (0, 0, -0.5) for 0.4 s; stop 0.8 s |
| 15 | roll at 0.85, then 50 deg toward the center line | 0 | 0.85 for 80 in; (0.55, -0.65, 0) for 0.3 s; stop 0.8 s |
| 16 | the same, rear first | 180 | as test 15 |
| 17 | roll at 0.85, then a dash corner | 0 | 0.85 for 80 in; (0.2, -0.3, -0.5) for 0.3 s; stop 0.8 s |
| 18 | step forward 0.3 | 0 | 0.3 for at most 3.0 s; stop 0.6 s |
| 19 | step forward 0.5 | 180 | 0.5 for at most 3.0 s; stop 0.6 s |
| 20 | step forward 0.7 | 0 | 0.7 for at most 3.0 s; stop 0.6 s |
| 21 | step forward 1.0 | 0 | 1.0 for at most 3.0 s; stop 0.8 s |
| 22 | step strafe 0.4 | -90 | 0.4 for at most 3.0 s; stop 0.6 s |
| 23 | step strafe 0.7 | 90 | 0.7 for at most 3.0 s; stop 0.6 s |
| 24 | step strafe 1.0 | -90 | 1.0 for at most 3.0 s; stop 0.8 s |
| 25 | step diagonal 0.7 | -45 | 0.7 for at most 0.8 s; stop 0.6 s |
| 26 | spin 0.3 | spot | turn 0.3 until turned 300 deg, at most 2.0 s; stop 0.6 s |
| 27 | spin 0.5 | spot | turn 0.5 until turned 400 deg, at most 1.5 s; stop 0.6 s |
| 28 | spin -0.7 | spot | turn -0.7 until turned 450 deg, at most 1.2 s; stop 0.8 s |
| 29 | spin 1.0 | spot | turn 1.0 until turned 500 deg, at most 1.0 s; stop 0.8 s |
| 30 | creep forward 0.08 / 0.12 / 0.16 | 0 | each power for 0.7 s; stop 0.4 s |
| 31 | creep strafe 0.08 / 0.12 / 0.16 | -90 | each power for 0.7 s; stop 0.4 s |
| 32 | creep turn 0.05 / 0.08 / 0.12 | spot | each turn power for 0.7 s; stop 0.4 s |
| 33 | random A | spot at x = +40 | 12 random commands of 0.25 s (along up to 0.5, across up to 0.3, turn up to 0.6 either way; random seed 11); stop 0.6 s |
| 34 | random B | spot at x = +40 | the same with random seed 12 |

In tests 11 to 25, 30 and 31 each moving segment also ends when the stop needs 250, so a run cannot reach the lane's end.

The random tests draw each command from Java's `Random` started with the seed, three uniform draws from 0 to 1 per command in the order along, across, turn: along = draw - 0.5, across = 0.6 x (draw - 0.5), turn = 1.2 x (draw - 0.5).

## 5. Auto Waypoint Marker

**Purpose.** Collect poses for writing autos.

**Procedure.** Choose a start at INIT, drive by hand, and press a button to **mark** the current pose. Each mark is logged and shown as a ready-to-paste pose with the ramp state. A second button logs a numbered **check** at a spot whose true position is known, to test the odometry. Two buttons deploy and stow the ramp; a held chord reseeds to the start. There is no undo.

**Controls** (gamepad 1). At INIT, D-pad right / left chooses the blue start (rear wall, y +16) / the red start (audience wall, y -16); nothing drives until one is chosen. Right trigger is precision. A marks: `MARK <n>: x <x>, y <y>, heading <deg> deg, ramp <state> | <the pose as a line to paste>`. B logs a `CHECK <n>` the same way. X / Y deploy / stow the ramp. Left bumper + right bumper held 1 s reseeds to the start.

## 6. Telemetry Font Test

**Purpose.** Find out what the Driver Station screen can display.

**Procedure.** Pages of test patterns (sizes, headings, styles, colors, widths, line counts, and three mock-ups of the match screen) in each of the Driver Station's display formats (HTML, MONOSPACE, CLASSIC). No hardware is used. D-pad right / left changes the page and A the format.

**Finding.** Only the HTML format formats text. Nested "big" and "small" tags change size; font-size attributes and background colors are ignored; about 15 to 16 lines of about 36 characters fit; longer lines wrap. The match screen is built on this ([teleop.md](teleop.md)).

## 7. Removed opmodes

The Launch Salvo Speed Study (section 3.1), earlier bring-up opmodes for each actuator, a hardware check, a chassis info screen, a launch test and the pusher sensor tools were deleted once their job was done or absorbed by Pit Check. They are in the repository history, not in this specification.

- **Shot Consistency Test** (`ShotConsistencyTest`, TeleOp, group Bring-up, 2026-12-05; ran eight times, 2026-12-05 23:14 to 2026-12-06 00:26). How alike are the ELEMENTS of one salvo with the flywheel OPEN LOOP at a hand-set power? The flywheel runs `Flywheel.setManualPower` (the written power is the set power, no speed control or encoder-lost check; the encoder is read and logged; `isInLaunchBand` is true once the power has not changed for `MANUAL_STEADY_SEC` 2.5 s and the speed is above 200 ticks/s: a timer, since the speed readout is too coarse to judge "steady" from). The rest is the real `Mechanisms` (intake always in, the pusher salvo; the load keeper, pre-ready and jam recovery are off as in the other bring-ups). Driving is field-oriented as in the TeleOp (BLUE assumed, the Launch Tuner start pose), the cell is the closer of blue's two, and the target lock (driver right bumper) aims with the 2-D launch grid's residual where it has data. The lock only aims the robot: the pusher does not park forward (the 23:21 run re-parked it at 152 deg after the first salvo with the lock still on, and the intake could not load), so every salvo starts from the HOLD. The screen shows the grid's saved speed and aim for the spot as a reference only. Controls (power ones from either pad): D-pad up/down set power +-0.05 (`COARSE_STEP`), right/left +-0.01 (`FINE_STEP`), X spin/stop, Y POWER or VOLTS mode (VOLTS writes set power x 12 V / battery), B flywheel servo POLLEN or NECTAR (for an all-pollen or all-nectar group), driver A fire (waits for ALIGNED with the lock on), LB outtake, Back clears a pusher fault (hold 1 s reseeds the pose); power capped at `MAX_POWER` 0.90 and ramped at `RAMP_PER_SEC` 1.0. No tagging: shots are judged by eye. CLOSED-LOOP MODES and POWER MAP (2026-12-05; ran from the 23:49 run): Y (either pad) cycles OPEN LOOP / BANG-BANG / SEEDED BAND (not during a salvo; POWER / VOLTS moved to gamepad 2 right bumper), and the right trigger (either pad) toggles the element boost for the run (`BOOST_ENABLED` is where it starts; the SHOT key says "boost" or "noboost" so the SHOT TABLE keeps them apart). In the closed modes the flywheel runs `Flywheel`'s own control to a TARGET SPEED (`START_TARGET_SPEED` 1500; D-pad up/down 50, right/left 10 ticks/s, capped at `MAX_TARGET_SPEED`), the launch waits for the normal launch band, the 2-D launch grid is switched off in `Mechanisms` (it would override the target; the aim is read from the grid directly as before), and `Flywheel.setControlModeOverride` picks the law (cleared at the end). In SEEDED BAND with the boost on the upper command is raised (`Flywheel.setBoost`) per kind (2026-12-06): margin 0.35 / 0.40 (pollen / nectar, `BOOST_MARGIN_POLLEN` / `BOOST_MARGIN_NECTAR`, passed with `Flywheel.setBoostMargin`; the center is about 0.62, so 0.40 is full power), from 25 / 30 deg before each element's predicted exit to 40 deg after it (the last element's dip bottoms out 20 to 45 deg after its exit). The SHOT key and line carry the mode, the target, the mean speed met minus the target and the trim; the sample rows add `fly_target,fly_trim,fly_seed`. PARK FORWARD (gamepad 2 left bumper, `PARK_FORWARD_DEFAULT` true; built 2026-12-06; ran in the runs of 2026-12-06 00:13 and 00:26, hub clock: of 11 nectar launches 10 locked at 134 to 145 deg past the HOLD after 0.70 to 2.80 s and launched from there, and one did not lock in 3 s, with the arm 69 deg behind the HOLD, and launched from the HOLD): a NECTAR launch first calls `Mechanisms.requestLaunchReady()` (the autos' forward-only pusher lock to `Pusher.LAUNCH_READY_DEG` 141), waits for `isPusherLocked()` (at most `PARK_WAIT_SEC` 3 s, then launches from the HOLD with a notice), then requests the launch; the lock request is held open until the salvo starts. Why: in the 2026-12-06 00:00 run all three nectar sweeps from the HOLD stalled at 108 deg (3 A, 0 ticks/s) while the one TeleOp nectar sweep that worked started with the arm already at 130 deg. SHOT keys of salvos that started past 60 deg get " parked". POWER MAP: gamepad 2 Back (or `RUN_POWER_MAP` in the Dashboard; Back again aborts; blocked during a salvo) runs the wheel open loop from `MAP_START` 0.40 to `MAP_END` 0.90 in `MAP_STEP` 0.05 (3 s settle, 1 s measure each), fits speed = a x (power x volts) + c by least squares, and applies `Flywheel.SEED_TICKS_PER_VOLT` = a and `SEED_DEAD_VOLTS` = -c / a for the run if they are in range (100 to 400, -1 to 4 V); the POWER MAP lines in the log hold every point and the fit, to be copied into `Flywheel.java`. Run it at two battery voltages to check the volts scaling. The first screen line is a STATUS that says why a launch is not going (flywheel off, power ramping, wheel settling with the seconds, waiting for ALIGNED, servo or pusher moving, pusher faulted), and the last Mechanisms notice (for example "Launch dropped: the flywheel was not ready in time") stays on screen for 12 s as LAST PROBLEM; a fire with the flywheel off is logged. Per element, from the pusher angle and the mixed salvo's predicted exits (the number of elements the track sensors read, else `ASSUME_ELEMENTS` 4; the angle is counted from the HOLD the salvo started from, not wrapped): the wheel's filtered speed `PRE_DEG` 25 before the exit (the speed the element meets) and the lowest speed to `POST_DEG` 30 after it (its dip). The log has a SHOT line per salvo (per element speed met and dip, mean, spread, range, last less first), one sample row per loop during a salvo, and a SHOT TABLE at the end (per setting and element position: mean speed met and dip; mean spread within a salvo; spread of the salvo means).
