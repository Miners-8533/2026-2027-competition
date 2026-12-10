# Autonomous opmodes

30-second programs. All are built from the same pieces: drive legs, aim, launch, ramp moves, the garden pickup, the flower gather, and a park. The pieces, the places and the parameters are specified once in [auto-pieces.md](auto-pieces.md) (since 2026-12-07); this page lists the programs and gives each as a sequence of them, with its status.

Building blocks: [motion.md](motion.md), [mechanisms.md](mechanisms.md), [aiming.md](aiming.md). Positions and rules: [field.md](field.md).

| Program | Start wall | Shown on the Driver Station | Intended use |
|---|---|---|---|
| Auton - Solo | rear | yes | the partner only parks; ran 18 times from 2026-11-19 to 2026-12-01 (15 finished their actions; six of the 18 were Novi Qualifier matches, 2026-11-21); since 2026-11-19 the preload takes only its flywheel speed from the 2-D launch grid (`PRELOAD_GRID_SPEED`: 1394 ticks/s at the start wall on 2026-11-19, 1422 on the grid table of 2026-12-07 until the table is regenerated, extrapolated either way, against the 1-D map's 1350 on 2026-11-19; the position and the aim are unchanged: the formula aim); every salvo runs from the LAUNCH-READY pusher position (`Mechanisms.requestLaunchReady`, requested at Start and on the last leg to each launch spot, forward only to the launch-ready angle, 141 deg, dropped when the salvo starts); the launch-spot legs end within 3 in and 12 deg (the grid's speed and aim are looked up at the pose the robot is really at); the squaring after the garden, taken out on 2026-11-19, is back since 2026-11-20 with a limit of 0.8 s for the two walls together (`GARDEN_SQUARING` true, `GARDEN_SQUARING_MAX_SEC`; 0.84 s in a Solo auto at the Novi Qualifier, 2026-11-21); the audience launch spot, one for all three salvos, is blue (56, 36) / red (-56, -36) (8 in toward the flower wall from (48, 36), 2026-11-19; a first move to (44, 36) went the wrong way for red) with the 2-D launch grid's speed and aim; also from 2026-11-19 (user) the garden in one leg from the start to the end of the angled pickup (last 12.5 in at 0.5 power) and a THIRD garden salvo of the wall flower's pollen into the same cell from that same spot (56, 36), then the park is tried even if time runs out (the leg to the third launch spot is in 18 runs; in three runs the park leg was cut off by the 30 s after the third salvo) |
| Auton - Blaser's Gambit | audience | yes | (2026-11-21; run three times that day outside a match, none finished its actions; the 15:46 run did every step and reached the park as the 30 s ended) a triple tip from the audience wall: the preload after a 7 s wait and the audience flower into the audience cell, the Blue Wall flower and the garden into the rear cell from the deleted Triple Tip's launch spot (now Daryl's too); the salvos come before the park, which is tried last |
| Auton - Solo Hat Trick | rear | yes | (2026-12-08, the user's design; built, NOT run) three tips with no partner: Solo up to the audience flower's salvo (with a quicker garden), then the four pollen on the center seam at our alliance wall and the alliance-wall flower, both into the preload's cell from the rear launch spot (-48, 36); the park is tried last and is not expected to fit (section 6b) |
| Auton - Duo Daryl | rear | yes | garden first; since 2026-11-20 the garden salvo launches from blue (56, 36) with the 2-D grid's speed and aim, every salvo from the launch-ready pusher position, the preload takes the grid's flywheel speed, and it parks at (22, 55.1); since 2026-11-21 the Blue Wall flower's pollen go into the original (preload's) cell from blue (-55.6, 26.2) and the partner wait, the second audience-cell salvo and the audience flower are gone (the version of 2026-11-20 ran once at the Novi Qualifier, as practice; the new finish ran three times that afternoon outside a match and finished once, in 27.0 s) |

Four programs remain and all are shown on the Driver Station: Solo, the Solo Hat Trick (since 2026-12-08), Daryl and Blaser's Gambit (Blaser's Gambit since 2026-11-21). A hidden program was complete code disabled from the Driver Station list. Cybugs, Primary, Garden Side, Flower Side, Boomerang and Triple Tip were deleted on 2026-12-07 (the user; [auto-pieces.md](auto-pieces.md) section 6); they were shown or hidden at various times before that.

## 1. Common frame

### 1.1 Alliance

Every path is written for blue. Red is the same path rotated 180 degrees about the field center: (x, y, heading) becomes (-x, -y, heading + 180 deg). Cells are swapped the same way: blue rear corresponds to red audience, blue audience to red rear.

### 1.2 INIT

- Build the drive with *reset and seed* at the start pose (the robot must be in place and still) and the mechanisms with the pusher zero *assumed at HOLD*. The ramp is commanded stowed and the flywheel position to POLLEN.
- Gamepad 1 D-pad right / left chooses BLUE / RED; a change re-seeds the pose.
- Nothing moves. The slot count is read.
- The INIT screen shows where to place the robot, whether the pose is OK (seed confirmed, and within 1.5 in and 3 deg of the start), which mechanisms were found, and how many elements the slot count sees (4 are expected).
- The floor mapper is created and starts the pollen camera on its own thread (built 2026-12-06, not run; [vision.md](vision.md) section 7). The INIT screen says whether the camera is sending pictures. Without a camera, or with `FloorMapper.ENABLED` false, there is none.

### 1.3 At Start

- The intake is set **always in** for the whole program.
- The flywheel runs from Start and stays up between launches. Its speed follows the distance to the current target cell, so it is at speed on arrival at each launch spot.
- Pusher jam retries are set to 1.
- The remembered aims an earlier TeleOp saved are dropped: the auto has reseeded the Pinpoint and they belonged to the old pose.
- With CS5 switched on (it is OFF from 2026-12-06, [element-counting.md](element-counting.md)): the CS5 held count starts at 4, the preload ([element-counting.md](element-counting.md) section 2.5). The preload's kinds are not known to the load order (`????`, section 2.8 there).
- The pusher is moved to the launch-ready position (141 deg, `Mechanisms.requestLaunchReady`) while the flywheel spins up, so the preload salvo turns 259 deg instead of 400. (Until 2026-11-19/20 it was the 90 deg lock, `preparePusherForLaunch`, which turned 310 deg; that method and `Pusher.startLock()` have had no callers since 2026-12-07 and stay in the code.)
- The flywheel takes the grid's speed from Start in all three programs (Solo: `PRELOAD_GRID_SPEED`); the preload's aim is the formula aim, every later salvo's aim is the grid's ([auto-pieces.md](auto-pieces.md) section 2.2). Since 2026-12-08 (user: all autos; built, not run) all three take both from the two 1-D launch maps instead ([aiming.md](aiming.md) section 4.6, as the TeleOp): Solo by `AutonSolo.LAUNCH_MAPS_1D`, Daryl and Blaser's Gambit by `DuoAutos.LAUNCH_MAPS_1D`. Against the grid: the audience spot (56, 36) 1392 ticks/s (grid 1426) and 2.7 deg clockwise; the rear spot (-55.6, 26.2) 1375 (1403) and 3.7 deg counterclockwise; the preload from the start pose 1394 (1422).
- The program is one sequential action; the mechanisms update is the every-loop work.

### 1.4 At the end

- Whether it finished or was stopped, the final pose and alliance are saved for the TeleOp.
- With CS5 switched on (OFF from 2026-12-06), the CS5 held count is saved on every loop of the program and after it, with its load order, so the TeleOp starts with what the last gather left aboard.
- Until the opmode is stopped, the pose keeps being read and saved and the mechanisms keep updating.
- The flywheel is stopped as the last step of the sequence.
- When the opmode is stopped: the drive is stopped, then all mechanisms at once, with no update after it (built 2026-11-17; in every auto at the Novi Qualifier).

### 1.5 Logging

Kind AUTO. From Start to the end of the opmode the floor mapper logs every camera picture and reports of its map (`MAPF`, `MAP`, `MAPC` lines; log only: nothing it finds changes the auto; [vision.md](vision.md) section 7). Each step writes an `AUTO TIMING` line with its duration and its start and end in seconds since Start; a final line lists every step. Each leg logs its start and whether it `settled` or `TIMED OUT`. Waits log `AUTO WAIT` (the only line a wait writes; `tools/logs/auto_piece_times.py` and `cycle_times.py` count it as a step `wait: <label>` since 2026-12-07), skipped steps `AUTO SKIP`. Sample rows carry the pose, the last drive command, the coordinator's columns and the wheel currents.

## 2. Pieces

Moved on 2026-12-07 to [auto-pieces.md](auto-pieces.md) section 2 (drive legs, launch, garden pickup, flower gather, waits and skips, park, route points), with the places table (section 1), what each piece costs (section 3) and the lessons (section 4).

## 3. Auton - Solo

Start: rear wall, (-63.4, 16.0, 0 deg). Cells: rear, then audience.

1. Launch the preload at the **rear** cell (the formula aim, the grid's flywheel speed).
2. Garden pickup: since 2026-12-08 (user; built, **not run**) the **garden slide** (`GARDEN_SLIDE`, [auto-pieces.md](auto-pieces.md) section 2.3): to (-63.65, 35) at heading 90, the left side to the rear wall, then straight along the wall into the corner at 0.5 power (at most 2.0 s, pressed in the corner), and a hold until full or 0.5 s; no squaring. Before: one leg to the end of the angled pickup, then the squaring for at most 0.8 s (the Solo Hat Trick keeps that start with its quick garden).
3. Set the target to the **audience** cell. Cross-field to the east helper, then to the audience launch spot, blue (56, 36) since 2026-11-19 (one spot for all three audience-cell salvos), the pusher going to launch-ready on the last leg.
4. Launch the garden pollen with the 2-D grid's speed and aim, looked up at the pose the robot is really at (trim 0 since 2026-11-19; -2.5 deg with the formula aim before).
5. Audience-wall flower gather; jostle deadline 23 s.
6. Back out, then to the audience launch spot, the ramp stowing during the turn.
7. Launch the flower pollen the same way (trim 0).
8. **Final gather:** deploy the ramp, cross to the east helper, gather the Blue Wall flower with jostle deadline 24.0 s (26.5 s when the third salvo is switched off), back out, stow.
9. **Third salvo (since 2026-11-19, `THIRD_SALVO_ENABLED`):** back to the same launch spot, the pusher going to launch-ready, and launch the Blue Wall flower's pollen at the **audience** cell.
10. Park in the hive-side corner, (22, 55.1, 90 deg). The park is tried even when little time is left; the auto ends at 30 s. With the third salvo switched off the robot parks straight after the final gather and its pollen stay in the robot for the TeleOp.

In its six matches at the Novi Qualifier it finished three times, in 27.6 to 29.1 s, and was cut off by the 30 s three times (section 9). A switch (`FINAL_FLOWER_ENABLED` false) replaces steps 8 to 10 with a plain park at (51.1, 54.0, 180 deg).

**Auton - Boomerang** (2026-11-21): deleted 2026-12-07 (the user). It was Solo up to the Blue Wall flower's back-out, then the last salvo into the first cell from the rear launch spot and the park through (-20, 44). Its sequence, the moved launch spot that never ran, and its Novi Qualifier runs are in [auto-pieces.md](auto-pieces.md) section 6.5; the code is in git at the tag `autos-before-delete-2026-12-07`.

## 4. Auton - Duo Daryl

**NEW PLAN 2026-12-10 (user; built, not run; `DuoAutos.D2_*`):** preload into the rear cell; Solo's garden slide and jam kick, the garden salvo into the audience cell from (56, 36); the AUDIENCE flower as Solo (5 deg angled ram, jostle to 16 s) on its own line y 24.3, 2 in toward the centre line (`D2_FLOWER_Y`; the 02:19 run on 26.3 turned to +13 deg on contact and the ramp missed) and a **partial salvo of 2** into the audience cell (`Mechanisms.requestPartialLaunch`: the arm moves just past the 2nd pollen's predicted exit, the mixed salvo's arc model + 15 deg, then back to the HOLD, so the other 2 stay at the front of the track); the **nectar swoop**: 2 nectar side by side along x at the loading zone's inner corner nearest the garden (blue x 23.9, y 59.1), driven over at heading 180 with the intake leading, power 0.5, from x 44 to x 14 along y 61, not stopping (power 0.65 since the 02:24 run; the pickup worked at 0.5); straight to the rear launch spot at power 1.0 (no via point since 2026-12-10, it lay on that line); a **mixed salvo of the assumed load PPNN** into the rear cell (`Mechanisms.setAssumedLoad`, mixed salvos allowed for that salvo only; no partner wait); the Blue Wall flower (jostle to 27.5 s) and its salvo into the rear cell; the park, added back later the same day with no time guard: through (-20, 44) without stopping to (22, 55.1) at heading 30, full power, the last salvo releasing once its last pollen is out (measured park about 2.3 s; whole auto estimated 28.2 to 29.5 s). Speed-ups the same day: see `DuoAutos.D2_*` (late ready moves, early release, pass-through legs, aim on arrival).

**At parity with Solo since 2026-12-10 (user; built, not run)** (`DuoAutos`, each on Solo's values in `AutonSolo` so the two stay in step): the 2-D grid (`DARYL_LAUNCH_MAPS_1D` false, 2026-12-09); the garden SLIDE along the rear wall into the corner, 1.3 s, no hold, instead of the angled pickup and the squaring (`D_GARDEN_SLIDE`); the garden jam kick 0.5 s after the slide while driving on (`D_GARDEN_KICK`); the Blue Wall flower approached turned 5 deg counterclockwise on the straight-in path with the ram's turn capped at 0.15 (`D_FLOWER_APPROACH_DEG`); the pusher and feed wheel as the competition TeleOp, no launch-ready requests (`D_TELEOP_LOAD_CONTROL`). Its audience spot (56, 36) reads the measured 1387 ticks/s, -2.3 deg; the rear spot (-55.6, 26.2) is still seeded. The last salvo still waits to 23.8 s; from HOLD it takes about 1.3 s (0.9 from launch-ready), so the run should end near 27.4 s (26.98 on 2026-11-21). Blaser's Gambit is unchanged.

Start: rear wall. Garden first. The finish changed 2026-11-21 (the user; run three times that afternoon outside a match, finished once, in 27.0 s): steps 5 and 6 replace the partner's window, a second audience-cell salvo and the audience-wall flower.

1. Launch the preload at the **rear** cell.
2. Garden pickup.
3. East helper, then the audience launch spot, blue (56, 36); launch the garden pollen at the **audience** cell with the 2-D grid's speed and aim (trim 0).
4. East helper again, then the Blue Wall flower gather; jostle deadline 19 s; back out to (-26.3, 46.3), the ramp stowing.
5. Straight to the rear launch spot, blue (-55.6, 26.2) (the deleted Triple Tip's, 35 in away), the pusher going to launch-ready; wait for the ramp to stow; aim at the **rear** cell, the one the preload went into, with the grid's aim (trim 0) and rest aimed; **wait until 23.8 s** (the user, 2026-11-21: the salvo as late as the park allows with a 2 s buffer), then launch the flower pollen at once.
6. Through the via point (-20, 44), park in the hive-side corner, (22, 55.1), at heading 30 deg.

The 23.8 s is 30 s less a 2.0 s buffer, 3.2 s for the park (the via point about 1.5 s, the park leg about 1.7 s) and 1.0 s for the salvo; the 3.2 s and the 1.0 s were estimates. Measured in the one run that finished (2026-11-21 17:05): the park via point 1.07 s, the park leg 1.22 s, the salvo 0.87 s, 3.16 s together, so the rule (28.0 s less their sum) would give 24.8 s; the value in the code is unchanged, 23.8 s, and the robot parked at 27.0 s. Estimated times: the Blue Wall flower's back-out at about 15.7 s, at the rear launch spot and aimed at about 17.8 s, a wait of about 6 s, the salvo 23.8 to 24.8 s, parked at about 28.0 s. A robot that arrives after 23.8 s launches at once. Before 2026-11-21: not leaving the flower before 15.6 s, a second salvo at the audience cell not before 18 s (the partner's window), the audience-wall flower (skipped if it would start after 22.5 s) and the park at heading 90 deg, about 25 s.

## 5. Auton - Cybugs

Deleted 2026-12-07 (the user). Its sequence, timings and lessons are in [auto-pieces.md](auto-pieces.md) section 6.1; the code is in git at the tag `autos-before-delete-2026-12-07`.

## 6. Auton - Duo Flower Side and Duo Garden Side

Both deleted 2026-12-07 (the user). They were a matched pair for an alliance whose partner runs the other: each robot launches only at the cell on its own start side, so neither needs an allowance for the far cell, and the two take turns tipping the hive. Their sequences, waits and lessons are in [auto-pieces.md](auto-pieces.md) sections 6.3 (Garden Side) and 6.4 (Flower Side); the code is in git at the tag `autos-before-delete-2026-12-07`.

## 6a. Auton - Blaser's Gambit

Start: audience wall. The user's design of 2026-11-21; run three times that day outside a match (stopped at 10.3 s, cut off at 30.0 s, stopped at 29.0 s), so it has not finished its actions: the 15:46 run did every step and its park leg ended at 30.0 s as the auto was cut off (the park reached), the 15:48 run was stopped at 29.0 s after its last salvo. The partner starts at the rear wall and tips the hive with its preload (tip 1). Its pieces are Solo's and Daryl's (the flower and the garden as Solo gathers them, the rear launch spot (-55.6, 26.2) and the park path through (-20, 44) as Daryl has them); the audience-wall start and the wait for the partner's tip were first the Flower Side's (deleted 2026-12-07, [auto-pieces.md](auto-pieces.md) section 6.4).

1. Start with the back against the audience wall, (63.4, 7.5, 180 deg). From Start the flywheel takes the 2-D launch grid's speed, the pusher goes to the launch-ready position and the robot aims at the audience cell (the formula aim) and rests aimed. **Wait until 7.0 s** (the partner's preload salvo and the tip), then launch the preload at once.
2. Audience-wall flower gather (pre-position (38, 26.3), ram, one jostle cycle, back out to (46.3, 26.3)); to the Solo launch spot (56, 36), the ramp stowing during the turn; launch at the **audience** cell with the grid's speed and aim: 8 pollen, tip 2.
3. East helper (36, 40), then the Blue Wall flower gather (pre-position (-26.3, 38), ram, jostle, back out to (-26.3, 46.3)); straight to the rear launch spot (-55.6, 26.2), the deleted Triple Tip's; launch at the **rear** cell, which tip 2 turned up.
4. Garden as the Solo auto gathers it: one leg from the launch spot to (-59.8, 58.5, 105 deg), the last 12.5 in at 0.5 power, then the squaring for at most 0.8 s; back to the rear launch spot; launch at the rear cell: 8 pollen, tip 3.
5. The park is tried: through the via point (-20, 44) to (22, 55.1) at heading 30 deg.

**The salvos come before the park** (the user): no step is skipped to save the park, and the park is only tried. The three long legs that would otherwise run at 0.85 power (east helper to the Blue Wall flower pre-position, and the two legs to the rear launch spot) run at 1.0 (`B_LONG_LEG_POWER`). All aim trims are 0. There is no guard that waits for a tip before the rear-cell salvos.

Estimated times (2026-11-21, from the Solo run of 2026-11-20 00:23 where the legs match): preload done 8.0 s, audience flower salvo 15.4 s, Blue Wall flower backed out 20.8 s, its salvo 23.6 s, garden gathered and squared 26.2 s, garden salvo 28.9 s; the park would need until about 31.9 s, so the 30 s end on the way to it. Measured, 15:46 run of 2026-11-21 (the estimates were about 1 s slow): preload done 8.0 s, audience flower salvo done 14.9 s, Blue Wall flower backed out 20.4 s, its salvo done 22.8 s, garden gathered and squared 24.9 s, garden salvo done 27.7 s, park via point 28.8 s, park reached as the auto ended at 30.0 s. The legs between the rear launch spot and the garden were driven in the 15:46 and 15:48 runs (the garden leg 1.15 s, the leg back 1.43 and 1.57 s).

## 6b. Auton - Solo Hat Trick

Start: rear wall, as Solo. The user's design of 2026-12-08; built, **not run**. `AutonSoloHatTrick` is `AutonSolo` with the hooks `hatTrickFinish()` and `quickGarden()` on; its own numbers are the `HT_` values in `AutonSolo` ([auto-pieces.md](auto-pieces.md) section 5). No partner: three tips by this robot alone.

1. Solo's preload into the first cell (blue rear): tip 1.
2. Solo's garden in one leg, then the **quick garden**: instead of the squaring approach and the squaring (about 1.0 s on the Novi runs), a straight push on into the corner to (-61.7, 59.7) at heading 105 and power 0.4, for at most 0.5 s (`HT_GARDEN_PUSH_SEC`). The push to the wall ran on 2026-11-19 and 11-20 (0.40, 0.84 and 0.37 s); its x was moved to -61.7 after the 0.84 s run and has not run since.
3. Solo's helper, the garden salvo, the audience flower and its salvo, all into the second cell (blue audience) from (56, 36): 8 pollen, tip 2, so the first cell is up again.
4. **The seam.** The open cell becomes the first cell. To the seam pre-position (0, 44) at heading 90 (front to our alliance wall; tolerance 2.5 in, 5 deg); the four pollen lie in a line along the center tile seam, x = 0, from the wall inward (the user, 2026-12-08), about y 59.8 to 71 for 2.8 in each. Then along the seam into the wall at power 0.5, the target 2 in past the front-flush pose (0, 61.1), so the leg ends by its 1.0 s limit pressed on the wall (TIMED OUT is expected): the wall is the backstop for pollen pushed ahead. A hold at the wall, intake on, until full or 0.5 s. The ramp stays stowed.
5. Straight to the rear launch spot (-48, 36) (the launch grid's rear spot 19, 35.3 in from the cell; the user moved it there from Daryl's (-55.6, 26.2) the same day, for shorter legs: the seam, wall flower and back-out legs 100 in instead of 133), the arm launch-ready on the way; launch at the first cell with the launch data's aim.
6. The alliance-wall flower as in Solo (pre-position (-26.3, 38), ram, jostle ending by **25.5 s** (`HT_WALL_JOSTLE_DEADLINE_SEC`), back-out); back to the rear launch spot; launch at the first cell: tip 3.
7. The park is tried: through the via point (-20, 44) to (22, 55.1) at heading 30 deg, as Daryl and Blaser's Gambit.

**The salvos come before the park** (the user): nothing is skipped for time and no guard waits for a tip. The jostle deadline is set so the last salvo ends before 30 s.

**Path check** (`tools/hive/run-check.cmd`, 2026-12-08, with the rear spot at (-48, 36)): the eight new legs pass. The least clearances, to the supports and the flower stands grown 2 in: the quick garden push end to the helper 1.1 in (3.1 in to the real Blue Wall flower stand; Solo's squared-pose leg there is 0.0, a known thin margin), the seam at the wall to the rear launch spot 2.3 in (4.3 in to the real stand; the robot turns about 120 deg from heading 90 to the aim heading as it passes the stand), the seam pre-position leg 4.2 in, the rear spot to the wall flower pre-position 5.3 in, the back-out to the rear spot 7.9 in, the rear spot to the park via point 9.6 in.

**Estimated times** (2026-12-08, from the leg times of the Novi Solo runs and the rear-side legs of Daryl and Blaser's Gambit, with the rear spot at (-48, 36); not simulated): the audience flower's salvo done 15.6 to 16.8 s (Solo's 16.1 to 17.3 less about 0.5 s for the quick garden), seam pre-position 17.5 to 18.7, at the wall and held 18.8 to 20.2, at the rear spot 20.7 to 22.1, the seam salvo done 22.0 to 23.4, rammed into the wall flower 23.6 to 25.0, the jostle (1.37 s on the Novi runs) ending 25.0 s on an early run or cut at 25.5 s, the last salvo done 28.4 to 28.9 s (about 3.4 s after the jostle: back-out, leg, ramp, aim, salvo). The park (via point and park, about 2.1 s from this spot) would end about 30.5 s on an early run, so the 30 s end on the way to it. With (-55.6, 26.2) the three rear-side legs were 133 in instead of 100 and the last salvo about 0.4 to 0.9 s later. On a late run the deadline shortens the wall flower's jostle rather than the last salvo.

**Open, to watch in the first runs:** whether the straight run along the seam plows the pollen to the wall and takes them there (the garden's straight approach plowed them in a line on 2026-11-03; here the wall stops them); whether the quick garden push gets 4 pollen as the squaring did; the rear-side legs at 1.0 power from the wall at x = 0.

## 7. Auton - Duo Primary

Deleted 2026-12-07 (the user). Its sequence, timings and lessons are in [auto-pieces.md](auto-pieces.md) section 6.2; the code is in git at the tag `autos-before-delete-2026-12-07`.

## 8. Parameters

Moved on 2026-12-07 to [auto-pieces.md](auto-pieces.md) section 5.

## 9. Status

- Solo, Daryl and Cybugs (deleted 2026-12-07) ran at or just before Hartland and are in the tested build. In one Hartland match Daryl lost its park after colliding with the partner, and one Solo run started very late; neither is a reason to change the programs.
- **The Novi Qualifier (2026-11-21), on `integration`.** Solo ran in six matches (Q9, Q17, Q23, Q28, Q40 and playoff match 3): it finished in 27.6 to 29.1 s in three of them and was cut off by the 30 s in the other three (Q9, Q17, M3). Boomerang (deleted 2026-12-07) ran in five playoff matches and finished and parked every time (26.9 to 28.5 s); in its first (M7) the garden gather came up short (two held, the squaring ended 1.8 in from the wall) and the second cell was not tipped in the auto. In every run the preload salvo waited about 0.8 s for the flywheel to reach its band.
- Run outside a match that day: Daryl's new finish (three runs, one finished, in 27.0 s) and Blaser's Gambit (three runs, none finished).
- **Open: the start pose at the audience wall** (Blaser's Gambit, and the deleted Flower Side, y = 7.5). The team lines the robot up on the tile marks, and y = 7.5 is on no seam (the user, 2026-11-21). Which seam and which part of the robot is not decided.
- **The autos' legs run without the static friction term**, so every program still relies on loose tolerances, time caps and, at the wall, physical squaring. The Drive Acceptance passed on 2026-11-19 with the term on (see [motion.md](motion.md)); the autos' legs do not use it (`DriveToPose.STICTION_ALL_LEGS` is false). The autos are due a rework. Target T2 ([motion.md](motion.md) section 2.1, requirement 2: the term on for the autos) stays open until the autos adopt it; the leg table of [auto-pieces.md](auto-pieces.md) section 2.1 is then revised so that each coarse tolerance states its purpose. "The drive stalls short" stops being one.
- A path check on a PC (`tools/hive/DuoPathCheck.java`, rebuilt on 2026-12-07 for the legs of Solo, Daryl and Blaser's Gambit; [tools.md](tools.md)) sweeps the robot's footprint along the legs against the hive supports and flower stands; its output says which legs clear them and by how much.

## 10. Ideas recorded but not built

Using the planner's grid routes for auto legs. (Ending a gather when the fourth element enters by the CS5 count was on this list and is built.)
