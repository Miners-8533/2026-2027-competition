# Robot session checklist: the baseline before the refactor, then the Launch Grid Tuner runs (2026-12-07)

One trip to the robot, in this order. Part 1 is the baseline: the opmodes we already have, run on a build that does not change, read afterwards by `tools\logs\baseline_report.py`. Part 2 is the Launch Grid Tuner, last, because it ends in a new launch table and so changes launches on purpose. Part 3 is on the PC.

**Rules for the whole session**
- One build, installed once, before Part 1. Write its commit down (the first line of every log also has it). Do not edit a Dashboard value except where this sheet says so: every run logs the values in force, and a different value is a different baseline.
- Do not stop to fix things. Write what looked wrong on this sheet and carry on: the report is the record, and a fix made mid-session ruins the comparison.
- Two charged batteries (the flywheel speed depends on the voltage). Gamepad 1 and gamepad 2 both assigned (the 2026-12-06 TeleOp log said both were NOT ASSIGNED).
- To hand: 12 pollen and 4 nectar, a way to fetch the launched ones, the field as in a match (both hives, the flower stands, the garden beside the rear-wall start).

## Part 1. The baseline (about 40 minutes)

| # | Opmode | What you do | What the report reads from it |
|---|---|---|---|
| 1 | **Pit Check** (robot on blocks, track empty) | Go through every step; A = right, B = wrong, X = could not tell. Do not skip steps. A FAIL is fine: note it and carry on. | verdict line, each PASS / FAIL, the beam-break step, the CS baselines |
| 2 | **Track Sensor Position Study** (robot down, arm at the HOLD, track empty) | Rebuilt (install it after Part 1 step 5). Tilt the robot so a pollen rolls back toward the arm. A (arm goes to 60 deg), drop ONE pollen in so it rests under CS1 against the back of the feed ramp, hand out, READY on the screen, A again (about 105 s). The arm pushes it forward past CS1 to CS4 and backs away. **Two passes**, same tilt: take the pollen out before the next. Then set `ELEMENT` to RED_NECTAR on the dashboard (the pass ends sooner, at 255) and run one or two passes, then BLUE_NECTAR the same: the sensor places should match the pollen's. | `POSITION RATE` (the fast reading reached its rate), `POSITION RESULT`, the `TR` lines |
| 3 | **Mixed Salvo Test** | Feed three loads by hand with the intake running: nectar-pollen-nectar, pollen-pollen-nectar, pollen-pollen-pollen. RB launches each when the screen shows the right load; X if the screen shows a wrong load (DETECTION BAD). Fire into the open field. | mixed salvos started and DONE, the speed met per element, the loads read |
| 4 | **TeleOp - Competition**, gamepads 1 and 2, robot at the default start | About 5 minutes, in this order: (a) load 4 pollen and launch (driver A); (b) load a mixed load and launch; (c) one eject (operator left bumper + A) with something on the track; (d) one reject (operator left bumper + B); (e) one Hive Dash (driver D-pad left or right, held); (f) one Park Dash (D-pad up or down). Let it sit running for 20 s at the end. | loop time, slow loops, `pp_*` columns, the `TR` lines, the beam thread, FULL by fit, salvos and the flywheel dip, the pusher check, dashes |
| 5 | **Auton - Solo**, from the default start, with the field set as in a match (garden and both flowers loaded as in a match, the preload of 4 in the robot) | Run it once, let it end (30 s). Note anything that looks wrong: where it missed, anything it hit. This run is on the **old** launch table, which is the point. | finish time, drives that timed out, the salvos, the `pp_*` columns in an auto |

After step 5, **write the time and the battery voltage on this sheet**, then go on to Part 2. The logs are not pulled until the end.

## Part 2. Launch Grid Tuner (about 1 hour; each run is a log of its own)

**The audience cell is the mirror of the rear cell** (the user, 2026-12-07): no far-cell sweep is run. `make_table.py` builds the audience table by mirroring the rear table made from the data at the present launch angle (`AUDIENCE_MIRROR`), and the old far-cell data from 2026-11-18 is no longer used. Choosing the far cell at INIT only gives the same start (the rear wall) and then the open side of that cell.

The tuner's default lists hold only the spots with no measurement at the present launch angle: **near (rear) cell 16, 20, 23, 25, 27, 29**; **far (audience) cell 23 only** (one check of the mirror, below). Everything measured on 2026-12-05 is left out. The INIT screen lists what it will visit: check it against this.

At every spot (as on 2026-12-05):
- Hold the right trigger: the robot drives to the spot and points at the cell. Let go there.
- Load 4 pollen, Y fires. Trim the angle (D-pad left / right, 0.5 deg) and the speed (D-pad up / down, 20 ticks/s) until it scores, then **at least 3 salvos at the final trims** before A. B = no shot possible here (say so, do not force a good one); X = back one spot.
- Pollen only. **Skip the nectar pass** (the left bumper's tap): Solo has no nectar.

### Run B: near cell, the start pose first

1. [ ] Opmode **Launch Grid Tuner**. INIT: **D-pad left (NEAR)**. Dashboard: nothing to change (`START_INDEX` 0, `RETEST_SPOTS` empty).
2. [ ] The robot exactly at the auto's start: back against the rear wall, (-63.4, 16.0, 0 deg), as for Solo. **Before driving anywhere:** hold the **left bumper and press A**. This marks the robot's own place as a spot of its own (built 2026-12-07, **never run on the robot before**). The robot turns in place to its aim; the screen says `MARK spot ... inside the grid's rules` or `OUTSIDE ... kept anyway`: both are fine. Watch the back corner at the wall during the turn.
3. [ ] Load 4 pollen, Y, trim **the speed only** (the preload keeps the formula's aim; the angle is only recorded), at least 3 salvos at the final speed, A.
4. [ ] Then the right trigger takes it to the near cell's six spots: **16, 20, 23, 25, 27, 29**. 16, 25, 27 and 29 are old no-shot rows kept until someone retested them; B at once if nothing scores. 20 and 23 are real unknowns (good at the old angle, now seeded).

### Run C: one audience spot, the check of the mirror (about 10 minutes; recommended, skippable)

Solo launches 3 of its 4 salvos from (56, 36) into the audience cell, and the old far-cell data said the aim there was several degrees off from the mirror of the near cell (that was at the old launch angle, where the near cell's own aim trims were large too; they came to about 0 at the new angle, so the difference may be gone). One spot settles it for the place that matters.

1. [ ] Same opmode, **D-pad right (FAR)**. The default far list is spot **23**, (57.2, 35.9), 1.2 in from Solo's launch spot. The INIT screen should say it will visit 1 spot.
2. [ ] The usual work at that spot: at least 3 salvos at the final trims, A. If the trims you needed are near 0 on the angle and within a step or two on the speed, the mirror holds.
3. [ ] On the PC `make_table.py` prints a `MIRROR CHECK` line with the measured speed and aim against the mirror's, and uses the measured spot in place of the mirrored ones near it.

### Marked points: places that are in no list

Drive by hand to the place, hold the left bumper, press A; then the usual work (load, Y, trims, A / B). Nothing is refused: the grid's rules are only reported.

| Cell (tuner run) | Place | Why |
|---|---|---|
| NEAR | the rear-wall start pose (-63.4, 16.0) | the preload of Solo (Run B, first) |
| FAR | the audience-wall start pose (63.4, 7.5, 180 deg): drive there by hand, lined up the way the team lines up for that auto | the preload of Blaser's Gambit (and the deleted Flower Side); the table is outside every triangle there (the mirror says 1410 ticks/s, +3.4 deg) |
| either | your own: __________ | |
| either | your own: __________ | |

A marked point is numbered from its place, so measuring the same place again replaces it. Write each place you mark on this sheet with the spot number the screen gave it.

## Part 3. On the PC

1. [ ] Pull the logs: `tools\logs\pull-logs.cmd`.
2. [ ] **The baseline report** for the Part 1 logs: `python tools/logs/baseline_report.py --save --since "<date> <time of the Pit Check>"`. (A day with the tuner logs in it is fine: the report ignores them; the report's section 1 lists every run it read.) Read it with this sheet's notes beside it. Keep the saved `.txt` and `.json`: the next sessions are compared with them with `--diff`.
3. [ ] One CSV for each tuner run (the date in the name is read; a name before 2026-12-04 is taken as the old angle; keep the older CSVs, they seed the spots not yet measured):
   `python tools/launchgrid/log_to_csv.py robot-logs/<day>/<time>_bringup.log tools/launchgrid/data/<day>_BLUE_REAR_<time>.csv` for run B, `..._BLUE_AUDIENCE_<time>.csv` for run C.
4. [ ] `python tools/launchgrid/make_table.py` (rewrites `LaunchGridData.java`; add `--out some.java` to try it first without touching the robot's table). Read its `MIRROR CHECK` line if run C was done. Then `tools\launchgrid\run-check.cmd` (GridMapCheck had 1 known failure; any new one is a finding), then `tools\launchgrid\spot-audit.cmd`.
5. [ ] Deciding Solo's spots from the audit. Only two of Solo's places depend on the grid, and the likely result is that Solo's code does not change: only the table and the spec numbers move.
   - **Preload (the start pose (-63.4, 16)):** nothing to edit in the auto. The speed already comes from the grid (`PRELOAD_GRID_SPEED`), so the measured start-pose spot is used once the table is regenerated; the aim stays on the formula. Compare the new speed with the 1422 ticks/s the grid extrapolates today (1394 is the older figure quoted in `specs/autos.md`) and put the new number in that spec text.
   - **Audience spot (56, 36), all three audience-cell salvos:** the only place a change could happen. Its triangle was SEEDED from the old angle before this session (1415 ticks/s, +3.9 deg); with the mirror a trial table gave 1426 and +1.6 deg, and nothing in the auto moves for that, because the speed and aim are looked up at the pose the robot is really at.
     - **Keep it** if `spot-audit.cmd` reads MIRRORED (or MEASURED after run C) and its neighbours are good. The nearest no-shot spot is 14.7 in away, which is comfortable.
     - **Move it** only if run C shows the mirror is off by more than a step or two (about 20 ticks/s, 0.5 deg) at spot 23. Then choose a measured good spot that has all three triangle corners measured and good, is farthest from a no-shot spot (the pose is 2 to 3 in off after a drive), and has the shortest leg from the audience flower's back-out. Check the legs against the supports and flower stands before any change goes in.
     - A moved spot is a number change in Solo (`AutonSolo.LAUNCH_X / Y`; `THIRD_LAUNCH_X / Y` follows it). Daryl (`DuoAutos.D_LAUNCH_X / Y`) and Blaser's Gambit (`DuoAutos.B_AUD_LAUNCH_X / Y`) have their own values for the same point, so change them together or say why not.
   - **Not touched:** the park, the helper points and the flower poses are not launch spots; the rear launch spot (-55.6, 26.2) of Daryl and Blaser's Gambit is already measured.
   - Any change to a launch spot goes in `specs/autos.md` (the program's section) and `specs/auto-pieces.md` section 1 with the audit's numbers beside it.
6. [ ] After the table is regenerated, **one more Solo run** is the first on the new table: it is a different baseline from step 5 of Part 1 and is reported on its own.
