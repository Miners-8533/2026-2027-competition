# Launch Grid Tuner: the runs for Solo's launch spots (2026-12-07)

**Why.** Solo launches 3 of its 4 salvos into the audience cell from (56, 36). The audience cell's table has no spot measured at the present launch angle (21 seeded from the old angle, 0 measured), so the speed and aim there are guesses. The preload's speed at the start pose is the grid's extrapolation (1422 ticks/s) from spots 4 and 5, not a measurement. Two runs fix both. Only the speed is wanted for the preload: its aim stays the formula's.

Check what the grid says now, any time: `tools\launchgrid\spot-audit.cmd` (every auto's launch spots), `tools\launchgrid\spot-audit.cmd spot BLUE_AUDIENCE 56 36`, `tools\launchgrid\spot-audit.cmd around BLUE_AUDIENCE 56 30 14`.

## Before you go

- [ ] The Launch Grid Tuner is on the Driver Station (group Bring-up). Build is the current `integration`; if you run the baseline session first, run these after it so the logs of both sessions come from the same build.
- [ ] A charged battery (the flywheel speeds depend on the voltage); note it on the first run.
- [ ] At least 8 pollen to hand, and a way to fetch the launched ones. Pollen only: **skip the nectar pass** (the left bumper's tap). Solo has no nectar.
- [ ] The field as in a match: the hives and the flower stands in place, the audience flower stand in its place (two of the spots are beside it).

## Run A: the audience (far) cell, 8 spots

INIT:
- [ ] Gamepad 1: D-pad right chooses **FAR** (the audience cell). The alliance is blue, the start is the rear wall, (-63.4, 16.0, 0 deg).
- [ ] Dashboard, LaunchGridTuner: `RETEST_SPOTS` = `18-23` and `EXTRA_SPOTS` = `58,10;56,20`. (A retest list replaces the default sweep and its extras, so the two extra spots are named here.) Leave `START_INDEX` 0 and `CARRY_TRIMS` off.
- [ ] The INIT screen lists the spots it will visit: **8**. If it says more or fewer, stop and check the two settings.

The spots:

| Spot | Place | Why |
|---|---|---|
| 23 | (57.2, 35.9) | **Solo's launch spot is (56, 36), 1.2 in from this one.** The three salvos of Solo, Daryl and Blaser's Gambit |
| 22 | (57.3, 47.7) | the next spot up the wall column; a fallback if 23 and 18 turn out poor, and a corner of the triangle that holds (56, 36) |
| 18 | (48.3, 36.5) | the neighbour toward the hive, a corner of Solo's present triangle |
| 19, 20, 21 | (48.4, 48.8), (48.2, 57.6), (57.7, 57.6) | the rest of the corner block, so the triangles around 22 and 23 are all measured |
| 101, 102 | (58, 10), (56, 20) | nearer the audience flower pose (55.3, 26.3) than (56, 36) is, so the shortest leg after the gather if one of them works; and where half of the Novi salvos went from (beside the flower stand) |

At every spot (as on 2026-12-05):
- [ ] Hold the right trigger; the robot drives to the spot and points at the cell. Let go at the spot.
- [ ] Load 4 pollen by hand, press Y. Trim the angle (D-pad left / right, 0.5 deg) and the speed (D-pad up / down, 20 ticks/s) until the salvo scores. **Fire at least 3 salvos at the final trims** before accepting: the speed is the one that works every time, not once.
- [ ] A accepts the spot. B marks "no shot possible" (the pollen bounce out, or the hive blocks): say so on the spot, do not force a good one. X goes back.
- [ ] Spots 101 and 102 must pass the grid's rules; if the screen refuses one, note which.

Afterwards: the log is a `bringup` log of the Launch Grid Tuner; the `GRID POINT` lines are the data.

## Run B: the start pose, for the preload's speed (about 5 minutes)

- [ ] The tuner again, D-pad left chooses **NEAR** (the rear cell). Put the robot exactly where the auto starts: back against the rear wall, (-63.4, 16.0, 0 deg), as for Solo. Do not press the right trigger.
- [ ] Hold the **left bumper and press A**: this marks the robot's own place as a spot of its own (built 2026-12-07, **not run on the robot before**). The robot turns in place to its aim. Watch for the `MARK spot ... inside the grid's rules / OUTSIDE ... kept anyway` line on the screen; either is fine.
- [ ] Load 4 pollen, Y, trim **the speed only** (the angle is only recorded; the preload keeps the formula's aim), at least 3 salvos at the final speed, A to accept. Stop the opmode: the rest of the sweep is not wanted.
- [ ] Note if the turn in place at the wall scraped: the robot's back corner is close to the wall.

## After both runs (on the PC)

1. [ ] Pull the logs (`tools\logs\pull-logs.cmd`).
2. [ ] One CSV per run, named with the run's date (the table maker reads the date, and a name before 2026-12-04 is taken as the old angle) and the cell:
   `python tools/launchgrid/log_to_csv.py robot-logs/<day>/<time>_bringup.log tools/launchgrid/data/<day>_BLUE_AUDIENCE_<time>.csv` for run A, and `..._BLUE_REAR_<time>.csv` for run B. Keep the older CSVs: the table maker uses them as the seed for the spots not yet measured.
3. [ ] `python tools/launchgrid/make_table.py` rewrites `LaunchGridData.java`; then `tools\launchgrid\run-check.cmd` (GridMapCheck had 1 known failure before; any new one is a finding).
4. [ ] `tools\launchgrid\spot-audit.cmd`. Solo's audience spot should now read MEASURED; the start pose's speed is a measured spot's.

## Deciding Solo's spots (after step 4)

- **Preload:** the speed comes from the grid already (`PRELOAD_GRID_SPEED`), so the measured start-pose speed is used once the table is regenerated; no change to the aim. Compare it with the 1422 the grid gives today.
- **Audience spot:** keep (56, 36) if its triangle is MEASURED and its neighbours are good. Otherwise choose among the measured spots by the rule: all three corners of its triangle measured and good, the farthest from a no-shot spot (the robot's pose is 2 to 3 in off after a drive), and the shortest leg from the audience flower's back-out and to the east helper. The legs are checked against the supports and flower stands by the path checks before any change goes in.
- Any change to a launch spot goes in `specs/autos.md` (the spot tables and the status section) with the audit's numbers beside it.
