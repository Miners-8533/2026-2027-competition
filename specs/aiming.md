# Aiming: target lock, auto-launch and the launch grid

How the robot points its launcher at a hive cell and decides when a launch may go. Launch speed is in [flywheel.md](flywheel.md); the field points are in [field.md](field.md).

## 1. Aim heading

The launcher's line is parallel to the robot's forward axis but offset sideways from the origin. To hit the cell, that line, not the robot's centerline, must pass through the cell point.

> aim heading = bearing to the cell - asin(offset / distance) + angle offset

- **bearing** is the direction from the robot's origin to the cell point;
- **offset** is the launcher's sideways position, positive to the robot's left, plus any extra for this cell. The ratio offset / distance is limited to ±0.9;
- **angle offset** corrects a launcher whose line is not exactly forward (0 at present).

**Far-cell extra.** In the TeleOp, the dashes and the tuners (not in the autos, from 2026-11-17) an additional sideways offset is applied when aiming at the alliance's far cell (the audience cell for blue, the rear cell for red). It compensates for odometry drift that grows with distance from the start wall. It is a stopgap, not a property of the launcher. Target T1 (section 5) keeps it as the one starting allowance for the operator's trims.

| Name | Value |
|---|---|
| Launcher offset | -2.5 in (2.5 in to the right; the Launcher Offset Finder measured 2.2 in on 2026-11-03 and 2.5 was kept; the opmode was deleted 2026-12-07, `tools/logs/launcher_offset.py` still reads its logs) |
| Far-cell extra | -3.0 in |
| Angle offset | 0 deg |

## 2. Target lock

**Purpose.** While the lock is on, the robot turns itself onto a cell and the driver keeps full control of translation. The lock's turn command replaces the driver's turn stick.

**Inputs each loop:** the pose; the measured turn rate; the cell; the far-cell extra for it; a remembered aim correction for that cell in degrees; the driver's turn stick; the loop time; optionally a launch grid residual.

**Law.**

1. If the robot is closer than 12 in to the cell, the bearing is meaningless: command no turn and report "not aligned".
2. Aim = the aim heading of section 1 + the driver's nudge + the remembered correction. (With a launch grid residual: aim = bearing + residual + nudge + remembered correction.)
3. Error = aim - heading, the short way round.
4. Inside the dead band, command 0.
5. Otherwise: turn power = kP x error - kD x measured turn rate, plus a small static power in the same direction, limited to a maximum.

**Aligned** is true when the error is within the aligned angle **and** the robot is turning slower than the aligned rate.

**Driver's nudge.** The turn stick moves a trim at a fixed rate, up to a limit either way (stick right is clockwise). The trim is forgotten when the lock is released.

**Remembered correction.** A standing correction per cell, supplied by the caller. In the TeleOp the operator builds it from reports of where the last salvo landed ([teleop.md](teleop.md)).

**Release** clears the nudge and the readouts.

| Name | Value |
|---|---|
| kP (per radian) | 1.2 |
| kD (per rad/s) | 0.08 |
| Static power | 0.09 (0.05 until 2026-12-09: the robot stalled 2 to 3 deg off, the command at the turn dead zone 0.098; built, not run) |
| Maximum turn power | 0.6 |
| Dead band | 1.0 deg |
| Aligned: within / turning slower than | 2.0 deg / 25 deg/s |
| Nudge rate / limit | 40 deg/s / 15 deg |
| Minimum distance to the cell | 12 in |

The autos use the same law through *aim at a cell* ([motion.md](motion.md)), with a tighter aligned angle and a breakaway power.

## 3. Auto-launch zones

**Purpose.** A launch that takes itself: when the robot is in a good place, locked and still, a salvo goes without anyone pressing launch.

- Each cell has a **launch zone**: a circle of radius 10 in around its launch spot ([field.md](field.md)).
- The zone answers two questions: how far a point is from its center, and whether a point is inside.
- The spots keep the launch roughly straight on to the cell (within about 14 deg), about 34 in out (34.0 and 34.3 in), so the zone reaches from about 24 to 44 in from the cell. The flywheel speed there comes from the launch grid (section 4); the launch map's distance table is only the fallback ([flywheel.md](flywheel.md) section 5).

The behavior built on the zones is the TeleOp's ([teleop.md](teleop.md)): inside the zone of the locked cell the chassis is held; once the lock is aligned and the robot has stopped, one salvo is launched; if that has not happened within a time limit, the driver gets the robot back.

| Name | Value |
|---|---|
| Zone radius | 10 in |
| Stopped below | 4 in/s |
| Aligned and stopped for | 0.15 s |
| Chassis held at most | 2.5 s |

## 4. Launch grid (two-dimensional map; on from Start in the TeleOp and the shown autos)

**Purpose.** Replace "speed from distance, aim from a formula" with measured values per field position, because the best aim and speed vary with where the robot stands, not only how far it is.

**Status:** built after Hartland and used in every match at the Novi Qualifier of 2026-11-21. **The table in the code is the retune of 2026-12-08 to 12-10** (section 4.1): the rear cell from the Launch Grid Tuner's free-mode runs at the present launch angle, the audience cell from its own measured spots laid over the rear cell's mirror. The TeleOp always uses it, from Start, where it has data (section 4.5; back on it since 2026-12-09 late after two days on the 1-D maps of section 4.6; ran 2026-12-10 00:19 and 01:47, hub clock). Solo, the Solo Hat Trick and Daryl take their flywheel speed from it and, at their launch spots, the aim (Solo ran so 2026-12-10 00:46 to 01:52, Daryl 02:19 to 02:41); Blaser's Gambit is on the 1-D maps. History: both blue cells were measured on 2026-11-18, the near cell again on 2026-12-05 after the launch angle changed on 2026-12-04, and the far cell was the near cell's mirror from 2026-12-07; the launch angle was changed again by hand on 2026-12-08 between 22:49 and 23:23 (hub clock), which is why the table was retuned.

### 4.1 Data

For each measured spot: where the robot actually stood, the flywheel speed that scored, the **aim residual** (the heading that scored minus the bearing to the cell's center), and whether a shot was possible at all.

- **The near cell, `BLUE_REAR`,** is measured: 33 rows on the table of 2026-12-10, 15 measured good spots, 4 no-shot spots and 14 flagged estimated. `make_table.py` reads only the CSVs named on or after `RETUNE_FROM` "2026-12-08" (the retune with the tuner's free mode, [support-opmodes.md](support-opmodes.md) section 2.2): the rear runs of 2026-12-08 22:49, 23:23 and 23:29 and of 2026-12-09 22:58 and 23:08. The launch angle was changed by hand between the 22:49 and 23:23 runs (`ANGLE_CHANGE_AT` "2026-12-08_232000"): a file named before that key is at the old angle, its speeds are seeded with the shift the re-measured spots give and flagged estimated, and an old row within 6 in of a new one is dropped (`PAIR_RADIUS_IN` 6, `REPLACE_NEAR_IN` 6). Aim residuals are not shifted. History, no longer in the table: 30 spots from the tuner runs of 2026-11-12, 2026-11-18 and 2026-12-05 (the first angle change, `ANGLE_CHANGE_DATE` 2026-12-04), with the rulings `USER_NO_SHOT` (spot 10) and `USER_SHOOTABLE` (spot 16), which still stand in the script for those numbered spots.
- **The far cell, `BLUE_AUDIENCE`,** is its own measured spots laid over the MIRROR of the near cell about x = 0 (`AUDIENCE_MIRROR` True in `make_table.py`, `MIRROR_REPLACE_IN` 8): 29 rows on the table of 2026-12-10, 11 measured (10 from the audience run of 2026-12-09 23:38 and Solo's spot below), 4 still the mirror of rear spots (2 of them no shot) and 14 estimated. The 10 measured spots alone have no no-shot spot and leave the x = 36 column extrapolated, which is why the mirror stays under them; where both exist the speeds agreed within 16 ticks/s at 8 of 10 and the aims within 3.2 deg. History: the mirror alone from 2026-12-07 (the user: the cells are mirrors, so no far-cell sweep is run); measured on its own for a day (`AUDIENCE_MIRROR` False, 2026-12-08 late). The ball's path is kept: the flown launch line crosses the opening face at some y, and the mirrored robot aims its launcher line at that point of the mirrored face. The audience data of 2026-11-18 is at the old angle and is not used. A spot measured on the audience side after the angle change replaces the mirrored spots within 8 in of it and prints a `MIRROR CHECK` line (how far the mirror was from it). **Solo's audience spot (56, 36), measured 2026-12-10 01:36** (`2026-12-10_BLUE_AUDIENCE_013612.csv`, spot 256136, entered by hand because the tuner ran on the rear cell and was trimmed +17 deg onto the audience cell): 1383 ticks/s at heading -149.3 deg (pose -148.5, residual -2.5 deg); the grid there now reads 1387 and -2.3 deg (was 1440 and +1.5, pulled by the 23:38 spot at (60.8, 32.0), 1452 / +2.0, which disagrees with both it and the mirror by about 60 ticks/s and 3 to 4.5 deg: a candidate to re-shoot). Spot-checked untrimmed in the tuner (01:46) and the comp TeleOp (01:47): scored (user). The Solo run of 01:27 on the old value (1440, about 4 deg left) made 6 of about 10 audience pollen. The table is flagged seeded (`LaunchGridData.BLUE_AUDIENCE_SEEDED` true), so its answers print SEEDED although most of its good spots are measured. **History: the table was regenerated as the mirror on the night of 2026-12-07** (31 spots then, 7 of them the mirror of rear no-shot spots at x 35 to 36 and the far corner). Why then: in the TeleOp of 23:15 the screen said NO SHOT on the audience side at (52.7, 18.6), (51.9, 1.8) and (53.8, -2.4) because the old audience table (2026-11-18, old angle) held no-shot spots at (48, -0.6), (48.2, 11.1) and (48.6, 23.3); the driver reseeded the pose twice thinking it had drifted. The grid route tables were not regenerated.
- The red cells are the blue data rotated 180 degrees: red audience from the blue rear, red rear from the blue audience.
- Spots the tuner would have visited but nobody measured (near the walls) are **estimated** from their nearest measured neighbours and flagged. In the data, `estimated` = 1 therefore means an estimate from neighbours OR an old-angle speed seeded with a shift (the aim residual of such a spot is measured).
- The table is generated source, produced by a PC tool from the tuning run's log. It must not be edited by hand.
- **Layout of the generated table:** one table per measured blue cell (the rear and the audience), one row per spot, holding x, y, the speed in ticks/s, the aim residual in degrees, shot possible (1 or 0) and estimated (1 or 0); and a list of triangles, each three row numbers, so that the robot does not work out the triangles itself.
- The measured spots themselves are in `tools/launchgrid/data/`. They are data and are not on these pages.
- **The grid's speeds are POLLEN speeds.** A nectar load adds `Mechanisms.NECTAR_SPEED_DELTA` (100 ticks/s, [flywheel.md](flywheel.md) section 4) to the speed the grid gives. **In the competition TeleOp since 2026-12-09 late (user; in the TeleOp of 2026-12-10 01:47, hub clock, build 1f77514)** it adds `NECTAR_DELTA_A` + `NECTAR_DELTA_PER_IN` x the distance to the cell instead (18.5 + 2.21 x in, kept between 60 and 200: about +80 at 28 in, +120 at 46 in, +160 at 64 in; `TeleOpCompetition.NECTAR_DELTA_BY_DISTANCE`, `Mechanisms.setNectarDeltaByDistance`), the fit of the Launch Grid Tuner's nectar results of 2026-12-09 (rear 23:08, rms 10 ticks/s; the audience run of 23:38 scored at it untrimmed at 8 spots); a mixed salvo's nectar elements use it too. The autos keep the flat +100. The tuner's CSVs have nectar columns; `make_table.py` does not use them.

Because the residual is relative to the bearing, the grid's aim does not depend on the launcher offset or the far-cell extra of section 1; they are already in the data.

### 4.2 Lookup

Given a cell and a position, the answer is a speed, a residual and a **zone**:

| Zone | Meaning | Values |
|---|---|---|
| Interpolated | inside a triangle of measured spots | a linear blend of the three; a no-shot spot does not contribute |
| Extrapolated | outside all triangles | the value at the nearest point of the data's outline, at any distance |
| No shot | at a recorded no-shot spot, or nearest to one | still the nearby good spots' values; the zone itself is the warning, and the TeleOp refuses a launch from it |
| No data | the cell has no data at all | none |

There is **no fallback to the formula** while the grid is on: wherever the grid has values, they are used.

**What a lookup returns** (`LaunchGridMap.Result`): the zone, the speed, the residual, and four more things: `seeded` (the cell's table is the mirror, `BLUE_AUDIENCE_SEEDED`), `rotated` (the answer is for a red cell, from the blue data turned 180 degrees), `estimated` (the answer rests on an estimated spot, an old-angle seeded speed, or was held from the outline) and a `note` (for example "6.3 in outside the spots, nearest edge held"). The log line of a launch request prints them.

### 4.3 Use

- The grid supplies the flywheel speed (plus the operator's trim) and the aim residual to the target lock.
- During a Hive Dash it is looked up for the launch spot, not the current pose.
- In backup mode it is not used.
- **A launch from a no-shot zone is refused** (2026-11-19, user; `TeleOpCompetition.BLOCK_LAUNCH_IN_NO_SHOT`, true; first met in matches at the Novi Qualifier, next point). The driver's launch, the Hive Dash's and the auto-launch ask the grid for the pose's zone and are dropped with a `LAUNCH BLOCKED (who)` log line when it is NO_SHOT. While the robot stands in a no-shot zone the screen shows `NO SHOT` in the largest text with `LAUNCH BLOCKED: MOVE` under it, at the top. Not applied in backup mode or with a Pinpoint fault (the pose, so the zone, cannot be trusted), and never in an auto (an auto always launches). A launch already queued or running is not stopped.
- **Seen at the Novi Qualifier (2026-11-21).** For the audience cell the launches were refused at spots 30 to 35 in from the cell (blue frame x 47 to 54.5, y 11 to 29); the salvos into that cell started from 34 in and more. The driver stopped nearer to the cell as the day went on and only learned of the zone on arrival. There was one refused press in the five qualification matches; then 17 presses over the last 4.6 s of playoff match 3, 12 presses (2.0 s) in the final's tiebreaker and 8 (1.0 s and 0.6 s) in the last match, each ended by backing away. A press while a salvo is already running is logged as blocked too when the robot stands in the zone; it changes nothing. Nothing was changed for it.
- Every launch request logs the grid's answer beside the formula's and the map's, so practice sessions compare them.

### 4.4 Which spots a grid contains

The spot generator (used by the tuning opmode) keeps a lattice point for a cell only when all hold:

1. it is on the cell's open side;
2. it is at least 12 in from the cell;
3. the shot is within 75 deg of the opening's normal;
4. the robot, turned to its aim heading there, overlaps no hive support or flower stand (with the route planner's margin) and fits inside the walls less 3 in.

A point that fails only on a wall is slid toward the field center, up to 8 in: on each axis it is moved by as much as the robot's rectangle is over the limit, and that is repeated until it fits. The lattice is centered on the field with a 12 in pitch, giving about 30 spots per cell, visited as a serpentine sweep. Since 2026-12-07 the tuner's default sweep visits only the spots with no measurement at the present launch angle: `NEAR_SPOTS` = 16, 20, 23, 25, 27, 29 for the rear cell, and `FAR_SPOTS` = 23 for the audience cell (spot 23 at (57.2, 35.9), 1.2 in from Solo's launch spot (56, 36): one check of the mirror), with no extra spots ([support-opmodes.md](support-opmodes.md) section 2.2; before that the sweep visited 20 spots per cell with two extras for the audience cell). Since 2026-12-08 late the tuner's default is its free mode (`FREE_MODE` true), which visits no lattice spot: every point of the present table was marked by hand where the robot stood. The lattice and these lists apply only with `FREE_MODE` false.

### 4.5 The grid is the launch method of the TeleOp (2026-11-18) and of Solo, the Solo Hat Trick and Daryl (2026-11-19 to 21, and again since 2026-12-09 late); used at the Novi Qualifier

The competition TeleOp always takes the flywheel speed and the aim from the 2-D launch grid (sections 4.1 to 4.3), from Start; there is no choice at INIT and no control during a run. Where the grid has no data for the spot (and in backup mode, with a fixed distance, or when it has no speed), the speed is the launch map's by distance ([flywheel.md](flywheel.md)) and the aim is the aim heading of section 1. **The autos** (2026-11-19 to 21; [autos.md](autos.md)). The mechanisms are told to use the grid from Start (`Mechanisms.setLaunchGrid`), so the flywheel speed is the grid's for where the robot stands, the preload included (at the start wall that value is extrapolated). At a launch spot the aim is the grid's as well (*aim at a cell* with the grid: the bearing plus the residual, plus the program's trim); the preload from the start pose keeps the formula aim. A spot for which the grid has no values falls back to the launch map and the formula aim. The Cybugs and Primary autos (deleted 2026-12-07; the tag `autos-before-delete-2026-12-07` has them) kept the launch map and their own aim. Of the four autos that remain, Solo, the Solo Hat Trick and Daryl use the grid (`AutonSolo.LAUNCH_MAPS_1D` false, `DuoAutos.DARYL_LAUNCH_MAPS_1D` false); Blaser's Gambit takes the same two things from the 1-D maps of section 4.6 (`DuoAutos.LAUNCH_MAPS_1D` true). From 2026-12-08 to 2026-12-09 the TeleOp and every auto were on the 1-D maps.

A third method, the launch equation (two curves fitted to the grid's spots), was built and deleted on 2026-11-18 as the wrong approach; so was the choice of method at INIT (gamepad 1 Y) and the operator's left bumper + A cycle. They are in the git history (commit 0c481e0).

### 4.6 The two 1-D launch maps (2026-12-08, user): the TeleOp's and the autos' launch data for two days, now Blaser's Gambit's only

`LaunchMaps1D`, fitted from the Launch 1D Map Tuner's two runs of 2026-12-08 (29 points; [support-opmodes.md](support-opmodes.md) section 2.2a). **Present use: Blaser's Gambit only (`DuoAutos.LAUNCH_MAPS_1D` true; not run on them).** Since 2026-12-09 late the TeleOp (`TeleOpCompetition.LAUNCH_MAPS_1D` false, user; ran 2026-12-10: the grid retuned at the new launch angle, rear and audience, sections 4.1 to 4.3, with its no-shot zones refusing launches again under `BLOCK_LAUNCH_IN_NO_SHOT`), the Solo autos (`AutonSolo.LAUNCH_MAPS_1D` false: Solo, Solo Hat Trick) and Daryl (`DuoAutos.DARYL_LAUNCH_MAPS_1D` false) are back on the 2-D grid. **History, 2026-12-08 to 2026-12-09:** the maps were the TeleOp's launch data (they ran in the TeleOps of 2026-12-08 01:34 to 22:49 and 2026-12-09 19:01 to 19:31, hub clock) and, from 2026-12-08, every auto's (Solo ran on them 11 times and the Hat Trick twice on 2026-12-08). The rest of this section describes a switch that is on (`LAUNCH_MAPS_1D` true): the grid answer (the speed in the coordinator, `Mechanisms.setLaunchMaps1D`, and the target lock's aim; in an auto `AimAtCell.withMaps1D`) comes from these maps instead of the spots of sections 4.1 to 4.3. The answer has the grid's form (residual = heading minus bearing), so nothing downstream changed; the remembered-aim trims and the nudge add on top.

- **Speed (pollen) by the distance to the cell only, the same for every cell:** 1375 ticks/s out to 38 in, then 1375 + 4.55 t + 0.0603 t^2 (t = distance - 38; 6 ticks/s rms over the points beyond 38 in), held beyond 80 in. Nectar adds `NECTAR_SPEED_DELTA` +100 (it scored at 5 of 6 tested points).
- **Aim by the angle around the cell, from the BEARING only (2026-12-08 late, user: "get rid of them both"; in the TeleOps from 2026-12-08 22:32 hub clock, build ecbff0a, and of 2026-12-09):** the residual from the bearing to the cell's center (heading minus bearing) at 38 in is the rear arc's table (11 points every 15 deg plus the three free-mode points), linear between points, the nearer end held on the closed side. Nothing else is added: the launcher offset (2.5 in right) has the same form as the map (a sideways offset constant in inches), so it is held in the table, and the far-cell extra (3 in, a stopgap for pose drift) is gone from the maps. The table was converted from the geometric-aim values by +3.77 deg (asin(2.5/38); the aim changes by at most 0.55 deg, at 20 in) and the free-mode points exactly; -120 deg is now the rear value alone (-7.03). A cell at x > 0 (audience) is read with its angle turned 180 deg; this is NOT measured: the audience's one trimmed point (60 deg, 38 in) is +0.22 deg from the bearing, 7.3 deg counterclockwise of the turned rear table there (-7.03); the far-cell extra gave about 4.5 of those degrees, so without it the audience aim is clockwise of that point until audience points are taken (a mirror with the sign flipped predicts -14.9, further off). The red cells follow by the field's 180 deg symmetry. Away from 38 in the residual scales as 1/distance (a constant sideways miss; the -120 deg line from 38 to 68 in agrees within 1.4 deg).
- Checked against all 29 points: the aim within 1.4 deg at the trimmed points, within 5.6 deg at the points that scored on their first salvo (inside the scoring window), the speed within 10 ticks/s except 62 in (rear 1542, map 1519).
- **No no-shot zones** (the user: the drive team decides), so `BLOCK_LAUNCH_IN_NO_SHOT` never refuses a launch while the maps are on.
- **More points (2026-12-08, user: a point taken anywhere is just another point of the two tables, not a local correction; in the TeleOps from 2026-12-08 18:46 hub clock):** a point from the tuner's free mode ([support-opmodes.md](support-opmodes.md) section 2.2a) goes into the ANGLE table at its map angle, its residual turned into the table's 38 in value by the same 1/distance rule (`LaunchMaps1D.residualAtArcRadiusDeg`), and its pollen speed into the SPEED fit. (A first version that day added them as local corrections within 12 in, `SPOTS`; the user did not want that, and it was replaced before it ran.) The first three come from the free-mode run of 02:41 (rear cell, near the garden; the run's last two points, 8.5 and 10.5 deg further right and taken later, were left out by the user as drift): angle table 128.8 deg +10.60, 139.4 deg +5.38, 140.5 deg +6.45 (measured +7.03 at 57.1 in, +3.93 at 52.0 in, +4.50 at 54.4 in); speed fit refitted with 57.1 in 1504, 52.0 in 1451, 54.4 in 1466: slope 4.950, curve 0.04867 (2 to 4 ticks/s more from 44 to 62 in). Effect: 139 to 141 deg now 2 to 3.5 deg further right at every distance (and in every cell, by the symmetry); 128.8 deg was already where the table had it, so at the 02:27 garden shots (131 to 136 deg) the aim changes by 0 to -0.8 deg only. Why: the open side's arc (105 to 165 deg) was measured at 38 in only, and the TeleOp of 2026-12-08 02:27 launched seven times from 50 to 60 in at map angles 127 to 136 deg (near the garden, rear cell) with +6.8 to +7.7 deg from the geometric aim, which the user saw go too far left.

## 5. Target T1: drift is accepted, and allowed for in one place

Not in the code. See "As built and target" in the [README](README.md).

### 5.1 The weakness

The pose drifts as the robot travels away from where it was seeded. Measured with the Launcher Offset Finder on 2026-11-03 (the opmode was deleted 2026-12-07; its logs are still read by `tools/logs/launcher_offset.py`): about 3 percent of the distance, roughly 4 in sideways after crossing the field, following the start wall.

The code allows for it in four places that do not know of each other:

| Allowance | Where it lives | Value |
|---|---|---|
| Far-cell extra | the aim heading (section 1) | -3.0 in sideways when aiming at the far cell |
| The far cell's launch spot | a typed-in field position ([field.md](field.md)) | y = 7.5, where the launcher offset alone gives 10.25 |
| The autos' aim trims | before 2026-11-17: Solo, Daryl, Cybugs, Primary ([autos.md](autos.md)); today every launch of Solo, Daryl and Blaser's Gambit carries a trim of 0 deg on the grid (`GARDEN_AIM_TRIM_DEG`, `FLOWER_AIM_TRIM_DEG`, `THIRD_AIM_TRIM_DEG`, `D_GRID_TRIM_DEG`, `D_REAR_TRIM_DEG`, `D_PRELOAD_TRIM_DEG`, `B_*_TRIM_DEG` all 0.0; the preload of Solo has none) | -8.0 deg at the audience launch spot, **added to** the far-cell extra; -2.5 deg after 2026-11-17 for the formula aim. The grid's residual replaced both (2026-11-19). Cybugs and Primary (deleted 2026-12-07) kept -2.5 / -8.0; `D_GARDEN_TRIM_DEG` and `D_WALL_TRIM_DEG` still hold -2.5 in `DuoAutos` and nothing reads them |
| The operator's remembered aim | the TeleOp ([teleop.md](teleop.md)) | 3 deg per report, up to 10 deg either way per cell |

Two of these work against each other. By the formula of section 1, at the autos' audience launch spot the far-cell extra turns the robot about 5.5 deg to the left and the trim turns it 8 deg to the right, a net of about 2.5 deg right. The TeleOp marks asked for an allowance in one direction and the auto launches for the other, which is itself evidence that the drift depends on the path driven.

### 5.2 Decision (team, 2026-11-17)

**Some drift is accepted.** What the drift will be in a match cannot be predicted: it depends on the start, the path, contact with other robots and wheel slip. The pose is not corrected by a model. **The operator's trims are the answer:** they keep the aim on the cell as the pose wanders.

A correction model in the localizer (a skew about the seed point) was considered and rejected for this reason.

Decided the same day:

| Point | Decision |
|---|---|
| The autos' two opposing allowances | the far-cell extra is not applied in the autos; each trim is set to the net value (built 2026-11-17; in every auto run since, the Novi Qualifier's included) |
| The remembered aims in a TeleOp restart | saved, so a restart in a match keeps them (built 2026-11-17; run: 20 restarted TeleOps continued with them) |
| The match screen | shows the aim trim of each of the alliance's cells (built 2026-11-17; in every TeleOp build since) |

### 5.3 Requirement

1. The pose is used as it is. Nothing tries to predict its drift.
2. In the TeleOp the operator's remembered aim is the compensation. It is a first-class control: one press, logged, and never lost while the drift it corrects is still in the pose.
3. A fixed allowance is only a starting point for the trims. It exists once and other values are worked out from it, not typed again.
4. An auto drives the same path every time, so its drift repeats. Each auto launch carries **one** trim that holds all of its allowance.
5. Everything that uses a position without aiming must work with the accepted drift.

### 5.4 Design

**The aim for a cell** is the sum of four named parts, built in one place and used by the TeleOp's lock, the dashes and the tuners:

| Part | Source | Lives |
|---|---|---|
| Geometry | bearing and the launcher offset (section 1) | fixed |
| Starting allowance | one tunable value per cell: today's far-cell extra for the far cell, 0 for the near cell | until changed between events |
| Remembered aim | the operator's reports | until a reseed |
| Nudge | the driver's turn stick | until the lock is released |

- **The far cell's launch spot is worked out, not stored.** A launch spot is where the robot stands square to the wall with the launcher's line through the cell: the cell's y, shifted by the launcher offset and by the starting allowance. For the blue audience cell that is 12.75 - 2.5 - 3.0 = 7.25. In the code the spot is its own stored number, 7.5, set when the allowance was a little different, and the far-cell extra is another. Change the extra and the lock aims with the new value while the Hive Dash and the auto-launch zone still send the robot to the old spot, where it then has to stand slightly turned. With today's values the two differ by 0.25 in, which is under half a degree and harmless. The target removes the second number so they cannot drift apart: change the allowance and the spot and its zone move with it.
- **Where the worked-out spot lives: a proposal, for the team to confirm.** The layers of target T5 ([architecture.md](architecture.md) section 2.1) let the field model use nothing but `math`, and keep the dashes from using the aiming code. But the spot is worked out from the launcher offset and the allowance, which are aiming values. The rebuild of 2026-11-17 settled it this way: the field model holds how far out a spot stands (55.4 in) and the rule; the aiming code supplies the sideways offset and gives out the spot; the opmode hands the spot, and the aim from it, to the dashes.
- **Built 2026-11-17:** the remembered aims are saved with the pose hand-over ([teleop.md](teleop.md) section 5.1; 20 TeleOp starts continued them, 2026-11-17 to 2026-12-01, two with values that were not zero, 2026-11-19 19:15 and 2026-12-01 20:23); the match screen shows both cells' aim trims ([teleop.md](teleop.md) section 11; in every TeleOp build since, the logs do not show the screen); each auto launch has one trim and no far-cell extra ([auto-pieces.md](auto-pieces.md) section 5; in every auto run since 2026-11-19: all 113 aims in the auto logs to 2026-12-01 have one trim, 0 deg, 82 on the launch grid and 31 by the formula for the preload). The -2.5 deg trim that replaced the -8.0 has not run: no auto ran between 2026-11-07 and 2026-11-19, the far-cell launches aim on the grid with trim 0 since then, and -2.5 was left only in Cybugs and Primary (Primary last ran on 2026-11-06, Cybugs on 2026-11-07; both were deleted on 2026-12-07) and in two `DuoAutos` values that nothing reads.
- **After each event** the log tools report, per match and per cell, the remembered aim the operator ended on. A value that repeats becomes the next starting allowance. This is how the fixed part follows what actually happened without anyone guessing.

**The accepted drift is a number: 4 in.** Features that use a position without aiming are checked against it:

| Feature | Margin today | Against 4 in |
|---|---|---|
| Auto-launch zone | 10 in radius | inside |
| Dash arrival | 2 to 2.5 in tolerance, then the lock aims | inside: the lock and the trims take over |
| Route planner clearance of a flower stand | 3 in | **smaller than the drift**; see target T9 ([dashes.md](dashes.md)) |
| Park corner | part of the robot in the zone; about 4 in inside | at the limit |
| Flower approach in an auto | the ram and the wall take up the error | inside |

The driver's reseed ([teleop.md](teleop.md) section 9) remains the remedy when the pose is further out than that.

### 5.5 What is left

| Item | Change |
|---|---|
| Far cell's launch spot | worked out from the allowance: y = 7.25 from today's values instead of the stored 7.5. **Held back:** the generated grid route tables are built for the stored spot and would have to be regenerated, for a quarter of an inch |
| The aim built in one place | the TeleOp's lock, the dashes and the tuners each still add the far-cell extra themselves |
| After each event | the log tool that reports the remembered aim per match and per cell |

### 5.6 Waits on

One practice launch per auto program, to confirm the converted trims. The launch spot change waits on a regeneration of the grid route tables.
