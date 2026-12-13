# Auto pieces: places, actions, costs, lessons and retired programs

The catalog the autos are built from (2026-12-07, the user: "a place we can draw from when making new autos", so that an old auto that is no longer used can be deleted without losing what it knew). The programs as built, with their status, are in [autos.md](autos.md); this page is what they are made of and what was learned making them.

Building blocks: [motion.md](motion.md), [mechanisms.md](mechanisms.md), [aiming.md](aiming.md). Positions and rules: [field.md](field.md).

All poses are in the blue frame (x toward the audience, y toward the Blue Wall; heading 0 deg = +x). Red is the same turned 180 deg about the field center, with the cells swapped ([autos.md](autos.md) section 1.1).

**To make a new auto:** choose the places from section 1, the actions between them from section 2, add up the costs of section 3 against the 30 s, and read section 4 for what went wrong before. Then `tools\launchgrid\spot-audit.cmd` for any launch spot you add (a launch spot the grid knows is MEASURED or MIRRORED; one it does not is a guess), and `python tools/logs/auto_piece_times.py` for the costs from the logs.

## 1. Places

Grid status is `spot-audit.cmd` on the table of 2026-12-10 (`LaunchGridData` made from the Launch Grid Tuner's retune runs of 2026-12-08 to 12-10, [aiming.md](aiming.md) section 4.1; the status column was last read on 2026-12-07 before that, and those values are history). MEASURED = three measured corners; MIRRORED = every corner is a rear-cell spot mirrored or a spot measured on the audience side (the audit prints both as "mirrored from the rear cell"); SEEDED = a corner is from an old launch angle or estimated, a guess; OUTSIDE = outside every triangle, the grid holds its nearest edge; NO SHOT = in a triangle with a no-shot corner. Speeds in ticks/s, aim residual in degrees. Solo, the Solo Hat Trick and Daryl read the grid; Blaser's Gambit reads the two 1-D launch maps ([autos.md](autos.md) section 1.3). Programs in italics were deleted on 2026-12-07 (*Cybugs*, *Primary*, *Garden Side*, *Flower Side*, *Boomerang*, *Triple Tip*); their spots stay as catalog entries.

| Place | Pose | Used by | Origin | Grid status (speed, residual) |
|---|---|---|---|---|
| Rear-wall start | (-63.4, 16.0), 0 deg | Solo, Solo Hat Trick, Daryl, *Boomerang*, *Triple Tip*, *Garden Side*, *Cybugs*, *Primary* | the tile marks; the preload launches from here (Solo, Daryl, *Boomerang*, *Triple Tip*, *Garden Side*) | OUTSIDE (1396, +1.1, extrapolated; a measured spot is 0.2 in away); the preload takes the speed from the grid (`PRELOAD_GRID_SPEED`), the aim from the formula |
| Audience-wall start | (63.4, 7.5), 180 deg | Blaser's Gambit, *Flower Side* | y 7.5 is on no tile seam, not decided ([autos.md](autos.md) section 9) | OUTSIDE 1413, +6.8 (a measured spot is 0.2 in away) |
| Audience launch spot (grid) | (56, 36) | Solo (three salvos), Daryl, Blaser's Gambit, *Flower Side* | chosen 2026-11-19 on the grid; (48, 36) before that | 1387, -2.3, interpolated: the spot itself was measured on 2026-12-10 (the row (55.8, 35.9): 1383, -2.52); the audit still says SEEDED because one corner of its triangle, (57.8, 48.0), is estimated; the corner (60.8, 32.0), 1452 / +2.0, disagrees and is a candidate to re-shoot ([aiming.md](aiming.md) section 4.1) |
| Rear launch spot, *Triple Tip's* | (-55.6, 26.2) | Daryl, Blaser's Gambit, *Triple Tip*, *Garden Side*; *Boomerang* until 2026-11-21 | chosen in a measured zone of the 2026-12-07 grid | SEEDED 1386, +5.6 (two of its three corners are estimated; the nearest measured good spot is 10.2 in away, the nearest no-shot spot 13.9 in) |
| Rear launch spot, Solo Hat Trick's (2026-12-08) | (-48, 36) | Solo Hat Trick (both rear salvos) | the launch grid's rear spot 19 (35.3 in from the cell, 139 deg around it); the user moved it from (-55.6, 26.2) the same day: about where the seam, wall flower and back-out legs meet, those three legs 100 in instead of 133 | SEEDED 1374, +8.8 (one corner estimated; the nearest measured good spot is 5.0 in away). On the 1-D maps, the Hat Trick's data from 2026-12-08 to 12-09 and in its two runs: 1375 ticks/s, +6.6 deg from the geometric aim |
| Rear launch spot, *Boomerang's* | (-57.6, 26.2) | *Boomerang* (set the evening of 2026-11-21, never ran) | 2 in nearer the wall; back corner 4.8 in from it (the user, 2026-11-21) | SEEDED 1391, +5.3 |
| Rear spot at the start wall | (-61.5, 15.25) | *Cybugs*; *Garden Side* before 2026-11-21 | beside the start | SEEDED 1395, +2.6 |
| Audience spot at the wall | (61.5, 7.5) | *Flower Side* before 2026-11-21 | beside the audience-wall start | SEEDED 1409, +6.9 |
| Audience launch spot on the flower line | (50, 26.3) | *Cybugs*, *Primary* | 31.6 in from the cell, on the line of the audience flower | MIRRORED 1377, +3.4 on the 2026-12-10 table, the nearest no-shot spot 30.5 in away; it was NO SHOT on the tables to 2026-12-07 (a no-shot corner 3.3 in away at the old launch angles) and has not been shot from since |
| Rear launch spot on the flower line | (-50, 26.3) | *Primary* | the mirror of the above | SEEDED 1372, +6.7 |
| Garden pre-position | (-59.8, 46.0), 105 deg | Blaser's Gambit, the Solo Hat Trick; Solo until 2026-12-08, Daryl until 2026-12-10; the deleted ones | the angled approach, section 2.3 | not a launch spot |
| Garden pickup end | (-59.8, 58.5), 105 deg | the same | the last 12.5 in at 0.5 power in the one-leg form | |
| Garden slide (2026-12-08) | pre-position (-63.65, 35.0), 90 deg (the side-flush x + 0.5 in); pressed into the corner: the target (-67.15, 63.12), 3 in past the side-flush x -64.15 and 2 in past the front-flush y 61.12 | Solo, Daryl (since 2026-12-10) | section 2.3 | not a launch spot |
| Audience-wall flower | pre-position (38.0, 26.3), flower (55.3, 26.3), 0 deg; back-out end (46.3, 26.3) | Solo, Solo Hat Trick, Blaser's Gambit, *Flower Side*, *Primary* | tuned on the robot; Solo and the Hat Trick approach it turned 5 deg (section 2.4) | |
| Audience-wall flower, Daryl's line (2026-12-10) | as above with y 24.3: pre-position (38.0, 24.3) at 5 deg, flower (55.3, 24.3), back-out end (46.3, 24.3) at 0 deg | Daryl | 2 in toward the centre line (`DuoAutos.D2_FLOWER_Y`): on 26.3 Daryl turned to +13 deg on contact and the ramp missed (02:19 run); Solo picks up on 26.3 | |
| Blue Wall flower | pre-position (-26.3, 38.0), flower (-26.3, 55.3), 90 deg; back-out end (-26.3, 46.3) | Solo, Solo Hat Trick, Daryl, Blaser's Gambit, *Boomerang*, *Triple Tip*, *Garden Side*, *Cybugs*, *Primary* | the audience poses rotated 90 deg, not measured; has a Dashboard nudge | |
| East helper | (36, 40) | Solo, Daryl, Blaser's Gambit, *Cybugs*, *Primary* | pass-through around the outside of the hive on the audience side | |
| West helper | (-36, 40) | *Primary*, *Cybugs* (park path) | the same, rear side | |
| Seam pickup (2026-12-08) | pre-position (0, 44), 90 deg; pressed into the wall: the target (0, 63.1), 2 in past the front-flush pose (0, 61.1) | Solo Hat Trick | four pollen in a line along the center tile seam x = 0 from the Blue Wall inward (the user, 2026-12-08: between the Blue Wall flower and the loading zone); four pollen of about 2.8 in end to end reach about y 59.8, so the pre-position's front edge is about 6 in short of the line | not a launch spot |
| Nectar swoop (2026-12-10) | start (44, 61), end (10, 61) (14 until 2026-12-13), heading 180 deg (the intake leading) | Daryl | 2 nectar side by side along x at the loading zone's inner corner nearest the garden (x 23.9, y 59.1); the line was a guess that picked both up in the runs of 2026-12-10; section 2.8 | not a launch spot |
| Park via point | (-20, 44) | Daryl, Blaser's Gambit, Solo Hat Trick, *Boomerang*, *Triple Tip*, *Garden Side* | arriving from the rear side | |
| Park, hive side | (22, 55.1), 90 deg (Solo, from the audience side) or 30 deg (via (-20, 44)) | Solo, Daryl, Blaser's Gambit, Solo Hat Trick | 4 in nearer the center in x and 2 in farther in y than (26, 53.1), the user, 2026-11-20 | |
| Park, hive side, old | (26, 53.1), 90 deg | *Cybugs*, *Primary* | | |
| Park, audience side | (40, 55.1), 90 deg | *Flower Side* | y 55.1 since 2026-11-21 | |
| Plain park (Solo switch) | (51.1, 54.0), 180 deg | Solo with `FINAL_FLOWER_ENABLED` false | | |

At y 55.1 the robot's front edge ends 6 in from the wall and about 6 in inside the loading zone (8 in and about 4 in at y 53.1).

## 2. Pieces

### 2.1 Drive legs

All are *drive to pose* with different options.

| Leg | Power limit | Ends within | Time cap |
|---|---|---|---|
| Ordinary | the leg power | 1 in, 2 deg, after 0.2 s | from distance |
| Pass-through | the leg power | 3 in, 10 deg, at once | from distance |
| Launch spot | the leg power | 3 in, 12 deg (Solo from 2026-11-19, the duo programs from 2026-11-20; 2.5 in, 6 deg before) | from distance |
| Cross-field | the cross power | as pass-through or launch spot | from distance |
| Slow (garden pickup) | 0.35 | 3 in, 10 deg | from distance at a slow speed |
| Back-out | the leg power | 1.5 in (2.5 in at a wall flower), 10 deg | from distance |
| Wall flower pre-position | the leg power | 2.5 in, 4 deg | from distance |
| Back-out, not stopping (Daryl, 2026-12-10; `DuoKit.backOutPassLeg`) | the leg power | 2.5 in, 10 deg, at once | from distance |
| Cross-field point, not stopping (Daryl's east helper and park via point, 2026-12-10; `DuoKit.crossPassLeg`) | the cross power | 4.0 in, 10 deg, at once | from distance |
| Garden slide pre-position | the leg power | 2.5 in, 5 deg, at once | from distance |
| Garden slide | 0.5 | never reached (0.5 in, 5 deg) | 1.3 s fixed |
| Nectar swoop (Daryl) | 0.65 | 3 in, 10 deg, at once | 2.5 s fixed |
| Ram | 0.6; with the angled approach the turn power is capped at 0.15 (`DriveToPose.withMaxTurn`) | never reached | 0.6 s fixed |
| Park | 1.0 | 2.5 in, 5 deg | 3.0 s fixed |

**Time cap from distance:** max(1.5 s, 1.0 s + distance / speed), plus 0.5 s for a turn over 120 deg, at most 8 s. The speed is 22 in/s at 0.6 power and scales with the leg's power limit.

**Leg and cross power.**

| Program | Leg power | Cross power | Pass-through settle |
|---|---|---|---|
| Solo, Daryl, Blaser's Gambit (and the deleted *Cybugs*, *Primary*, and from 2026-11-21 *Flower Side* and *Garden Side*) | 0.85 | 1.0 | 0 s |

Blaser's Gambit runs its three long legs at 1.0 (`B_LONG_LEG_POWER`). Daryl runs the legs from the swoop end through the rear via point (-20, 44) to the rear launch spot at 1.0 (`D2_LONG_LEG_POWER`) and uses the wall flower pre-position's tolerances at the audience flower too.

The launch spot tolerance is deliberately loose: the aim step that follows turns the robot onto the cell. The tight tolerance ran legs to their time caps because the drive stalls short of its target.

### 2.2 Launch

Aim at the cell (with the launch's aim trim), then launch one salvo and wait for it to complete or be dropped.

- **A salvo is always launched**, whatever any count says. A count that under-reads must never throw a salvo away (the user, 2026-11-06: an auto never skips a salvo on an empty counter).
- The leg before a launch ends at a heading that already includes the aim and the trim, so the aim step only fine-tunes.
- **Each launch has one aim trim, which holds all of its allowance.** The far-cell extra of [aiming.md](aiming.md) is not applied in any auto (built 2026-11-17; before that the far-cell launches got the extra and a -8.0 deg trim, which worked against each other).
- **The arm before a salvo.** Blaser's Gambit: the pusher goes to the launch-ready position on the last leg to a launch spot and is dropped when the salvo starts (`Mechanisms.requestLaunchReady`, 141 deg; from there the salvo turns 259 deg, not 400). Solo, the Solo Hat Trick and Daryl make no such request since 2026-12-10 (`TELEOP_LOAD_CONTROL`, `D_TELEOP_LOAD_CONTROL`; `Mechanisms.setManualLoadControl`): the arm rests at HOLD while the robot gathers and the salvo starts from HOLD (about 0.25 s longer per salvo), unless one of Daryl's late ready moves below has moved it. The 90 deg lock (`preparePusherForLaunch`) has had no callers since 2026-12-07.
- **How a launch is aimed.** `AimAtCell` turns the robot in place with the target lock's law until it is within 1.0 deg and turning slowly for 0.15 s, or 0.6 s have passed, then the drive stops (`AimAtCell.ALIGNED_DEG`, `HOLD_SEC`, `TIMEOUT_SEC`; a breakaway turn power of 0.14 breaks the stall short of the aim). Two aims exist: the **formula aim** (the bearing from the launcher's line to the cell; the preload of all four autos, from the start pose, where the grid only extrapolates) and the **launch-data aim** (`withGrid()`: the bearing plus the 2-D launch grid's aim residual at the pose the robot is really at; `withMaps1D()`: the same from the two 1-D launch maps; every other salvo: Solo's garden, flower and third salvos, the Hat Trick's, Daryl's four later launches, all on the grid, and Blaser's Gambit's three later salvos on the 1-D maps). The AIM log line says `grid residual +x deg` or `formula aim`. The leg to a launch spot already ends at a heading that includes the grid residual and the trim, so the aim only fine-tunes. The far-cell extra of [aiming.md](aiming.md) is never applied (every call passes 0.0) and every trim is 0. The flywheel speed comes from the launch data from Start in all four programs (the preload's speed from the grid, `Mechanisms.setLaunchGrid`; Blaser's Gambit's from the 1-D maps, `Mechanisms.setLaunchMaps1D`). **Daryl's aims (2026-12-10; built, not run):** an aligned window of 1.3 deg instead of 1.0 (`AimAtCell.withAlignedDeg`, `DuoAutos.D2_AIM_ALIGNED_DEG`) and an aim that is already inside the window and not turning on its first loop ends at once with the line `AIM aligned ON ARRIVAL` (`withAcceptOnArrival`, `D2_AIM_ACCEPT_ON_ARRIVAL`; [motion.md](motion.md) section 3).
- **The wait-launch variant** (`DuoKit.aimWaitLaunch`, Daryl and Blaser's Gambit): aim at once, rest aimed, wait until a time since Start (`DuoKit.waitUntil`, which writes one `AUTO WAIT <label> until <t> s: waited <s> s (on time | the time had already passed)` line and no `AUTO TIMING` line), then launch at once. The aim is not repeated after the wait, so a robot pushed during the wait launches from where it was pushed to. The flywheel stays at speed and the pusher at launch-ready during the wait. Used by Blaser's Gambit's preload (until 7.0 s, formula aim). Daryl's last salvo used it until 2026-12-10 (until 23.8 s, grid aim); Daryl has no wait now.
- **The pieces Daryl added on 2026-12-10** (the coordinator's side is in [mechanisms.md](mechanisms.md) sections 3.1a and 9; the values in section 5):
  - **Partial salvo** (`Mechanisms.launchPartial(n)`; ran 2026-12-10 02:19 to 02:41 with n = 2): launches the first n pollen of a four-pollen load and keeps the rest at the front of the track. The arm waits for the flywheel's band (at most 1.5 s), moves forward to 15 deg past the n-th pollen's predicted exit, and returns to the HOLD. The step ends when the forward move is done, or, with a release margin (`launchPartial(n, marginDeg)`, Daryl 8 deg; built, not run), as soon as the arm is that far past the n-th pollen's predicted exit. An arm resting 8 to 130 deg past the HOLD is first moved back to it; not one resting short of it, and not after a pollen ready move, which Daryl makes on the leg to the spot (built, not run).
  - **Assumed load** (`Mechanisms.setAssumedLoad(letters, check)`; ran without the check): the next launch takes its load from the auto, first out first (`PPNN`), instead of from the track sensors; a mixed load is launched as a mixed salvo in that order (mixed salvos must be allowed for that launch, `setMixedSalvoAllowed`). From the moment it is set the flywheel and the servo follow its first element. **With the check (built, not run):** the sensors are read once, just before the arm leaves the HOLD, and a steady reading of only pollen and nectar replaces the assumption (`LOAD CHECK` line); an empty, unknown or changing reading keeps it.
  - **Late ready move** (`DuoKit.readyWhenClose`; built, not run): wraps the leg to a launch spot and sends the arm ahead as late as possible, once the predicted time to the salvo start (the distance left over the speed, plus 0.2 s for the aim) is no more than 0.5 s for the move plus a 0.2 s buffer; if that never happens it fires as the leg ends. For an all-pollen salvo the arm goes to 110 deg past the HOLD (`Mechanisms.requestPollenReadyNow`; refused when the track reads a nectar); for the assumed mixed load to that load's launch-ready angle (`requestAssumedReadyNow`). Both are the mixed salvo's fast move and are refused unless the arm rests from 30 deg short of a HOLD to 15 deg past it (`Mechanisms.EARLY_READY_SHORT_TOL_DEG`, `EARLY_READY_HOLD_TOL_DEG`) and nothing else runs. Daryl uses it on the legs to the garden salvo, the partial salvo and the wall flower salvo (110 deg) and to the mixed salvo.
  - **Preload speed wait and approach** (`Mechanisms.setNextLaunchWithin(15)`, ran 02:41; `setNextLaunchApproach()`, built, not run): the next launch is released only when the flywheel is within 15 ticks/s below its setpoint (for at most 2.0 s, then the band alone, with the line `LAUNCH SPEED NOT met, released by the cap`), and the arm goes to 141 deg while it waits. Daryl now sends the arm to 141 deg at Start by the fast move (`requestPollenReadyNow(Pusher.LAUNCH_READY_DEG)`) and asks for the approach only if that is refused (built, not run). One launch each: both are cleared when a salvo starts or a launch is dropped.
  - **Early release** (`Mechanisms.launchUntilOut(15)`; built, not run): the launch step ends once the arm is 15 deg past the rearmost element's predicted exit, and the next leg starts while the arm finishes its sweep (`SALVO last element out` line). It ends early only for a salvo it started itself, not for one still finishing from the step before.
  - **No pusher check after a salvo** (`Mechanisms.setPusherCheckAfterSalvo(false)`; Daryl sets it at INIT for the whole auto, `DuoAutos.D2_PUSHER_CHECK` false; built, not run): the encoder re-homes the arm instead, so a check's search sweep cannot still be running when the next gather's elements come in.
  - **No ramp waits before a launch** (built, not run): the ramp stows during the aim and the salvo; it does not block a shot.

### 2.3 Garden pickup

1. **Pre-position** at (-59.8, 46.0), heading 105 deg: the intake mouth angled toward the rear wall so the pollen lying along the wall are caught, not plowed ahead.
2. **Slow pickup** along the wall to (-59.8, 58.5) at the same heading, power limit 0.35.
3. **Square approach:** turn to heading 90 deg, 3 in off the rear wall.
4. **Square on the wall:** the side wall, then the front wall ([motion.md](motion.md)).

**In one leg.** Solo (since 2026-11-19, `GARDEN_ONE_LEG`) and Blaser's Gambit (since 2026-11-21; `DuoKit.gardenLeg`), and the deleted *Boomerang* and *Triple Tip* (built on Solo) and *Garden Side*, run steps 1 and 2 as a single leg to the end of the pickup, (-59.8, 58.5) at 105 deg, the last 12.5 in at power 0.5, and limit the squaring to 0.8 s for the two walls together (Solo's squaring is on, `GARDEN_SQUARING`, with the push deeper into the corner off, `GARDEN_DEEPER_PUSH`). Daryl ran the four steps as listed, without the 0.8 s limit (its squaring took 1.34 s on 2026-11-21), until it took the garden slide on 2026-12-10; the four-step form is still in its code behind `DuoAutos.D_GARDEN_SLIDE` false. With the slide on, Solo's `GARDEN_ONE_LEG`, `GARDEN_SQUARING` and `GARDEN_DEEPER_PUSH` have no effect in Solo (the Hat Trick still uses the one leg and the deeper push).

**The garden slide (Solo since 2026-12-08, user: "sliding along the wall straight on into the garden"; ran six times on 2026-12-08 and four on 2026-12-10; `AutonSolo.GARDEN_SLIDE`, the hook `slideGarden()`, off in the Solo Hat Trick; Daryl since 2026-12-10 with Solo's values, `DuoAutos.D_GARDEN_SLIDE`, ran three times that day).** In place of the steps above:

1. **Pre-position** at the side-flush x + 0.5 in, y 35, heading 90 (blue (-63.65, 35.0)): the left side to the rear wall, the front (9.88 in ahead of the origin) short of the garden, which starts at about y 47. Tolerance 2.5 in, 5 deg.
2. **Slide** along the wall into the corner, intake on, at power 0.5 (`GARDEN_SLIDE_POWER`), the target 3 in past the side-flush x (`GARDEN_SLIDE_INTO_WALL_IN`: a light push that keeps the side on the wall) and 2 in past the front-flush y (`GARDEN_SLIDE_OVERSHOOT_IN`), so the leg ends by its time limit of 1.3 s (`GARDEN_SLIDE_SEC`; 2.0 s until 2026-12-09) pressed in the corner at about (-64.15, 61.12); TIMED OUT is expected, as at the seam.
3. **No hold** in the corner (`GARDEN_SLIDE_HOLD_MAX_SEC` 0; Daryl has no hold step at all). Until 2026-12-09 it was a hold, intake on, until full or 0.5 s. **Since 2026-12-09 late (user: the first jab gets the pollen; ran 2026-12-10 01:27 and 01:52 in Solo, 02:19 to 02:41 in Daryl) the slide's time limit is 1.3 s (was 2.0) and the hold 0 (was 0.5):** the six 2026-12-08 slides reached the corner 0.94 to 1.04 s in and then spent 1.5 s there; about 1.2 s saved.
4. **Jam kick** (2026-12-10, user; ran in Solo 01:27 and 01:52 and in Daryl's three runs; `GARDEN_KICK`, Daryl `D_GARDEN_KICK` with Solo's values): 0.5 s after the slide ends (`GARDEN_KICK_AFTER_SEC`), while the robot already drives the helper leg (no time added), the intake runs OUT at full speed (`GARDEN_KICK_POWER` -1.0, `Intake.setOutPowerOverride`) for 0.10 s (`GARDEN_KICK_SEC`), then IN again; every run, no trigger. `Mechanisms.scheduleIntakeKick` runs it whatever the intake rules say; the feed wheel stands still during it under manual load control. INTAKE KICK lines log the current before and 0.5 s after (`GARDEN_KICK_CHECK_SEC`; the 00:46 jam of 2026-12-10 read about 1.2 A against about 0.8 A normal, from the garden to the first flower; the beam break never saw it). To be tested with a full load: it must not lose a pollen.

No squaring follows: the robot is square on both walls. The next leg (to the helper) starts from the same squared pose as before. The path check lists the two new legs (49 legs pass, 2026-12-08). The log line `AUTO GARDEN SLIDE` gives the poses.

### 2.4 Flower gather

1. Deploy the ramp on the way.
2. Drive to the **pre-position**, facing the flower, and wait for the ramp to settle.
3. Force the intake in.
4. **Ram:** drive at a target 12 in beyond the flower at power 0.6 for 0.6 s. **Solo and the Hat Trick, both flowers, since 2026-12-09 late (user; ran in Solo 2026-12-10 01:27 and 01:52), and Daryl, both flowers, since 2026-12-10 (`DuoAutos.D_FLOWER_APPROACH_DEG` 5; ran 02:19 to 02:41); Blaser's Gambit keeps the square approach:** the pre-position and the ram are turned 5 deg counterclockwise (`AutonSolo.FLOWER_APPROACH_DEG`; red the same turned 180 deg) with the path still straight in, perpendicular to the wall, so the right front corner meets the wall first and the push squares the robot; the ram's turn power is capped at 0.15 (`FLOWER_RAM_MAX_TURN`, `DriveToPose.withMaxTurn`) so the drive does not hold the angle against the wall. 0 deg: the square approach as before.
5. **Jostle** ([motion.md](motion.md)) until the robot is full: from 2026-12-07 by the one rule for full, confirmed for 1.0 s ([load.md](load.md) section 5.4; with pollen that is all four track sensors lit for 1.0 s; built, not run). Before that by the CS5 entry count (built 2026-11-17; before, by the slot count; with CS5 switched off, as it was from 2026-11-20 to 2026-12-03, the robot is never full), or the jostle's deadline in seconds since Start passes, or its one cycle is done.
6. **Back out** straight, 9 in, before any turn. Turning at the flower catches the ramp on the stand. The back-out pose is square to the wall also with the angled approach. Daryl's back-outs do not stop (section 2.1; built, not run).
7. Stow the ramp: either at once after the back-out, or during the following turn as soon as the robot has turned 45 deg from the flower heading.

| Flower | Pre-position | Flower pose | Facing |
|---|---|---|---|
| Audience wall | (38.0, 26.3); Daryl (38.0, 24.3) | (55.3, 26.3); Daryl (55.3, 24.3) | 0 deg (5 deg with the angled approach) |
| Blue Wall | the audience-wall poses rotated 90 deg counterclockwise: (-26.3, 38.0) | (-26.3, 55.3) | 90 deg (95 deg with the angled approach) |

The Blue Wall flower poses are a rotation of the tuned audience-wall numbers, not measured, and have a Dashboard nudge.

### 2.5 Waits and skips

- **Wait until** an absolute time since Start. A robot cannot see its partner, so coordination is by the clock. If the time has passed, the wait does nothing.
- **Unless late:** a block of steps runs only if it starts no later than a given time; otherwise it is skipped so that the park keeps its time.

### 2.6 Park

Full power to the park pose, then make sure the ramp is stowed. Poses and headings are in section 1. Daryl's park (2026-12-10; built, not run) has no time guard and passes its via point without stopping.

### 2.7 Route points

Poses are in section 1. **The heading asked for at a pass-through point** (blue frame):

| Point | Program | Heading |
|---|---|---|
| East helper | Solo, on the way to the audience launch spot | the heading of the launch spot that follows |
| East helper | Solo, on the way to the final gather | 180 deg |
| East helper | Daryl (not stopping, within 4.0 in, since 2026-12-10), Blaser's Gambit, *Cybugs*, *Primary* | 180 deg |
| West helper | *Primary* | 180 deg |
| West helper | *Cybugs*, *Garden Side*, on the way to the park | 90 deg, the park's |
| Park via point (-20, 44) | Daryl (not stopping, within 4.0 in, since 2026-12-10), Blaser's Gambit, Solo Hat Trick, *Boomerang*, *Triple Tip*, *Garden Side* | 30 deg, the park's |
| Nectar swoop start (44, 61) | Daryl | 180 deg, the swoop's |

### 2.8 Nectar swoop (Daryl, 2026-12-10; ran 02:19, 02:24 and 02:41 hub clock)

Picks up nectar lying on the floor without stopping. Two nectar are placed side by side along x at the loading zone's inner corner nearest the garden (blue x 23.9, y 59.1).

1. A pass-through leg to the swoop start (44, 61) at heading 180, the intake leading.
2. Along y 61 to the swoop end (10, 61; 14 until 2026-12-13, user: the leg ends within 3 in of its target, so it stopped at |x| 15-20) at heading 180 and power 0.65 (`DuoAutos.D2_SWOOP_POWER`; 0.5 in the first two runs, where the pickup worked), done the moment it is within 3 in and 10 deg, at most 2.5 s (`D2_SWOOP_MAX_SEC`). The intake is on; the ramp is stowed.
3. The next leg starts at once from the swoop end: in Daryl, the rear via point (-20, 44) at heading 180, passed at full power within 6 in (built, not run; the 02:41 run's straight leg to the rear spot rode the hive's foot bar).

The assumed load is set before the swoop ([mechanisms.md](mechanisms.md) section 3.1a), so the nectar read on the way in do not move the flywheel to the nectar speed. The line (y 61, x 44 to 14) was set as a guess and picked up both nectar in the runs; in the 02:41 run the swoop start leg took 1.04 s and the swoop 0.83 s.

## 3. What each piece costs, from the logs

`python tools/logs/auto_piece_times.py --since 2026-11-19` over the 31 auto runs from 2026-11-19 to 2026-12-01 (Solo, Boomerang, Daryl, Blaser's Gambit; some of them stopped early). Median seconds, with the shortest and longest. The legs ran at 0.6 power before 2026-11-19, 0.85 with 1.0 for the cross-field legs after, so use `--since` for the build you are planning for. A drive that ends by its cap shows the cap, not the travel time.

| Piece | n | Median | Range |
|---|---|---|---|
| Preload launch (wait for the flywheel + salvo) | 31 | 1.93 | 0.96 to 2.64 |
| Later salvo (wait + salvo) | 23 to 29 each | 0.94 to 0.98 | 0.87 to 1.47 |
| Aim | 21 to 31 each | 0.22 to 0.61 (the preload's is the longest, from the start) | 0.15 to 0.67 |
| Garden, start to the pickup end (one leg) | 24 | 1.35 | 1.29 to 1.41 |
| Square approach / square on the wall | 24 | 0.15 / 0.82 | 0.08 to 1.42 |
| Flower pre-position (audience / Blue Wall) | 26 / 28 | 1.56 / 2.04 | 1.06 to 2.21 |
| Flower ram (both) | 54 | 0.62 | 0.61 to 0.66 (fixed 0.6 s) |
| Flower jostle (audience / Blue Wall) | 25 / 27 | 1.39 / 1.38 | 0.95 to 2.53 |
| Flower back-out (audience / Blue Wall) | 25 / 28 | 0.87 / 0.71 | 0.67 to 1.53 |
| East helper, cross-field (Solo) | 24 | 2.60 | 2.47 to 2.94 |
| Launch spot leg 1 / 2 (Solo, after the helper / after a flower) | 24 / 23 | 0.90 / 0.95 | 0.70 to 1.67 |
| Third launch spot leg (Solo, 81 in from the Blue Wall flower) | 18 | 2.45 | 2.04 to 2.62 |
| Final helper (Solo) | 23 | 0.81 | 0.60 to 0.85 |
| Park, hive-side corner (Solo) | 20 | 1.73 | 1.03 to 3.03 |
| Park via point + park (from the rear side) | 7 + 3 | 1.11 + 1.24 | 1.07 to 1.49 |
| Rear launch spot leg (Boomerang, Daryl) | 7 | 1.34 | 1.29 to 2.39 |
| Wait until a time: Blaser's Gambit's preload (until 7.0 s) | 3 | 6.37 | 6.36 to 6.38 |
| Wait until a time: Daryl's last salvo (until 23.8 s) | 1 | 6.86 | |

The wait rows come from the `AUTO WAIT` lines, which `auto_piece_times.py` and `cycle_times.py` read since 2026-12-07 (before that the two tools read only `AUTO TIMING` lines and left every wait out: Daryl's step kinds added up to 19.9 s of its 27.0 s). Each wait is its own row, `wait: <label>` in the tool's output.

**Programs' finish times** (the last timed step's end): Solo 26.7 to 29.7 s; Boomerang 26.8 to 28.5 s; Daryl 27.0 s (its one finished run with the new finish; the 26.4 s of the run at 10:59 on 2026-11-21 was the old finish); Blaser's Gambit never finished its actions (the 15:46 run's last step ended at 30.0 s).

**Measured against the estimates of Daryl's finish** (the run of 2026-11-21 17:05, the only one that finished): the park via point 1.07 s and the park leg 1.22 s (2.29 s together, 3.2 s estimated), the last salvo 0.87 s (1.0 s estimated); the rule of [autos.md](autos.md) section 4 (28.0 s less their sum) would give 24.8 s against the 23.8 s in the code, which is unchanged.

**2026-12-10, not in the table above** (it ends at 2026-12-01). Daryl's 02:41 run (build 822aeb2): preload 2.58 s (with the speed wait), garden slide pre-position 0.96 s and slide 1.32 s, east helper 1.98 s, audience launch spot 0.71 s, aim 0.61 s (timed out), garden salvo 1.34 s, flower pre-position 1.17 s, ram 0.63 s, jostle 1.39 s, back-out 0.81 s, launch spot 0.95 s, ramp stow wait 0.39 s, aim 0.16 s, partial salvo 1.08 s, swoop start 1.04 s, swoop 0.83 s, rear launch spot 2.39 s, aim 0.21 s, mixed salvo 2.89 s, wall flower pre-position 1.53 s, ram 0.61 s, jostle 1.41 s, back-out 0.70 s, rear launch spot 1.46 s, aim 0.23 s; cut off at 29.94 s as the last salvo started. Solo's four runs of that day finished their actions in 28.03 to 29.16 s.

## 4. Lessons, by piece

**Drive legs**
- A tight tolerance ran legs to their time caps because the drive stalls short of its target. Launch spots and pass-through points stay loose; the aim step after the leg does the fine work.
- The autos' legs run without the static friction term ([autos.md](autos.md) section 9; the Drive Acceptance of 2026-11-19 passed with the term on, with thin margins on strafe and turns; see [motion.md](motion.md)), so every program depends on loose tolerances, time caps and, at a wall, physical squaring.
- A pose is 2 to 3 in off after a drive: choose a launch spot whose neighbours in the grid are good, not a spot at the edge of a good zone.

**Launch**
- In every Novi Qualifier run the preload salvo waited about 0.8 s for the flywheel to reach its band: plan about 2 s for the preload (section 3).
- The aim trims of the autos are 0 on the grid. The -2.5 deg trims of the deleted Cybugs and Primary were the net of two older allowances (a -8.0 deg trim and the far-cell extra); they are the symptom of the odometry drift of [robot_design/chassis.md](../robot_design/chassis.md) and are not to be reused.
- A wait before a salvo (`wait until`) is the way to coordinate with a partner: the deleted Flower Side 9.0 s (the partner's preload and the tip), Blaser's Gambit 7.0 s, Daryl's last salvo 23.8 s until 2026-12-10.
- **From Daryl's runs of 2026-12-10:** a preload released at the bottom edge of the flywheel's band while it was still spinning up (1352 of 1396 ticks/s) missed with 2 of 4: wait for the speed. An aim that arrives 0.4 deg off can be rocked across a 1.0 deg window by the breakaway nudges until it times out (0.6 s): accept an aim that arrives aligned. A pusher check after a salvo can still be sweeping when the next gather's elements come in and leave the arm mid-track. Nectar read on the way in move the flywheel to the nectar speed unless the load is declared first (about 0.7 s lost). The ramp does not block a shot: do not wait for it to stow.

**Garden**
- Approach at 105 deg so the pollen along the wall are caught and not plowed ahead (the angled pickup). The garden slide (section 2.3) replaced it in Solo and Daryl: the first jab along the wall gets the pollen, the six slides of 2026-12-08 reached the corner 0.94 to 1.04 s in.
- The squaring is worth about 0.8 s and is limited to that in the one-leg form. A garden that came up short once (Boomerang's first Novi match: two held, the squaring ended 1.8 in from the wall).

**Flower gather**
- Back out straight 9 in before any turn: a turn at the flower catches the ramp on the stand.
- The ram is a fixed 0.6 s drive, so `DRIVE TIMED OUT` on a ram is normal and is not a failure.
- The jostle ends by a deadline since Start, so a late robot gives up the jostle and not the park.
- Blue Wall flower poses are a rotation of the audience numbers and have been fine in 28 runs.
- The audience flower line that suits one auto need not suit another: Solo picks up on y 26.3, Daryl turned to +13 deg on contact there and uses y 24.3.

**Park**
- The park is the first thing to lose time: Solo was cut off by the 30 s in three of its six Novi matches. The park is tried even when little time is left, and the salvos come before it ([autos.md](autos.md) Blaser's Gambit). Until 2026-12-10 Daryl's last salvo was timed from 30 s less a 2 s buffer and an estimated park and salvo (3.2 s and 1.0 s; measured later: 2.29 s and 0.87 s, section 3); Daryl's park now has no guard and is tried last.
- A park from the rear side goes through (-20, 44) and ends at heading 30 deg, about 2.3 s measured (1.1 + 1.2 s); from the audience side it is 1.7 s at 90 deg.

**Collisions with a partner**
- A robot cannot see its partner; Daryl lost its park to a collision with the partner in a Hartland match (Q10). Nothing in the programs was changed for it. Where two autos share a lane, coordinate by the clock (section 2.5).

## 5. Parameters

| Name | Value |
|---|---|
| Rear-wall start y / audience-wall start y | 16.0 / 7.5 in (`AutonSolo.START_Y_IN` and `DuoAutos.G_START_Y_IN` / `B_START_Y_IN`) |
| Garden: pre-position / end / heading | (-59.8, 46.0) / (-59.8, 58.5) / 105 deg |
| Garden pickup power limit (the two-leg form) | 0.35 |
| Garden in one leg: slow zone / power / squaring limit | 12.5 in / 0.5 / 0.8 s |
| Square gap from the wall | 3.0 in |
| Flower ram: power / beyond the flower / time | 0.6 / 12 in / 0.6 s |
| Flower back-out | 9 in |
| Ramp stows after turning | 45 deg |
| Jostle time limit: Solo / duo programs | 9 s / 12 s |
| Garden slide (Solo, Daryl; `AutonSolo.GARDEN_SLIDE_*`): pre-position y / gap from the side-flush x / tolerance | 35.0 / 0.5 in / 2.5 in, 5 deg |
| Garden slide: power / into the wall / past the front-flush y / time limit / hold | 0.5 / 3.0 in / 2.0 in / 1.3 s / 0 s |
| Garden jam kick (`AutonSolo.GARDEN_KICK_*`): after the slide / length / intake power / current read after | 0.5 s / 0.10 s / -1.0 / 0.5 s |
| Angled flower approach (Solo, Hat Trick: `AutonSolo.FLOWER_APPROACH_DEG`; Daryl: `DuoAutos.D_FLOWER_APPROACH_DEG`) / ram turn cap (`FLOWER_RAM_MAX_TURN`) | 5 deg counterclockwise / 0.15 |
| Park: power / tolerance / time cap | 1.0 / 2.5 in, 5 deg / 3.0 s |
| Solo: jostle deadline / final jostle deadline with the third salvo / without it | 23.0 s / 24.0 s / 26.5 s |
| Solo: garden, flower and third-salvo aim trims | 0 / 0 / 0 deg (with the grid's aim since 2026-11-19; -2.5 deg with the formula aim before) |
| Daryl (2026-12-10, `DuoAutos`): switches `D_GARDEN_SLIDE` / `D_GARDEN_KICK` / `D_TELEOP_LOAD_CONTROL` / `DARYL_LAUNCH_MAPS_1D` | true / true / true / false |
| Daryl: preload speed wait (`D_PRELOAD_SPEED_WITHIN`) | within 15 ticks/s below the setpoint |
| Daryl: audience flower line (`D2_FLOWER_Y`) | y 24.3 |
| Daryl: flower jostle deadline / wall jostle deadline (`D2_FLOWER_JOSTLE_DEADLINE_SEC`, `D2_WALL_JOSTLE_DEADLINE_SEC`) | 16.0 s / 99 s (none) |
| Daryl: partial salvo count / assumed load / sensor check (`D2_PARTIAL_COUNT`, `D2_ASSUMED_LOAD`, `D2_CHECK_LOAD`) | 2 / PPNN / true |
| Daryl: swoop y / start x / end x / power / time limit (`D2_SWOOP_*`) | 61.0 / 44.0 / 14.0 / 0.65 / 2.5 s |
| Daryl: long leg power, swoop end through the rear via point to the rear spot (`D2_LONG_LEG_POWER`) | 1.0 |
| Daryl: late ready move, aim time / move time / buffer (`D2_READY_AIM_SEC`, `D2_READY_MOVE_SEC`, `D2_READY_BUFFER_SEC`) | 0.2 s / 0.5 s / 0.2 s |
| Daryl: pollen ready angle for the garden and wall flower salvos (`D2_POLLEN_READY_DEG`) | 110 deg past the HOLD |
| Daryl: launch step release margin (`D2_RELEASE_MARGIN_DEG`) | 15 deg past the last element's predicted exit |
| Daryl: back-out pass tolerance / helper and via point pass tolerance (`D2_BACKOUT_PASS_TOL_IN`, `D2_PASS_TOL_IN`) | 2.5 in / 4.0 in |
| Daryl: aim window / accept on arrival (`D2_AIM_ALIGNED_DEG`, `D2_AIM_ACCEPT_ON_ARRIVAL`) | 1.3 deg / true |
| Daryl: pusher check after a salvo (`D2_PUSHER_CHECK`) | false (the encoder re-home instead) |
| Daryl: flywheel started before the CONFIG lines (`D2_SPIN_BEFORE_CONFIG`) | true |
| Daryl: settle time at the two flower pre-positions (`D2_PRE_SETTLE_SEC`) | 0 s |
| Daryl: partial salvo release margin (`D2_PARTIAL_RELEASE_MARGIN_DEG`) | 8 deg past the second pollen's predicted exit |
| Daryl: garden slide ends when still: after / below / for (`D2_SLIDE_MIN_SEC`, `D2_SLIDE_STILL_IN_PER_S`, `D2_SLIDE_STILL_LOOPS`) | 0.6 s / 3 in/s / 2 loops (else the slide's 1.3 s) |
| Daryl: rear via point (-20, 44) between the swoop and the rear spot: on / pass tolerance / heading (`D2_REAR_VIA`, `D2_REAR_VIA_TOL_IN`, `D2_REAR_VIA_HEADING_DEG`) | true / 6.0 in / 180 deg |
| Daryl, unused since 2026-12-10 (the fields stay): wall jostle deadline `D_WALL_JOSTLE_DEADLINE_SEC` / last salvo not before `D_LAST_SALVO_NOT_BEFORE_SEC` | 19.0 s / 23.8 s |
| Solo Hat Trick (2026-12-08): seam pre-position / tolerance | (0, 44), 90 deg / 2.5 in, 5 deg (`HT_SEAM_*`) |
| Solo Hat Trick: seam pickup power / past the front-flush pose / time / hold at the wall | 0.5 / 2 in / 1.0 s / until full, at most 0.5 s |
| Solo Hat Trick: quick garden push limit / wall jostle deadline / rear spot / park via / park heading | 0.5 s / 25.5 s / (-48, 36) / (-20, 44) / 30 deg |
| Blaser's Gambit: first launch not before / audience jostle deadline / wall jostle deadline | 7.0 s / 16.0 s / 24.0 s |
| Blaser's Gambit: long-leg power / squaring limit | 1.0 / 0.8 s |
| Daryl: audience launch spot (`D_LAUNCH_X`, `D_LAUNCH_Y`) | (56, 36) |
| Daryl: rear launch spot / park via point / park heading (from 2026-11-21) | (-55.6, 26.2) / (-20, 44) / 30 deg |
| Daryl: every aim trim | 0 deg (the grid's aim since 2026-11-20) |
| Coordinator values behind Daryl's pieces (`Mechanisms`): partial salvo band wait / move limit; next-launch speed wait limit | 1.5 s / 2.0 s (`PARTIAL_BAND_WAIT_SEC`, `PARTIAL_MOVE_MAX_SEC`); 2.0 s (`NEXT_LAUNCH_WITHIN_MAX_SEC`); early ready moves accept the arm from 30 deg short of the HOLD to 15 deg past it (`EARLY_READY_SHORT_TOL_DEG`, `EARLY_READY_HOLD_TOL_DEG`) |
| *Cybugs* and *Primary*: audience-cell trims | -2.5 deg (deleted 2026-12-07; value in the tag) |
| *Cybugs*: wait before the last salvo / rear trim | 1.0 s / 0 deg (deleted 2026-12-07; value in the tag) |
| *Garden Side*: second launch not before / last launch not before / jostle deadline | 19.3 s / 24.8 s / 20.0 s (deleted 2026-12-07; value in the tag) |
| *Flower Side*: first launch not before / jostle deadline | 9.0 s / 18.0 s (deleted 2026-12-07; value in the tag) |
| *Primary*: wall jostle / audience jostle deadlines | 12.0 s / 21.0 s (deleted 2026-12-07; value in the tag) |
| *Primary*: garden latest start / audience flower latest start | 18.0 s / never skipped (deleted 2026-12-07; value in the tag) |

**Solo's switches** (`AutonSolo`, Dashboard values; defaults read from the code on 2026-12-10):

| Switch | Default | What it does |
|---|---|---|
| `FINAL_FLOWER_ENABLED` | true | the final gather of the Blue Wall flower and the hive-side park; false: the plain park at (51.1, 54.0, 180 deg) |
| `THIRD_SALVO_ENABLED` | true | the third salvo from (56, 36) before the park; false: the park straight after the final gather and the jostle deadline 26.5 s |
| `PRELOAD_GRID_SPEED` | true | the preload takes the grid's flywheel speed from Start (the aim stays the formula's) |
| `GARDEN_SLIDE` | true | (2026-12-08) the garden slide of section 2.3 in place of the pickup and the squaring; the Hat Trick's hook turns it off. While it is on, `GARDEN_ONE_LEG`, `GARDEN_SQUARING` and `GARDEN_DEEPER_PUSH` below do nothing in Solo |
| `GARDEN_KICK` | true | (2026-12-10) the jam kick after the slide; only with the slide |
| `TELEOP_LOAD_CONTROL` | true | (2026-12-10, user; ran 2026-12-10 01:27 and 01:52 hub clock) the pusher and the feed wheel as the competition TeleOp: `Mechanisms.setManualLoadControl` (the feed wheel forward whenever the intake runs IN, never stopped for a full track) and no launch-ready requests (the arm at HOLD until each salvo, which starts from HOLD: about 0.25 s longer per salvo, about 1 s over four); pusher checks unchanged; Solo and the Hat Trick (Daryl has its own, `DuoAutos.D_TELEOP_LOAD_CONTROL`, true). False: launch-ready before each salvo and the count-driven wheel |
| `LAUNCH_MAPS_1D` | **false** since 2026-12-09 late (user; ran 2026-12-10 00:46 to 01:52 hub clock: the retuned 2-D grid; spot-audit puts every Solo launch spot in a GOOD zone, 0.2 to 10 in from a measured spot; Daryl too, `DuoAutos.DARYL_LAUNCH_MAPS_1D`; Blaser's Gambit stays on `DuoAutos.LAUNCH_MAPS_1D` true). With true: (2026-12-08) the launch spots' headings, the aim step and the flywheel speed come from the two 1-D launch maps ([aiming.md](aiming.md) section 4.6) instead of the 2-D grid's spots; at (56, 36) for the audience cell 1392 ticks/s, the preload 1394 (the grid of 2026-12-10 gives 1387 and 1396) |
| `GARDEN_ONE_LEG` | true | (without the slide: the Hat Trick) the garden in one leg; false: pre-position and slow pickup as two legs |
| `GARDEN_SQUARING` | true | the squaring after the garden, limited to `GARDEN_SQUARING_MAX_SEC` 0.8 s |
| `GARDEN_DEEPER_PUSH` | false | a further push into the garden corner after the pickup leg |
| `FLOWER_JOSTLE_ENABLED` | true | the jostle at both flowers; false: a pause of `FLOWER_PAUSE_SEC` 1.5 s at the flower (the test of 2026-11-19) |
| `RAMP_DEPLOY_DURING_LAUNCH` | false | deploy the ramp during the garden salvo instead of right after it |
| `FLOWER_TURN_WHILE_BACKING` | false | turn to the launch spot while backing out of the audience flower; false: back out straight first (a turn at the flower caught the ramp on the stand, 2026-11-03) |
| `PARK_VIA_POINT` | false | a point level with the launch spot before the plain park (only with `FINAL_FLOWER_ENABLED` false) |

The Solo Hat Trick (`AutonSoloHatTrick`) is Solo with two hooks on: `hatTrickFinish()` (the finish after the audience flower's salvo) and `quickGarden()` (the push into the garden corner, to (-61.7, 59.7) at 0.4 power for at most `HT_GARDEN_PUSH_SEC`, instead of the squaring). Its numbers are the `HT_` values in `AutonSolo`.

The -2.5 deg trims, left only in the Cybugs and Primary (deleted 2026-12-07; `D_GARDEN_TRIM_DEG` and `D_WALL_TRIM_DEG` in `DuoAutos` still hold -2.5 and nothing reads them), are the net of two older allowances at the far cell from (50, 26.3): a -8.0 deg trim, added because launches kept landing left, and the far-cell extra, which turned the robot about 5.5 deg the other way at that spot. Both are symptoms of the odometry drift described in [robot_design/chassis.md](../robot_design/chassis.md). The aim is the same as before at the spot itself (checked with the robot's own aiming code: 0.01 deg), and up to about half a degree different when a leg ends 2.5 in nearer to or further from the cell, because the extra's angle depended on the distance. Built 2026-11-17. The -2.5 deg trims have not run since 2026-11-07, and the other autos aim their far-cell launches on the grid with trim 0 since 2026-11-19.

## 6. Retired programs

Cybugs and Primary were complete code, `@Disabled`, and were **deleted on 2026-12-07** (the user), with the other four programs of this section (6.3 to 6.6). The code is at the git tag `autos-before-delete-2026-12-07` (commit `aeb91f4`): `git show autos-before-delete-2026-12-07:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/AutonCybugs.java`. This section is what they knew. The `DuoAutos` values only they used (`P_AUD_LAUNCH`, `P_REAR_LAUNCH`, the Primary's trims, jostle deadlines and latest starts, and `C_*`) went with them; the P_ names the shown duo autos share (the leg powers and the east helper) stay, and `DuoKit` is unchanged.

### 6.1 Cybugs (`AutonCybugs.java`, deleted 2026-12-07)

The user's design of 2026-11-07, built from Daryl; rear-wall start (-63.4, 16, 0 deg). Daryl without the last flower, ending with the intake outward so nothing more is picked up.

1. Preload into the rear cell.
2. Garden as the Solo auto, in four steps: pre-position (-59.8, 46.0, 105 deg), slow pickup to (-59.8, 58.5) at 0.35 power, square approach, square on the wall.
3. East helper (36, 40), then the audience launch spot (50, 26.3); launch the garden pollen into the audience cell (trim -2.5 deg).
4. East helper again, then the Blue Wall flower (ram, one-cycle jostle, deadline 19 s, back out), ramp stowed.
5. Rear launch spot at the start wall (-61.5, 15.25); wait for the ramp; **wait 1.0 s** with the flywheel spinning; launch the flower pollen into the rear cell (trim 0).
6. **Intake OUT** (`setManualOuttake`) for the rest of the program.
7. West helper, then park (26, 53.1, 90 deg).

**Ran:** 7 times on 2026-11-07, all `RUN ENDED (normal)`, 3 salvos each, the last timed step ending 24.1 to 25.9 s; 1 drive timed out in each run (the wall flower's ram, by design).

Steps of the 18:33 run (24.8 s):

| Step | Seconds |
|---|---|
| preload aim + launch | 0.61 + 1.84 |
| garden pre-position / pickup / square approach / squaring | 1.10 / 0.73 / 0.15 / 1.37 |
| east helper / audience launch spot | 1.98 / 0.97 |
| aim + garden salvo | 0.61 + 1.41 |
| east helper / wall flower pre-position | 0.77 / 1.94 |
| ram / jostle / back-out | 0.62 / 2.46 / 0.69 |
| rear launch spot / wait / aim + flower salvo | 1.53 / 1.00 / 0.61 + 1.38 |
| park helper / park | 1.22 / 1.70 |

**Why retired:** Daryl replaced it, with the garden salvo from the grid spot (56, 36) and the Blue Wall flower's pollen launched from the Triple Tip's spot; the program ends about 5 s early, and its audience launch spot (50, 26.3) is a no-shot spot in the grid (section 1).

**What it knew:**
- Intake OUT after the last salvo was added because "nectar kept getting picked up" on the way to the park (the user, 2026-11-07). The manual outtake counts as busy, so the automatic pusher check after the last salvo is skipped; the TeleOp's start-up check covers it.
- It waits 1.0 s before the last salvo so the flywheel can stay spinning at the start-wall spot.
- The garden gathered in four steps in 3.4 s including the squaring; the one-leg form is 1.35 s + 0.82 s.

### 6.2 Duo Primary (`AutonDuoPrimary.java`, deleted 2026-12-07)

The user's design of 2026-11-06, the longest program; it does not fit in 30 s with every step.

1. Preload into the rear cell.
2. Blue Wall flower, deadline 12 s.
3. East helper, audience launch spot (50, 26.3), salvo into the audience cell (trim -2.5 deg).
4. Audience-wall flower, deadline 21 s; skipped if it would start after `P_AUD_FLOWER_LATEST_START_SEC` (never skipped).
5. East and west helpers to the rear launch spot (-50, 26.3); launch into the rear cell.
6. Garden pickup and a second launch from the rear spot, **skipped if it would start after 18 s**.
7. West helper, park (26, 53.1).

**Ran:** twice, on 2026-11-06. The 01:48 run stopped after 1 salvo, its last timed step at 25.65 s. The 01:57 run launched 4 salvos with its last timed step at 29.01 s, the park cut off by the 30 s; its garden salvo was at 26.89 s, which is why the 18 s skip was added. Two drives timed out in each run (the two rams, by design).

Steps of the 01:57 run (garden included, 29.97 s):

| Step | Seconds |
|---|---|
| preload launch | 2.60 |
| wall flower pre-position / jostle | 1.73 / 2.40 |
| east helper / audience launch spot | 1.45 / 0.98 |
| audience flower jostle | 2.39 |
| rear launch spot | 0.97 |
| garden gather and squaring | about 3.4 |
| return to the rear spot | 1.51 |
| park helper | 0.89 |

**Why retired:** it does not fit the 30 s: with every step the park is lost. Solo, Daryl and Triple Tip took its pieces and chose among them.

**What it knew:**
- Two flowers and the garden are more than 30 s of work for one robot; the ordering "flower, launch, flower, launch, garden" costs about 4 salvos and no park.
- The audience-wall flower between two audience-cell salvos costs 2.39 s of jostle and 1.45 + 0.98 s of legs.
- Its rear launch spot (-50, 26.3) is measured and good in the grid (1391, +6.0), but the Triple Tip's (-55.6, 26.2) is nearer the wall and shorter from the Blue Wall flower.

### 6.3 Duo Garden Side (`AutonDuoGardenSide.java`, deleted 2026-12-07)

One half of the matched pair with the Flower Side (the partner tips the hive from the audience wall); rear-wall start, every salvo into the rear cell. The user's design of 2026-11-05, rebuilt on 2026-11-21 with the learnings of the other autos (built, not run in that form).

**Garden Side** (rear wall):

1. Start at the rear wall, (-63.4, 16, 0 deg). From Start the flywheel takes the 2-D launch grid's speed and the pusher goes to the launch-ready position; launch the preload at the rear cell from the start pose with the formula aim.
2. Blue Wall flower gather (pre-position (-26.3, 38), ram, one jostle cycle, back out to (-26.3, 46.3)); jostle deadline 20 s.
3. To the rear launch spot (-55.6, 26.2), the Triple Tip's, the ramp stowing and the pusher going to launch-ready; aim at once with the grid's aim and rest aimed; **wait until 19.3 s**, then launch the flower pollen.
4. Garden as the Solo auto gathers it (one leg to (-59.8, 58.5, 105 deg), the last 12.5 in at 0.5 power, then the squaring for at most 0.8 s); back to the rear launch spot; aim at once; **not before 24.8 s**, launch the garden pollen.
5. Through the via point (-20, 44), park at (22, 55.1) at heading 30 deg.

Changed 2026-11-21 to follow the other autos (the user; built, not run; this program has run once, on 2026-11-05, before these changes). **The last two salvos are as late as the park allows with a 1 s buffer:** the last at 24.8 s = 30 - 1.0 buffer - 3.2 park - 1.0 salvo, the one before it at 19.3 s = 24.8 - 5.5 (its own salvo 1.0, the garden leg 1.6, the squaring 1.0, the leg back 1.5, the aim 0.4). Every piece is an estimate; after the first run the last is set to 29.0 s less the measured park and salvo, and the second from the measured time between them. A robot that reaches the spot later than its time launches at once. Estimated times: preload done 2.4 s, the flower backed out 6.9 s, at the launch spot and aimed about 8.8 s, a wait of about 10.5 s, the flower salvo 19.3 to 20.3 s, the garden salvo 24.8 to 25.8 s, parked about 29.0 s. Before: the 90 deg pusher lock for the preload only, both later salvos from (-61.5, 15.25) at the start wall with the formula aim, the three-step garden with the full squaring, legs at 0.6 power, one wait until 25 s before the flower salvo (which could not fit the 30 s), and the park at (26, 53.1) through the west helper.

**Ran:** once, on 2026-11-05 (the version before the 2026-11-21 changes): it launched the preload (2.64 s, waiting about 1.2 s for the flywheel), the Blue Wall flower (the jostle took the whole 12 s limit, 6.4 to 18.4 s) and the flower salvo ending at 26.6 s, then began the garden and was cut off by the 30 s at the square approach. 3 drives timed out. Steps of that run: preload aim 0.16, preload launch 2.64, wall flower pre-position 2.98, ram 0.61, jostle 12.01, back-out 1.52, launch spot 1.75, aim 0.17, flower salvo 1.43, garden pre-position 1.32, garden pickup 0.88, square approach 0.33.

**Why retired:** it never ran in its rebuilt form and its job (a launcher for the partner's tip from the rear wall) is covered by Daryl and Blaser's Gambit, which share its rear launch spot (-55.6, 26.2), the one-leg garden and the park path through (-20, 44).

**What it knew:**
- The last two salvos are timed as late as the park allows: the last at 24.8 s = 30 - 1.0 buffer - 3.2 park - 1.0 salvo, the one before it at 19.3 s = 24.8 - 5.5 (its own salvo 1.0, the garden leg 1.6, the squaring 1.0, the leg back 1.5, the aim 0.4). Every piece was an estimate; the plan was to set the last to 29.0 s less the measured park and salvo after the first run.
- A jostle that runs to its deadline (12 s here) uses most of the auto: set the deadline, not the one-cycle jostle, from the time budget.
- Estimated timeline: preload done 2.4 s, the flower backed out 6.9 s, at the rear launch spot and aimed about 8.8 s, a wait of about 10.5 s, the flower salvo 19.3 to 20.3 s, the garden salvo 24.8 to 25.8 s, parked about 29.0 s.
- The earlier form (the 2026-11-05 run) used the 90 deg pusher lock for the preload, both later salvos from (-61.5, 15.25) at the start wall with the formula aim, the three-step garden with the full squaring, legs at 0.6 power, one wait until 25 s before the flower salvo (which could not fit the 30 s), and the park at (26, 53.1) through the west helper.
- The Dashboard values were `G_*` in `DuoAutos`; they went with the program (jostle deadline 20.0 s, trims 0).

### 6.4 Duo Flower Side (`AutonDuoFlowerSide.java`, deleted 2026-12-07)

The other half of the pair with the Garden Side: audience-wall start, every salvo into the audience cell. Built 2026-11-06, rebuilt 2026-11-21 with the learnings of Solo, Daryl and Triple Tip (built, **never run on the robot**).

**Flower Side** (audience wall, start (63.4, 7.5, 180 deg)):

1. From Start the flywheel takes the 2-D launch grid's speed and the pusher goes to the launch-ready position, where it stays through the wait.
2. Aim at the audience cell at once, from the start pose with the formula aim, and rest aimed. **Wait until 9.0 s** (the user, 2026-11-21; it was 7.2 s: the partner's preload salvo, the tip, a margin), then launch the preload at once. The aim is not repeated after the wait.
3. Audience-wall flower gather (pre-position (38, 26.3), ram, one jostle cycle, back out to (46.3, 26.3)); jostle deadline 18 s.
4. To the Solo launch spot, blue (56, 36), the ramp stowing during the turn and the pusher going to the launch-ready position; launch the flower pollen with the grid's speed and aim.
5. Park in the audience-side corner, (40, 55.1, 90 deg), straight from the launch spot.

Changed 2026-11-21 to follow Solo, Daryl and Triple Tip (built, not run; this program has never run on the robot). Before: the 90 deg pusher lock for the preload only, the flower salvo from (61.5, 7.5) at the start wall with the formula aim, legs at 0.6 power, the park at (40, 53.1) through the point (46, 32). The grid at the start pose is an estimate (4.0 in outside the measured spots: speed 1375); at (56, 36) it was measured on the table of 2026-11-21 (speed 1371, aim residual +3.9 deg; 1415 and +3.9 deg on the table of 2026-12-07, which flags that corner seeded or estimated).

**The first leg and the center line (accepted, the user, 2026-11-21: do not worry about clearance).** The start is at y 7.5 (the side of the robot 0.65 in from the field's center line) and the leg to the flower turns the robot 180 deg. With the turn spread evenly over the leg the footprint keeps 0.5 in on our side; if the robot turns before it has moved, a corner swings up to 2.7 in over the line.

**Ran:** never. **Why retired:** never run, and the user chose to keep the program list to the autos in use; Blaser's Gambit has the same start, the same audience-flower gather and the same launch spot (56, 36).

**What it knew:**
- The preload from the audience-wall start waits for the partner's tip (9.0 s; 7.2 s before, 7.0 s in Blaser's Gambit). The robot aims at once and rests aimed through the wait, with the flywheel spinning and the pusher at launch-ready, so the salvo starts the moment the time passes.
- The start pose y 7.5 is on no tile seam; the team lines the robot up on the tile marks (open, [autos.md](autos.md) section 9). The grid at the start pose is an estimate (4.0 in outside the measured spots: speed 1375).
- The first leg turns the robot 180 deg at the audience wall with the side of the robot 0.65 in from the field's center line: spread evenly over the leg the footprint keeps 0.5 in on our side; if the robot turns before it has moved a corner swings up to 2.7 in over the line (accepted by the user, 2026-11-21: do not worry about clearance).
- The park straight from (56, 36) to (40, 55.1, 90 deg) needs no via point; before, it went through (46, 32) to (40, 53.1).
- The Dashboard values were `F_*` in `DuoAutos` (first launch not before 9.0 s, jostle deadline 18.0 s, trims 0); they went with the program.

### 6.5 Boomerang (`AutonBoomerang.java`, deleted 2026-12-07)

The one retired program that ran in matches. The user's design of 2026-11-21: Solo, but the last salvo into the other hive cell, then park. A three-line subclass of `AutonSolo` (the hook `lastSalvoIntoFirstCell()`); the branch it switched on in `AutonSolo` (the rear launch spot, the launch into the first cell, the park through the via point) and its own launch spot constants were removed with it. The Triple Tip's rear finish, which shared the rear launch spot and the park path, was deleted the same day (section 6.6).

**Auton - Boomerang** (2026-11-21, the user: Solo, but the last salvo into the other hive cell, then park; ran in five playoff matches at the Novi Qualifier) is the Solo program up to and including the Blue Wall flower's back-out at (-26.3, 46.3) (`AutonBoomerang extends AutonSolo`, the hook `lastSalvoIntoFirstCell()`; every number is the Solo's). Then, where the Solo drives 81 in back to (56, 36) for a third salvo into the audience cell:

**Boomerang's launch spot from 2026-11-21 (the user: closer to the wall):** blue (-57.6, 26.2) / red (57.6, -26.2) (`AutonSolo.BOOMERANG_LAUNCH_X / Y`), 2 in nearer the rear wall than the Triple Tip's (-55.6, 26.2), which is unchanged. Inside the grid's measured zone (table of 2026-11-21): speed 1402 ticks/s, aim residual +11.1 deg, heading -9.4 deg (blue), 38.5 in from the cell, the robot's back corner 4.8 in from the wall. The user first asked for 4 in; (-59.6, 26.2) is outside the measured zone and leaves 2.8 in to the wall, under the launch leg's 3 in tolerance, so 2 in was chosen. Built, not run on the robot.

1. Set the target to the **rear** cell (the one the preload went into). Straight to the Boomerang's launch spot, blue (-57.6, 26.2) (37 in away; in its matches at the Novi Qualifier it was the Triple Tip's (-55.6, 26.2), 35 in away), the ramp stowing and the pusher going to launch-ready.
2. Launch the Blue Wall flower's pollen at the rear cell with the grid's speed and aim (trim `REAR_AIM_TRIM_DEG`, 0).
3. Park at (22, 55.1) through the via point (-20, 44) at heading 30 deg, as the Triple Tip and the Daryl do.

It applies only while `THIRD_SALVO_ENABLED` is true. Controller simulation (not a robot run): the last salvo starts at about 23.8 s and the park ends at about 27.3 s, against 25.1 s and 27.8 s for the Solo (the leg to the launch spot takes 1.4 s instead of 2.7 s, the park from the rear side 2.5 s instead of 1.8 s).

**Ran:** six times on 2026-11-21 at the Novi Qualifier (the first, a practice run at 16:46, stopped at 13.6 s; five playoff matches after it). The five matches finished and parked every time, the last timed step ending 26.8 to 28.5 s. **All six used the Triple Tip's spot (-55.6, 26.2)**: the moved spot (-57.6, 26.2) was set that evening and never ran.

Steps of the last two matches (the 18:13 red run, 28.5 s, and the 19:33 blue run, 26.8 s), from the Blue Wall flower's jostle on:

| Step | 18:13 | 19:33 |
|---|---|---|
| wall flower jostle | 1.38 | 1.37 |
| back-out | 0.69 | 0.69 |
| rear launch spot (35 in) | 1.39 | 1.29 |
| aim + salvo into the first cell | 0.17 + 0.94 | 0.20 + 0.93 |
| park via point | 1.12 | 1.11 |
| park | 1.19 | 1.17 |

**Why retired:** the user chose to retire it with the other programs not in the lineup. What it proved stays in Daryl and the Triple Tip, which share its rear spot and park path.

**What it knew:**
- The last salvo from the rear launch spot instead of the Solo's third salvo across the field saves about 1.1 s on the leg (1.34 s against 2.45 s) and costs about 0.6 s on the park from the rear side (1.11 + 1.19 = 2.3 s against 1.73 s): net, the salvo starts about 1.1 s sooner and the park ends about 0.5 s sooner than Solo's, and it finished all five matches against Solo's three of six.
- The rear spot (-55.6, 26.2) is 35 in from the back-out, 36.7 in from the cell, in the grid's measured zone (1403 ticks/s, +5.4 deg on the 2026-12-07 table); the robot's back corner is 5 to 6 in from the wall there. The user asked for 4 in nearer the wall; (-59.6, 26.2) is outside the measured zone and leaves 2.8 in to the wall, under the launch leg's 3 in tolerance, so (-57.6, 26.2) was chosen (back corner 4.8 in from the wall, 1407 ticks/s, +5.3 deg). Not run.
- In its first match (M7) the garden gather came up short (two held, the squaring ended 1.8 in from the wall) and the second cell was not tipped in the auto.
- It works only with `THIRD_SALVO_ENABLED`; without that salvo there is no last salvo to move.

### 6.6 Triple Tip (`AutonTripleTip.java`, deleted 2026-12-07)

The user's design of 2026-11-20; **never run on the robot**. A two-line subclass of `AutonSolo` (the hook `rearFinish()`); the branch it switched on in `AutonSolo` (the west helper, the rear launch spot, the two salvos into the first cell, the park through the via point) and its settings (`REAR_LAUNCH_X / Y`, `REAR_AIM_TRIM_DEG`, `WEST_HELPER_X / Y`, `REAR_WALL_JOSTLE_DEADLINE_SEC`, `REAR_PARK_VIA_X / Y`, `REAR_PARK_HEADING_DEG`) were removed with it. Rear-wall start (-63.4, 16, 0 deg); the partner launches with our garden salvo.

1. Solo up to and including the first flower gather: the preload into the first (rear) cell (tip 1), the garden, the garden salvo into the second (audience) cell from (56, 36), the audience-wall flower.
2. The partner waits and launches with our garden salvo, so the second cell tips (tip 2) and the first cell faces up again.
3. Around the **outside** of the hive on our own half (east helper, then west helper (-36, 40); never under the hive, whose lane is the field's center line) to the rear launch spot (-55.6, 26.2); launch the flower pollen into the first cell.
4. The Blue Wall flower (27 in away), jostle deadline 23.5 s; back to the same rear launch spot; launch (8 pollen: tip 3).
5. Park at (22, 55.1) through the via point (-20, 44) at heading 30 deg.

**Why retired:** never run; the user chose to retire it with the others. Its rear spot and park path ran in Daryl and (until its deletion) Boomerang, and Daryl and Blaser's Gambit still use them.

**What it knew:**
- The rear launch spot began at (-50, 24), 30.6 in from the cell, 22 deg off its axis; the user moved it to **(-55.6, 26.2)** on 2026-11-20 ("too close to the cell, back away 6 in"): 6 in farther along the line from the cell through the old spot, the same 22 deg off the axis, 36.7 in from the cell, in the grid's good zone, the robot's back corner 5 to 6 in from the rear wall. Every other rear-spot auto took this spot and it is the audit's MEASURED spot (1403 ticks/s, +5.4 deg on the 2026-12-07 table).
- The park goes through (-20, 44) because a straight run from the rear launch spot to the park passes within an inch of the hive's foot bar; through the via point the footprint keeps 4.4 in at any heading. The heading 30 deg is nearer the way the robot comes in than 90, and the front corner is then inside the loading zone.
- Going around the hive through two helper points (east, then west) keeps the robot off the center line, which is the partner's lane; the crossing costs about 2.6 s for the east helper (Solo's logs) and 0.8 s for the final helper.
- Its idea (the first cell faces up again after the partner's tip, so two more salvos go into it) is the same idea as Daryl's last salvo and Blaser's Gambit's rear salvos.

## 7. Before deleting a program

1. Tag the commit that still has it, so it can be read again (`git tag autos-before-delete-YYYY-MM-DD <commit>`, then push the tag). Done on 2026-12-07 for all six deleted programs: the tag `autos-before-delete-2026-12-07`.
2. Check the program's section here has its sequence, places, costs and the lessons; check that nothing else in `TeamCode` calls it (`DuoAutos.P_*` and `DuoKit` are used by the shown programs).
3. Remove its row from [autos.md](autos.md) and move its section to section 6 of this page if it still has something to say.

Garden Side (section 6.3), Flower Side (section 6.4), Boomerang (section 6.5) and Triple Tip (section 6.6) were retired the same day. Three programs remained: Solo, Daryl and Blaser's Gambit (the last two share `DuoKit` and `DuoAutos`); the Solo Hat Trick (built on Solo) was added on 2026-12-08.
