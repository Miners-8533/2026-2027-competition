# PC tools

Programs in `tools/` that run on a laptop, not on the robot. This page covers them only as far as the robot code depends on them: what each produces, what it consumes, and which robot data it generates or guards. Tools that only analyze are listed briefly.

All are run from the repository root.

## 1. Tools that generate robot source

Three files in the robot code are **generated**. They must never be edited by hand; change the inputs and regenerate.

| Generated file | Generator | Inputs | Regenerate when |
|---|---|---|---|
| Grid route tables, `GridTables.java` (the four route trees and the corner speed table) | the dash simulator's table command (`gentables`) | the drive model, the field obstacles grown by the drift margin, the four goals, the lattice shape | the drive model changes, a launch spot or park corner moves, an obstacle or the drift margin changes |
| Smooth plan tables, `SmoothTables.java` (one plan code per start for each goal, and the clearance map; [dashes.md](dashes.md) section 5.6) | the same command, after the route trees because the plans are made for them (`gensmooth` writes this file alone, for the trees as they are) | the route trees, the robot's size, the field obstacles, the drift margin, and the path settings (speeds, accelerations, margins) | the route trees are regenerated, or one of its own inputs changes |
| Launch grid data, `LaunchGridData.java` (one table per blue cell and its triangles, and `BLUE_AUDIENCE_SEEDED`) | the launch grid table maker, `tools/launchgrid/make_table.py` (section 5) | the tuning runs converted to CSV, and the list of spots the tuner visits | a new tuning run is recorded, or the table maker's rulings change (`AUDIENCE_MIRROR`, `ANGLE_CHANGE_DATE`, `USER_NO_SHOT`, `USER_SHOOTABLE`). The audience mirror of 2026-12-07 is not in the code's table yet: it waits for the next robot runs |

The two route tables record what they were built with; the launch grid data records only a header with the dates of the tuner runs, and **no check guards it**: after regenerating it, run `tools\launchgrid\run-check.cmd` (the grid map check, section 5) and `tools\launchgrid\spot-audit.cmd`. The robot code checks the route tables against its own lattice shape and goals before using them, and the smooth plan tables and the clearance map against the values in force: stale plan tables are not used, and every dash is then driven leg by leg ([dashes.md](dashes.md) section 5.7).

**The table check** (`tools\dash\run-sim.cmd checktables`, about a second; `full` builds the plan tables again and compares, about 2.5 minutes) builds the route trees again in memory and compares them with `GridTables.java`, and compares the plan tables and the clearance map by the inputs they record. It prints what is stale and ends with exit code 1 when anything is. It is to be run before committing any change to `drive/`, `tools/dash/` or the field and robot dimensions.

A fourth generated file, the **build stamp**, is produced by the build itself ([logging.md](logging.md)).

## 2. Tools that check robot logic on a PC

The route planner, the dashes, the leg and grid followers, the target lock math, the entry counting rule and the launch grid lookup are written with **no robot dependencies** so that they compile and run on a PC. Stand-ins replace the few SDK and Dashboard classes they touch (a clock, the log, the tunable-value annotation, the field overlay). This is a design constraint on those classes: adding a hardware dependency to them breaks every check below.

| Check | Verifies |
|---|---|
| Route check | the planner over a grid of starts to every goal: no unsafe route, how many starts have no route, the lane is kept centered; regression cases for past failures |
| Duo path check (`tools\hive\run-check.cmd`, `DuoPathCheck.java`) | every leg of the autos (Solo, Daryl, Blaser's Gambit, and the eight new legs of the Solo Hat Trick from 2026-12-08) clears the hive supports and the flower stands, with the clearance of each; the legs of the six programs deleted on 2026-12-07 are no longer checked. It holds copies of the default poses and of the robot's footprint, which must be changed together with the autos. Target T7 ([field.md](field.md) section 7) removes the copies |
| Launch grid check | each tuning grid is non-empty, every spot obeys the rules, and every hop of the sweep is drivable |
| Grid map check (`tools\launchgrid\run-check.cmd`, `GridMapCheck.java`) | every spot returns itself, the zones, the red rotation, that the audience cell's seeded flag follows the table (`BLUE_AUDIENCE_SEEDED`: false while it holds measured data, true when it is the rear cell's mirror), continuity. **One check fails today (2026-12-07, known since the data of 2026-12-05):** the point (-29, 12) between the no-shot column and the hive is expected NO_SHOT but reads EXTRAPOLATED, 6.3 in outside the spots; the expectation is the user's to change, so the command exits 1 |
| Entry counter check (`tools\entry\run-check.cmd`) | recorded proximity runs replayed through the counting rule the robot uses, against known answers and a reference implementation; then the recorded pollen run with its color, and made-up nectar, through the rule that names each entry's kind |

### 2.1 The mechanisms test (`tools/mechsim`, 2026-12-07, the user)

**What it is.** The robot's own `Mechanisms`, `Pusher`, `Flywheel`, `Intake`, `Ramp`, `ElementCounter` and the rest of their source, compiled on the PC against the REAL FTC SDK classes (unpacked from the Gradle cache by `setup_sdk.py`; nothing of the SDK is in the repository), running on FAKE hardware and SIMULATED time. It is a regression test for refactoring: it records what the code did in a scripted run (the **trace**), keeps one trace as the **golden** one, and after a change says where a new trace differs.

**How to run it** (repo root; a JDK and Python on the PATH; the robot build must have run once so that the Gradle cache has the SDK):

| Command | Does |
|---|---|
| `tools\mechsim\run-mechsim.cmd list` | the scenarios |
| `tools\mechsim\run-mechsim.cmd run load4-fire` | prints a scenario's trace |
| `tools\mechsim\run-mechsim.cmd check [scenario] [--structural]` | runs the scenarios and compares each with its golden trace in `tools/mechsim/golden`. **SAME**: byte for byte. **VALUES**: the same decisions in the same order, only values or timings differ (a tuned number): shown with the first differing lines. **DECISIONS DIFFER**: an event appeared, vanished or moved: shown as a diff of the event lines with the numbers masked (`-` golden only, `+` now only). Exit code 1 unless SAME; with `--structural` a VALUES result is accepted (exit 0) and only DECISIONS DIFFER fails |
| `tools\mechsim\run-mechsim.cmd record [scenario] --note "why"` | writes the golden trace again: only when a change of behavior is MEANT. With a golden trace already there it refuses without `--note`; it appends one line (date, scenario, the reason, how many lines moved and whether the decisions moved) to `tools/mechsim/golden/CHANGES.md`. The first recording needs no note |

**An intended change** (the working rule): after the edit, `check` shows what moved. A tuning change shows as VALUES, a logic change as DECISIONS DIFFER with the lines that changed; read it against what was meant (a raised setpoint should move the speed values and the launch timing, and nothing else), then `record --note "..."` and commit the golden trace and the code together, so the golden file's history is the record of every deliberate change of behavior. During a refactor nothing should move: any result but SAME is a change to look at. **Checked 2026-12-07:** `Pusher.SWEEP_POWER` 0.30 to 0.33 gives VALUES (198 lines, the same decisions; `--structural` exits 0); `LoadKeeper.CAPACITY_STOP_ENABLED` false gives DECISIONS DIFFER with the three event lines that went (TRACK FULL BY WIDTH and the intake's OFF and back IN); `record` without a note refuses, with one it writes the line in CHANGES.md.

**The trace** holds every log event of the run with its simulated time (`E` lines, the robot's own text, including the `TR` read lines), every fifth loop (0.2 s) one row of the coordinator's sample columns (`R`) and one of what the code sent to the hardware (`H`: the powers, the servo positions, the arm angle, the beam break, the elements on the track). The same script gives the same trace every time (checked: two runs are byte for byte equal).

**How the fakes work.** The hardware map is a name table (`stubs/com/qualcomm/robotcore/hardware/HardwareMap.java`); the motors, servos, colour sensors and the beam break are `java.lang.reflect.Proxy` objects. The plant is deliberately simple: the pusher turns 320 deg/s at 0.30 power above a 0.04 dead band, the flywheel follows the power map of the 2026-12-05 run (235.2 ticks/s per volt above 1.56 V) with a 0.5 s lag, elements ride the track at four sensors a second and rest at their place, the four sensors read the empty baseline or a pollen colour, and CS4 reads the arm's colour when the arm is within 16.5 deg of 326.7. It has to be good enough for the code to go through its states without a fault; it is not the robot, so a trace pins what the code does, not whether that is right. The set-up calls are a copy of the competition TeleOp's (`TeleOpCompetition`, 2026-12-07): when the TeleOp's set-up changes, `Rig.buildLikeTeleOp` changes with it.

**Time.** Timers on the SDK's `ElapsedTime` run on the PC stub's simulated clock; the direct `System.nanoTime()` calls of the mechanisms go through `util/Clock` (the robot's is `System.nanoTime()`; the PC stub returns the simulated time). `EntryCounter` and `BeamThread` still read the wall clock: the test leaves them out (CS5 is off, the beam thread is not started).

**What it does not cover.** The hardware itself (I2C timing, a servo that behaves differently), the drive code, the Limelight, and any path no scenario takes. It has ten scenarios (four of 2026-12-07, `ready-carry` of 2026-12-08, `load2-fire`, `held-aim`, `aim-early`, `aim-late` and `aim-drop` of 2026-12-09). Since 2026-12-09 the simulated pollen reads as the median logged pollen of each sensor (TeleOps of 2026-12-08; colour shift 0.12 to 0.21 from the empty baselines; before, 0.05 to 0.06, under the pollen-only flag's 0.07 floor):

| Scenario | What happens | Guards |
|---|---|---|
| `load4-fire` | four pollen enter one by one, the track fills (FULL by fit, the pre-ready move), the driver asks for a launch from the Solo spot, the one-sweep salvo runs, the track empties and the pusher check runs again | the load tracker, FULL, the launch gate, the one-sweep salvo |
| `mixed-fire` | pollen, nectar, pollen, pollen: the track reads a mixed load and the launch is a mixed salvo, element by element (three groups, the servo flipping between POLLEN and NECTAR, the flywheel speed following each element) | `MixedSalvo`, the position servo, the per-element speed |
| `jam-salvo` | as `load4-fire`, but the arm cannot go forward for 0.8 s once it is 200 deg past the HOLD: the automatic jam resolution backs off 45 deg and runs up again | `Pusher` jam resolution (`JAM_RESOLVE_ENABLED`) |
| `ready-carry` (2026-12-08) | four pollen; when the move to the ready angle is done, the fourth is hidden from CS1 (the stack carried forward, as on the robot at 02:27); the driver launches: `LOAD CARRIED`, the gate's load PPPP, `LAUNCHED 4`, FULL warning 4 | `Mechanisms.CARRY_LOAD_AT_READY` |
| `load2-fire` (2026-12-09) | two pollen (not full: the arm stays at the HOLD); the driver launches: `POLLEN ONLY at the press`, the salvo with the fast approach to 85 deg and its `FAST APPROACH handed back` line (the plant's arm has no lag, so the timing is not the robot's) | `Mechanisms.POLLEN_ONLY_FAST`, `POLLEN_FAST_APPROACH`, `Pusher.startSalvoFastApproach` |
| `held-aim` (2026-12-09) | two pollen; the launch is pressed before the lock is aligned (start held: `POLLEN ONLY at the press`), a nectar enters 0.4 s later (`LAUNCH LOAD fixed again`, the gate waits for it to be read, times out: the NECTAR position and speed), aligned at 1.2 s, the salvo starts | `Mechanisms.requestLaunchHeld`, `releaseLaunchStart` |
| `aim-early` (2026-12-09) | four pollen, full; launch pressed before the lock is aligned: `AIM-WAIT APPROACH` to 85 deg, aligned 0.12 s later with the arm still moving (43 deg, 320 deg/s): `salvo continues the aim-wait approach without a stop`, `LAUNCHED 4` | `Mechanisms.AIM_WAIT_APPROACH`, `Pusher.startApproachOnly`, `continueApproachAsSalvo` |
| `aim-late` (2026-12-09) | as `aim-early`, aligned 0.6 s later: the arm rests at about 85 deg and the salvo starts from there (`FAST APPROACH not used`), `LAUNCHED 4` | the approach's early cut, the salvo from 85 |
| `aim-drop` (2026-12-09) | as `aim-early`, the lock released at 0.7 s: `LAUNCH dropped`, `AIM-WAIT APPROACH return` from about 81 deg to the HOLD | `cancelHeldLaunch`, the return |
| `eject` | pollen, nectar, pollen enter, the operator ejects: one full sweep at the nectar servo position and speed | `requestEject`, the nectar speed and position |

Still to add: the pusher check finding the arm elsewhere, a reject, the CS5 paths, encoder lost, low battery, the autos' calls. **Checked that each is sensitive to its own feature:** with `JAM_RESOLVE_ENABLED` false only `jam-salvo` gives DECISIONS DIFFER (the five jam lines go); with `MIXED_SALVO_ENABLED` false only `mixed-fire` does (the launch becomes one sweep at the nectar position); the others stay SAME. The `SWEEP READING` line in the trace says CS4's colour rate "could not be set": the fake sensor is not a REV Color Sensor V3, and that stays in the golden trace.

## 3. Dash simulator

**Purpose.** Run the real dash code against a model of the robot, to judge routes and speeds without risking the robot.

- **The loop** reproduces the TeleOp's order for a dash: Park Dash, Hive Dash, the translation, the lock's turn when the dash wants the lock, a salvo of fixed length on a launch request, hold position.
- **The plant** is a per-wheel model fitted from the Drive Characterization log (the opmode was deleted 2026-12-07; old logs keep the format): a speed curve per power, separate limits for speeding up and slowing down, braking at zero power, coasting on part power, per-axis dead zones, a strafe ratio, and battery sag. An earlier, simpler plant fitted from TeleOp logs is kept for comparison.
- **The collision model** tests the robot's real footprint against the supports, flower stands and walls every 10 ms.
- **Replay** runs every dash recorded in the TeleOp logs from its logged start, with that run's own settings, and compares the simulated track with the logged one. About 70 percent of logged dashes are reproduced within the acceptance limits; the stated target is all of them, so the simulator ranks routes and speeds but does not prove small clearances.
- **Surveys** drive the dashes from a grid of starts to every goal and report times and contacts. **Calibration** finds the corner speeds. **Table generation** writes the route tables and then the smooth plan tables (section 1).
- **Which routes the simulator drives is its own choice, whatever the robot's defaults are**, so that earlier figures can be reproduced: with no option the planner of [dashes.md](dashes.md) section 1; `--grid` the grid routes leg by leg; `--smooth` the grid routes as smooth paths from the plan tables, **which is what the robot does since 2026-11-18**; `--smooth-search` the same with each path found by the full search on the spot, as the tables are generated.
- **The two gates of target T9** ([dashes.md](dashes.md) section 6.1), built 2026-11-17:
  - **Hand trips** reads an event's labeled TeleOp logs and lists every trip the drivers made to a launch: where it started (pose and velocity), which cell was launched at, where the salvo was fired from, and how long the drive took. A trip in which a Hive Dash ran is marked and left out of the baseline.
  - **The speed gate** drives the real Hive Dash from the start of each hand-driven trip of 12 in or more to the launch spot of the same cell, from rest or with the logged velocity, and sets its time beside the drivers', trip by trip. It passes when the dash is at least as fast on the median trip and touches nothing on the way. Something the logged start pose already overlaps (the robot was against a flower stand) is listed apart and does not count as a contact of the dash.
  - **The safety gate** repeats the survey nine times: once as is, and eight times with the pose the robot believes shifted from the truth by the accepted drift, one direction each. The dash plans and drives on the believed pose; contacts are judged where the robot really is. It passes when nothing is touched in any of the nine.
  - A trial option builds the four trees in memory with another drift margin and runs either gate on them, without writing the robot's tables.
  - Both gates run on any of the route sources above (the earlier planner, the grid routes leg by leg, the smooth paths). The Park Dash is in the safety gate only: the logs hold no baseline for a drive to a park corner.

Other tools in the same folder fit the drive model from logs (`identify_drive.py`, `fit_drivetest.py`) and report a Drive Characterization run segment by segment (`drivetest_report.py`; the opmode was deleted 2026-12-07 and the tools read the old logs), and `hand_trips.py` lists the drivers' own trips to a launch for the speed gate above.

## 4. Log tools

| Tool | Does |
|---|---|
| Pull logs | copies every run off the hub over USB, files and indexes them, removes them from the hub |
| Event day | labels runs with match numbers; writes a report per match and a day summary |
| Loop profile | tables of the loop profiler lines |
| Config changes | which settings changed between runs; the history of one setting |
| Check config list | lists tunable classes missing from the settings dump. Not needed once target T8 ([logging.md](logging.md) section 2.1) is done |
| Baseline health | per color sensor, whether its stored empty reading still fits the logged empty-track readings |
| Sensor study | prints the Color Sensor Study's steps and the baseline lines to paste (the opmode was deleted 2026-12-07; the tool reads old logs) |
| Launch stability | flywheel speed at the start of every salvo; the source of the launch band |
| Launcher offset | the launcher's sideways offset from marked launches (the Launcher Offset Finder opmode was deleted 2026-12-07; the tool reads old logs; it measured 2.2 in on 2026-11-03) |
| CS5 counting | replays entry counting on a logged run |
| CS5 against CS2 | `tools/logs/cs5_vs_cs2.py`: scores the robot's element count against the CS2 launch count, with no human labels. Only for the logs of 2026-11-18 to 2026-12-05 (later logs have no CS2 launch column) |
| Arc length fit | `tools/logs/arc_length_fit.py`: fits the pusher's arc-length model (the element widths and where each type leaves) to the EXIT marks of Pusher Index Test logs; the opmode was deleted 2026-12-07, so it reads old logs only (the three 2026-11-15 logs by default) |
| Cycle times | splits each TeleOp cycle into salvo, collect, transit and lock; pollen per minute |
| Pusher zero | `tools/logs/pusher_zero.py` (2026-12-07): the belt-skip report, from the pusher check's own lines (no new logging): per log the checks' error to the expected 326.7 deg when CS4 saw the arm, each zero correction (in degrees and in belt teeth of 18 deg) and the running total since the last assumed zero; corrections of 10 deg or more are marked; `--since DATE`, `--quiet`. A big correction is a slipped belt, an arm moved by hand or a bad sweep: the opmode is shown beside each log |
| Baseline report | `tools/logs/baseline_report.py` (2026-12-07): the report of a robot session made of the opmodes we already have (Pit Check, Track Sensor Position Study, Mixed Salvo Test, the competition TeleOp, one auto). One line per check, PASS, FAIL, WARN, INFO (a number to keep) or NOT RUN (not in these logs), in seven sections: the session (build, how each run ended), Pit Check, the study's reads per second and pass results, the Mixed Salvo Test and the TeleOp (loop time, slow loops, TR lines, the `pp_*` columns, the beam thread, FULL by fit, salvos, mixed salvos, the flywheel dip, the pusher check, warnings, dashes), the autos (finish time, drives that timed out, salvos), and which of the features built and not yet run on the robot have now shown up in a log. `--day`, `--since "DATE HH:MM"` or explicit log files choose the logs (the newest day by default); `--save` writes `robot-logs/baseline/<day>_<commit>.txt` and `.json`; `--diff OLD.json NEW.json` lists the numbers that moved by more than `--tol` (10 %, WORSE where a rise is bad) and every check whose status changed. The thresholds at the top of the file are first guesses; the first full session sets the real baseline. Its first session is the one before the refactor, and each refactor round ends with the same session and a `--diff` against it; `tools/logs/session-checklist.md` is the sheet for that session (the baseline opmodes in order, then the Launch Grid Tuner runs, then the PC steps) |
| Auto piece times | `tools/logs/auto_piece_times.py` (2026-12-07): what each piece of an auto costs in seconds, from the `AUTO TIMING` lines of every auto log: how often it was seen and its median, shortest and longest duration, grouped by step (the drives by their leg name). `--program NAME` for one program, `--since DATE` from a date on (the leg power changed over time), `--runs` for one line per run (finish time, drives that timed out). The waits of the duo autos are written as `AUTO WAIT` lines, not `AUTO TIMING`; the tool reads both (a wait has its own row, `wait: <label>`). The numbers in [auto-pieces.md](auto-pieces.md) section 3 come from it |
| Load fit | replays a log through the load fit: which loads can explain the four track sensors' readings, given where the sensors and the arm are (section 4.1). A design check; nothing of it is on the robot |
| Flywheel characterization fit | `tools/logs/fly_char.py` (2026-12-09, built; not run on a real log): fits a Flywheel Characterization log (support-opmodes.md 3.4). The model is first order in the drive volts, dv/dt = (kV (Vd - dead) - v) / tau, with the speed from the encoder counts and their read times (centred over 40 ms). It prints: (1) the steady map, kV and the dead volts; (2) tau, fitted by running the model through the MAP and SQUARE stages (and SQUARE alone, the launch speeds); (3) the coast deceleration against speed; (4) per shot, with the power frozen: the model run from the speed before the sweep, the deficit d = model - measured and the loss rate L = d' + d / tau, so the total loss, the loss per element, its share of the wheel's energy (2 dv / v) and the volt-seconds needed to put it back (loss x tau / kV); (5) per kind and speed, and the loss by arm angle past the HOLD (when the wheel loses speed); (6) the loop time and how long the encoder read took (`rd_ms`); (7) the hub's own velocity (`hub_v`) against the count-based speed in the MAP's steady seconds; after the map, the count-based speed's noise at the launch speeds over 30, 50 and 100 ms (what the drop trigger must see through). `--selftest` makes a log from a known model (kV 240, dead 1.5 V, tau 0.6 s, 45 ticks/s per pollen) and fits it: it found 240.0, 1.50 V, 0.59 s and 46 to 50 ticks/s. PC only |
| Model flywheel compare | `tools/logs/model_fly_compare.py` (2026-12-09, built; checked with `--selftest`, a made-up two-mode log): Model Flywheel Test logs (support-opmodes.md 3.5). EVERY mode is measured the same way: the speed is the encoder count difference over one fixed 50 ms window, the counts from the loop's rows (`t_rd`, `ticks`) or the thread's `FT` samples, interpolated in time; the robot's own speed numbers are not used. Per mode, and per mode and target: the met speed of each LOADED pollen (median, sd, share outside +-1.8 %), the spread in a salvo, the lowest, the overshoot after, the recovery, the ready wait, the spin-up from a wheel ON, the idle sd and mean, the main loop's work, the thread's late share, the scored share with a 95 % interval, jams, the pulses per salvo, and the met speed split at 11.5 V of battery; a salvo after a spin-up test is left out of the ready wait. Then the ADOPTION RULE item by item against SEEDED (PASS, FAIL, or no data). PC only |
| Flywheel study, one command | `tools/logs/fly_study.py` (2026-12-09, built; tried on a folder with neither log): `--pull` pulls the logs first; then the newest day folder (or the folders or logs given). By each log's first line: Flywheel Characterization logs go through `fly_char.py` one by one, the Model Flywheel Test logs through `model_fly_compare.py` together, then all of them through the CS4 sweep check (`load_fit.py sweep`, which reads these two opmodes' salvos since 2026-12-09: MFT SALVO start to done, CHAR SHOT sweep to done, the believed load the sensors' letters at the start). The output is printed and written to `fly_study_<day>.txt` in the log folder. PC only |
| Aim stall check | `tools/logs/aim_stall_check.py` (2026-12-09): every TeleOp launch that waited for the target lock, how the wait ended (aligned, dropped after 1.5 s, a second press) and whether the robot was stalled 2 to 3.5 deg off at the end, plus the largest overshoot. Before `TargetLock.kStatic` 0.05 to 0.09 (the TeleOps of 2026-12-05 to 12-08): 6 of 6 drops, 18 of 50 second presses and 4 of 145 aligns stalled; after it, about 0 is expected. PC only |
| Exit check | `tools/logs/exit_check.py` (2026-12-08): for the after-match review, which elements of each salvo were seen leaving the track (the pusher's and the flywheel's own signals at each element's exit angle) and the count of the first run, from CS4's kind at the start and the row's earliest exit (section 4.2). PC only |

The log's event prefixes and column names are these tools' input format ([logging.md](logging.md)); renaming one breaks the tools that read it.

### 4.1 Load fit (`tools/logs/load_fit.py`, 2026-12-07)

**Purpose.** Try on logged runs the idea that the load can be worked out from where the sensors are, before any of it is built on the robot ([load.md](load.md) section 7.1).

| Command | Does |
|---|---|
| `calibrate` | from the typed-label Mixed Salvo Test logs: for each sensor, the range of places the labelled loads allow |
| `score` | the labelled launches: the fit's answer beside the letters' answer and today's letter rules |
| `replay <log>` | every standing reading of one run (a Mixed Salvo Test or a TeleOp): the fit, the rules, the tracker, and what was launched |
| `explain <letters> <arm deg>` | one reading (CS1 first): every load's cost |
| `reads <log>` | the `TR` lines of a run (one per track sensor read, from 2026-12-07; [logging.md](logging.md) section 1.6): how often each sensor was read outside and inside a sweep, how far the arm travelled between two reads of CS4, and how many of CS4's sweep reads were at its 25 ms rate. `--csv <file>` writes them as a table |
| `sweep <log>` | the CS4 SWEEP CHECK: each launch of a run (a TeleOp, an auto, a tuner or a Mixed Salvo Test): what slid past CS4 during the sweep, beside the load the robot had, or the typed label, and for a launch that stalled or jammed the flywheel whether CS4 explains it (see "The sweep read-out" below). `--detail` lists the runs, CS4's letter by arm angle and the reads a group absorbed for every launch, `--trace` every CS4 reading with its raw values (and the logged letter where the check's differs), `--robot-letters` uses the robot's logged letters instead of sorting the raw values |
| `positions <log>` | a Track Sensor Position Study run ([support-opmodes.md](support-opmodes.md) section 3.2): each pass's arrival and departure per sensor, FACE (the arm's pushing face ahead of its centre) and the angles of CS1 to CS3 (a sensor that saw the pollen from the start is placed from its departure less the window), the median over the passes and how far the passes differ, the pass's element (from the `POSITION PASS ... started: element` line; older logs are pollen) with the window it expects, a per-element median and the difference between elements when more than one was run, and the CAD angles for comparison. A log from the first, backward version of the study (2026-12-07 evening) is reported as no result. `--from-raw` judges "sees the pollen" from the logged raw values instead of the robot's own flags. The same log carries a TR line per read (since 2026-12-07), so `reads` and `sweep` take it too |

**The model.** Arm degrees; a place is the arm angle at which the arm's centre is there.

- The elements stand in a row in front of the arm's back. With the arm `a` degrees past the HOLD, the front of the row is at most at `360 + a - GAP`.
- A pollen takes 57.5 deg and a nectar 85.1; the first out is at the front.
- Three or four elements are packed against the arm's back (the feed wheel presses the third and fourth). One or two are loose and can be anywhere between the arm's back and the entrance.
- A sensor well inside an element reads its kind. Within `EDGE_DEG` 7 of a joint or an end it may read either neighbour, "other" or, at an end, nothing. An element is seen over its own width only.
- A load's cost is what its best placement leaves unexplained. The answer is every load within 0.9 of the lowest cost, the most tightly packed first. One load means the fit is sure.
- Only readings with the arm stopped between -8 and 45 deg past the HOLD are fitted (the HOLD and the 30 deg nectar wait).
- Where the log has raw values (`TRACK` lines of the Mixed Salvo Test, `TRACK RAW` lines from 2026-12-07), the letters first go through the two rules that need them, so an old log is judged as the robot would judge it now.

**The numbers in the file are PROVISIONAL.** CS4 is at 326.7 (`PusherCheck.ARM_CENTER_DEG`). CS1 142, CS2 203.5, CS3 265 and `GAP_DEG` 20 are not measured: CS1 + GAP comes from `calibrate`, and CS2 and CS3 are spaced evenly between CS1 and CS4.

**What the labelled logs say (2026-12-07; 20 typed-label launches, 121 s of standing readings, hand fed).**

| | Result |
|---|---|
| Where the sensors are (`calibrate`) | CS1 + GAP is 158 to 166. CS2 + GAP can be 184 to 254, CS3 + GAP 242 to 311, and the GAP 1 to 34: nearly all labelled loads are full loads at the 30 deg wait, which do not tell these apart |
| The fit at the launch request (`score`) | right and sure 14, right but not sure 3, the load in the answer but not first 3, wrong 0 |
| The letters as logged | right 16, wrong 4 |
| Today's letter rules | right 18, wrong 2 |
| Over the standing time | the fit right and sure 56 %, the load in its answer 97 %; the rules right 68 % |
| Other sensor places inside the ranges | right and sure from 27 to 56 %, the load in the answer 96 to 97 % |

- **The fit is rarely wrong and often not sure.** Its doubt is between three and four elements: at the 30 deg wait the tail of a three-element row and the last pollen of a four-element row both end within a few degrees of CS1.
- **The answers move with the sensor places**, and these logs do not fix them. Measured angles (to about 3 deg) are needed before the fit is judged or built on the robot.
- **The arm cannot be used to measure CS1 to CS3**: in every logged sweep of an empty track those three sensors read nothing as the arm passed. Ways open: the angles from the CAD (asked for, 2026-12-07), and the Track Sensor Position Study (rebuilt twice on 2026-12-07 after its first, backward run failed; not run since): one pollen under CS1, the robot tilted, the arm stepped FORWARD along the track and pushing it with its leading face, as in a salvo. `positions` turns its log into the numbers for this file; checked on a made-up forward pass with known angles, it gave them back within 1.3 deg at 2 deg steps.
**The sweep read-out (`sweep`, 2026-12-07, the user: a second check of what was held).**

- **Where the readings come from.** The `TR` lines of CS4 where the log has them. In an older log, the fourth letter of the `slots` column against the arm angle: that letter is held between reads of CS4 and shows a change about 0.15 s late, which the tool allows for.
- **Sorted by group from the raw values (2026-12-08, the user: "the group of readings on an element would help with the faint problem ... it is not like we need to make determination based off singular readings").** The letter in a `TR` line is the robot's debounced slot (150 ms, about 48 deg of a sweep), so a lone element that passes quickly was logged as empty (four lone pollens of 2026-12-08 "passed nothing"). The check sorts each read again from its raw values with the robot's own limits (ElementCounter's presence test and kinds, CS4's empty baseline; no debounce) and then decides by GROUP: the reads between two empty or arm reads are one stretch of the row; inside a stretch a change of kind counts only if it holds for 2 reads (`GROUP_MIN_READS`; a nectar fills about 110 deg of CS4's view, a pollen about 80, so 2 or more reads at the 12 to 30 deg between reads) with 0.5 of brightness above the empty track summed over them (`GROUP_MIN_WEIGHT`; a faint edge read weighs 0.1 to 0.3, a clear one 0.6 to 0.9); a weaker one is absorbed by its group, one with the same kind on both sides first. A stretch with less than 0.5 in all is the empty track. So the clear reads in an element's middle decide its kind, and the faint edge reads (part element, part track or arm) follow. What it absorbed in the logs of 2026-12-07/08: single BRIGHT reddish reads between pollen reads (alpha 0.72 to 0.98, red share 0.46 to 0.56 with blue only 0.11 to 0.16, unlike a red nectar's 0.18 to 0.21: cause unknown), which had read as a nectar inside a pollen row in 6 launches.
- **The arm's frame** is the HOLD the salvo started from: between two launches the arm can go a whole turn (an auto's gather), and the reads of that turn are left out.
- **A failed launch** (the flywheel stalled or jammed): a stalled wheel stops the row, so the sweep is held against the FRONT of the load only (its kinds must be the load's first ones, its last run may be short). The check then says JAM EXPLAINED with the reason, or JAM NOT EXPLAINED: (1) the load was not what the launch was planned for (CS4 saw other kinds or another order), or (2) the flywheel servo went to POLLEN with a nectar still read at CS4 on both sides of that moment, so the nectar went into the wheel at the pollen position and speed. A servo change to NECTAR with a pollen still at CS4 is listed with `--detail` only (such pollen launched). A launch that FOLLOWS a failed one is not judged: its window starts in that launch's recovery (arm backing off, ejects of several turns).
- **The load it is held against** is the robot's (the LAUNCH SUMMARY's) or the typed label; when the tracker had none (an auto's preload: the tracker is not told) the track sensors' load of the same line.
- **The window** of a launch runs from the last standing reading at the HOLD or the wait before it to its end, so the arm's ready move is in it.
- **How the load is worked out.** The arm goes round and pushes the row from behind, so the row's tail is at the arm's front and passes CS4 when the arm is at about 310 deg (CS4 at 326.7 less half the 33 deg over which CS4 sees the arm; not measured on its own). From the first change of kind on, each border between two kinds is therefore known in degrees from the tail: a run's length is the arm travel between its borders, and its count is that over the element's width, rounded.
- **What it cannot say.** The first run is under CS4 when the sweep starts and stands still until the arm arrives, so its length is not in the sweep: it is given as "1 to n", where n is what the track's capacity (and four elements) leaves. A load of one kind is one such run: the sweep confirms its kind, not its count. A long OTHER is listed as an element of unknown kind and tried as either.
- **The verdict** is "agrees" (nothing in the sweep contradicts the load), "the same kinds in order, another count", or "differs".

| On the logs of 2026-12-05 and 12-06 (sample rows only: no log has `TR` lines yet) | Result |
|---|---|
| 24 Mixed Salvo Test launches of a load typed in full | agrees 20, another count 1, differs 3 |
| The 3 that differ | all PNNP: the last pollen passed CS4 without being read (CS4 was read every 160 to 240 ms). This is what the sweep reading of 2026-12-07 is for |
| 53 launches of four TeleOp runs, against the robot's own load (not a truth) | agrees 27, another count 7, differs 19. The known cases are among them: the two salvos launched on a lone OTHER at CS3 (nothing passed CS4), and the nectar that stayed behind |

- Checked on a made-up log with `TR` lines (a real run's rows turned into `TR` lines): the parser, the table and the read-out work from them.

| On the logs with `TR` lines, 2026-12-07 21:59 to 2026-12-08 02:41 (222 launches; against the robot's own load, not a truth) | Result |
|---|---|
| The robot's logged letters | agrees 196, another count 5, differs 21 |
| Sorted by group from the raw values (2026-12-08) | agrees 205, another count 4, differs 4, not judged 9 (they follow a failed launch) |
| The 4 that differ | 2 jams where the load was not as planned (below); 2 one-sweep launches where the robot held nothing and CS4 saw a pollen go past (2026-12-08 02:13 #4, the pollen left behind at CS1 in that run; 2026-12-07 23:15 #11) |
| The 5 jams (flywheel stalled or jammed) | all explained. LOAD NOT AS PLANNED: 2026-12-07 22:36 #6, planned PPN (the tracker's third element undecided, put last as a nectar), CS4 saw pollen, nectar, pollen; 22:52 #5, a one-sweep salvo of "PPP" in which CS4 saw a nectar second. NECTAR STILL AT CS4 WHEN THE SERVO WENT TO POLLEN: 23:15 #2 (until 0.84 s later) and #9 (0.97 s), and 2026-12-08 02:13 #12 (0.46 s), where the CS4 gate's creep had stopped on one faint reddish read (alpha 0.38) that the robot's single-read rule took for pollen |
| Counts | the runs after the first: one nectar measures 0.8 to 1.0 widths, two about 1.9; one pollen 0.9 to 1.3, two about 2.0 (3 of 41 pollen runs between 1.4 and 1.9) |
| The first run (all of a one-kind load) | no count. Tried on these logs and NOT usable: the arm angle at which CS4's reading starts to change (the row starts to move) spreads over 0 to 176 deg for PPPP; brightness dips at the joints of touching pollen give the same counts for PPP and PPPP (reads 12 to 27 deg apart against a 57.5 deg pollen) |
- In a one-sweep salvo the feed wheel can move the front of the row on before the arm reaches its tail, so the counts there are less sure than in a mixed salvo.
- The first run's count is not in the sweep. Neither joints nor the moment the row starts to move showed in the `TR` lines of 2026-12-07/08 (table above); the exit check (section 4.2) counts it from the motors instead.

- A seen arm width of about 33 deg at CS4 (`PUSHER CHECK ... crossing` lines) puts the arm's back about 16 deg behind its centre, inside the GAP's range.

### 4.2 Exit check (`tools/logs/exit_check.py`, 2026-12-08, the user)

**Purpose.** After a match or a data session: which elements of each salvo were seen leaving the track, and how many were in the first run (the elements already in front of CS4 when the sweep starts, which the CS4 sweep check cannot count, section 4.1). Supplemental to the sweep check, for the after-action review and for classifying salvos. Nothing of it runs on the robot.

**Use.** `python tools/logs/exit_check.py <logs>`: one line per salvo (time, kind, the robot's load, start angle, CS4's kind at the start, the first run's count, a mark per element). `--detail` adds each element's numbers and the robot's own per-element flywheel dips (the `MIXED SALVO elements` line). `--truth FILE` judges against loads written down at the robot: a CSV of `run,salvo,load` lines, `run` the log's name without `.log`, `salvo` the tool's salvo number, `load` first out first (for example `022738_teleop,3,PPPP`).

**What it measures.** As the arm pushes an element into the flywheel, both motors feel it:
- **The pusher.** In a one-sweep salvo (steady power) its speed dips: the hub's `pusher_vel` (steps of 20 ticks/s) is used, because it told 4 pollens from 3 better than a speed worked out from the logged angle (below). In a position move (the mixed salvo) the PID adds power instead and the speed hardly changes: the effort is `pusher_power` less `pusher_ff` (logs from 2026-12-08; older logs have only the speed, and in a mixed salvo the exits fall in the braking before each stop, where the speed says little).
- **The flywheel.** The speed at the element's exit less the lowest speed in the next 50 deg of arm travel (as the robot's own `MIXED SALVO elements` dip), from `fly_ticks` over two rows where the log has it, else `fly_vel`.
- **The currents.** `pusher_amps` and `fly_amps` rise, judged only where the log read them on every loop (salvos from 2026-12-08, `Mechanisms.CURRENT_EVERY_LOOP_IN_SALVO`; the Mixed Salvo Test reads them every 40 ms).

**Where an element leaves (measured 2026-12-08 on one-kind salvos, arm degrees from the HOLD the salvo started at).** A packed row leaves at fixed angles: the last element at 313 (pollen) or 310 (nectar), each one before it one spacing earlier per element behind it, pollen 57.5 and nectar 92.5 (the robot's nectar width is 85.1). So pollen leave at 140, 198, 255, 313 and nectar at 125, 215, 310. A mixed row uses the same rule with each element's own spacing; this is NOT yet checked against a written-down mixed load. Each exit is searched from 15 deg before to 30 deg after (the exits of 2026-12-07/08 ran later than the robot's plan). An exit within 20 deg of the start angle, or behind it, cannot be judged.

**Marks.** `+` SEEN: one signal passes its limit; `?` WEAK: the pusher or a current passes half of it (the flywheel, in steps of 20, is never WEAK); `x` NOT SEEN; `-` not judged. Limits (provisional): pusher drop 48 deg/s (100 ticks/s), pusher effort 0.08 power, flywheel dip 60 ticks/s for either kind, current rise 0.5 A (not yet seen in a log). A missing LAST pollen is normal (its dip falls in the arm's own slowing at the end of the stroke: strong in 2 of 86 four-pollen salvos). A missing MIDDLE element is flagged (`MIDDLE NOT SEEN`): a gap, a slow exit or a jam worth a look.

**The first run.** CS4's kind before the arm moves (its `TR` reads in the last 0.5 s, sorted from the raw values as the sweep check does, else the slot letter) is the front element's kind. The tool tries 1 to 4 elements of that kind in front of the rest of the robot's load and takes the largest count whose earliest exit is SEEN, or WEAK for pollen (a shorter row leaves almost nothing at a longer row's first exit). Nectar needs SEEN (no nectar truth yet; an NN salvo left 38 deg/s at the third nectar's exit). If the arm started at or past an exit, the answer is "at least". The line says where the count differs from the robot's.

| Check, 2026-12-08 | Result |
|---|---|
| Tuner salvos with 4 pollens loaded (00:30, 01:11, 02:41; truth: a pollen left at CS1 after the salvo means 3 launched) | 4 counted 4 in 40 of 41; 3 counted 3 in 12 of 13 |
| The 140 deg exit by speed source, same salvos | hub `pusher_vel`: 37 of 41 fours seen, 1 of 13 threes; speed from the angle: 37 of 41 and 3 of 13 |
| The flywheel at the 140 deg exit, same salvos | no use for pollen: dips of 0 to 40 ticks/s with 4 and with 3 |
| The 02:27 TeleOp (current feed wheel strategy, fb323b6 on) | the eight "PPP" one-sweep salvos counted 4 each (the robot said 3; also the contact-angle estimate); the four mixed salvos: every element seen or weak except the last nectar of PPNN (not seen); the first P of the two loads starting at 51 deg not judged; the one-pollen salvo #4 (the sensors read PP) showed four exits |
| All logs of 2026-12-05 to 2026-12-08 | 378 salvos (215 one sweep, 163 mixed; against the robot's own loads, not a truth): 36 with a middle element not seen; 41 with a first run that differs from the robot's |

**What it waits on.** A data session on the current build with the loads written down in order (one-kind 3s and 4s from the HOLD and from the ready angle, mixed loads, one or two with an element deliberately left out) and the new columns (`pusher_plan_*`, `pusher_ff`, `fly_ticks`, the every-loop currents). That sets the mixed exit angles, the nectar spacing, the flywheel and current limits, and whether WEAK should count.

### 4.3 Pollen-only flag replay (`tools/logs/pollen_flag_replay.py`, 2026-12-09, the user)

**Purpose.** Tests, on the PC only, a separate always-running flag that answers one question: is everything held pollen? An all-pollen load (the common case; the count does not matter for it) could then launch at the press as one sweep at pollen settings, with no count and no launch gate; a load the flag cannot prove all-pollen goes to the usual tracker, launch gate and mixed salvo. Nothing of it runs on the robot.

**Use.** `python tools/logs/pollen_flag_replay.py <teleop logs>` (logs with `TR` lines, from 2026-12-07 evening). `--floor` sets the faint floor (default 0.07); `--list` shows every launch with its truth and each variant's answer.

**The flag.** Every track sensor read is sorted from its raw values with the robot's limits (ElementCounter's raw slot: no debounce). A read is pollen evidence, not-pollen evidence (red or blue nectar, other), empty, or no evidence (CS4 seeing the arm; with the floor, a read whose colour shift from that sensor's empty track is below the floor). A sensor vetoes when its last K evidence reads are all not-pollen. ALL-POLLEN: no veto, some sensor's last evidence is pollen, and the load is fresh (after a beam break block, CS1 has given K evidence reads, or 0.6 s passed with every sensor read since). LATCH: a veto holds until all four sensors read empty or the salvo ends. Eight variants: K 1 or 2, the floor off or on, latched or not.

**Truth.** The CS4 sweep check (section 4.1) of each launch. Dangerous: ALL-POLLEN for a launch whose sweep saw a nectar. Saved time: the launch's press-to-start time less the flag's decision time (an upper bound: it assumes the salvo starts at the decision).

| Result, TeleOps of 2026-12-07 and 2026-12-08 (321 launches: 219 pollen only, 84 with a nectar, 18 unclear) | |
|---|---|
| Not latched, any K or floor | 214 to 218 pollen-only caught, 1 or 2 nectar loads called ALL-POLLEN (the nectar was seen clearly, then sat between sensors at the press) |
| Latched, K 2, floor 0.07 | 215 of 219 caught (the 4 misses are single faint pollens: NOTHING), 0 nectar loads called ALL-POLLEN, 0 false vetoes; 82 launches would start more than 0.3 s sooner |
| Latched without the floor | K 2: 8 false vetoes; K 1: 90 |

Limits: 84 nectar launches is few; CS4 is both a flag sensor and the truth. Fixed 2026-12-09: the salvo-end reset was skipped in the first version (only an all-empty track cleared the latch); with it, a latch cleared only at a salvo's end gives the same 215 and 0. Robot side: `PollenOnlyFlag` and `Mechanisms.POLLEN_ONLY_FAST` ([mechanisms.md](mechanisms.md) section 3.2a, built, not run).

## 5. Launch grid tools

Convert a tuning run's log to CSV; build the generated table from all CSV files (a later run replaces earlier rows for the same spot, unmeasured spots near the walls are estimated from neighbours, and a leave-one-out check reports how well each spot is predicted from the others); list the tuner's spots; plot the map.

| Tool (in `tools/launchgrid/`) | Does |
|---|---|
| `log_to_csv.py LOG OUT.csv` | turns the `GRID POINT` lines of a Launch Grid Tuner log into the CSV the table maker reads (spot number, status, speed, aim, salvos, pose; the nectar pass's columns since 2026-12-04; a spot marked by hand in the tuner, numbered 201 and up in its run, is renumbered from its position so two runs never replace each other's marks). The file is named `DATE_CELL_TIME.csv` in `data/` |
| `make_table.py [--out FILE]` | builds `LaunchGridData.java` from `data/*.csv` in name order, prints the leave-one-out and extrapolation checks, the seed shift fitted from the re-measured spots, and a `MIRROR CHECK` line for any audience spot measured after the angle change. `--out FILE` writes a trial table and leaves the robot's file alone. Its rulings are named constants at the top: `AUDIENCE_MIRROR`, `ANGLE_CHANGE_DATE`, `USER_NO_SHOT`, `USER_SHOOTABLE`. The audience CSVs are used only when they are from after `ANGLE_CHANGE_DATE` |
| `dump-lattice.cmd` (`DumpLattice.java`) | writes the spots the tuner visits to `data/lattice_<CELL>.csv`, which the table maker reads to find the spots nobody measured |
| `run-check.cmd` (`GridMapCheck.java`) | the grid map check (section 2); compiles into `build/gridmapcheck` |
| `spot-audit.cmd` (`SpotAudit.java`) | the spot audit below |
| `DumpMap.java`, `plot_map.py` | evaluate the grid on a fine mesh and draw its surfaces. **Stale since 2026-12-07:** `plot_map.py` reads the 2026-11-12 spots and the launch map's table of 2026-11-13 (both at the old launch angle); only its SEEDED label follows `BLUE_AUDIENCE_SEEDED` | Since 2026-12-07 (the user: the cells are mirrors) the audience table is the mirror of the rear table made from the data at the present launch angle (`AUDIENCE_MIRROR` in `make_table.py`; `--out FILE` writes a trial table without touching the robot's `LaunchGridData.java`); the old far-cell data of 2026-11-18 is not used, and an audience CSV from after the angle change replaces the mirrored spots near it and prints `MIRROR CHECK`. On the old-angle data the measured audience aim was 5.6 deg (sd 2.6) above the mirror's and the speed 16 ticks/s (sd 22) below it, which the new-angle near cell, with its aim trims near 0, may no longer show: one measured spot at Solo's launch place tells.

**Spot audit** (`tools/launchgrid/spot-audit.cmd`, `SpotAudit.java`, 2026-12-07, the user). For each launch spot in its blue-frame list (7 places, from [auto-pieces.md](auto-pieces.md) section 1: the three used by the autos that remain, Solo, Daryl and Blaser's Gambit, and four of programs deleted on 2026-12-07 that are kept as warnings, one of them, (50, 26.3), NO SHOT on today's table and MIRRORED on the mirrored one), what `LaunchGridMap.lookup` gives there (zone, speed, aim residual) and the corners of the triangle the place lies in, each MEASURED or SEEDED/ESTIMATED and GOOD or NO SHOT, with the distance to the nearest no-shot spot and to the nearest measured good spot. The verdict is MEASURED (all three corners measured good), MIRRORED (the audience cell since 2026-12-07: every corner is a rear-cell spot at the present angle, mirrored), SEEDED (a corner is from the old launch angle or estimated: a guess), NO SHOT, or OUTSIDE (the grid holds its nearest edge, as at the preload's start pose). `spot-audit.cmd spot CELL x y` audits one place and `around CELL x y radius` lists the table spots near it; run it after every regenerated table and before moving an auto's launch spot. On 2026-12-07 it showed the audience cell with 0 measured spots (21 seeded from the old angle) and Solo's audience spot (56, 36) inside a seeded triangle; with the mirrored table (`make_table.py --out`) that spot reads MIRRORED, 1426 ticks/s and +1.6 deg, against the seeded 1415 and +3.9 deg. `tools/logs/session-checklist.md` has the Launch Grid Tuner runs that measure it (the audience cell around (56, 36), and the start pose for the preload's speed) as Part 2 of the robot session.

## 6. Video tools

Match video analysis: align the robot log, the broadcast video and the official score on one match clock; read the on-screen score; detect hive tips and pollen landings; export a cycle dashboard; fetch official results from the FIRST events service. These consume logs and produce reports. Nothing on the robot depends on them. The scripts in `tools/video/`:

| Script | Does |
|---|---|
| `fetch_fim.py` | official match results of an event from the FIRST FTC Events API (the key comes from the environment, never written down), as `fim_scores.json` |
| `align_log.py` | the time offset between a robot log and a match clip, by correlating the logged robot speed with the motion in the picture |
| `calibrate_from_log.py`, `calibrate_views.py` | the field's corner marks in the picture: refined from the robot's logged path, and carried from the reference match to every other match |
| `overlay_ocr.py` (templates in `glyphs_fim2026/`) | reads the broadcast overlay (clock, scores, tip counters) from a clip |
| `hive_tips.py`, `pollen_landings.py`, `cell_count.py`, `frozen.py` | find the physical hive tips, the pollen landing in a cell, the estimated number resting in a cell, and the stretches where the broadcast picture is frozen |
| `fuse_match.py`, `event_log.py` | one match's log, video and score on one clock; the event log of a whole event |
| `export_dash.py`, `combine_dash.py` | the CSV files the cycle-analysis dashboard reads, for one event or all of them |
| `standalone_dash.py` | the dashboard as one offline HTML file (needs `tools/video/vendor/d3.min.js`). **Local: not in git** |

`tools/review/` (the Novi salvo review: a review page, the score analysis, the clips and a best-and-worst reel) is also local and not in git.

## 7. Vision tools

For the pollen camera prototype ([vision.md](vision.md)). All need only a JDK; none needs the robot or the camera.

| Tool | Does |
|---|---|
| Pollen camera check (`tools/vision/run-check.cmd`) | the geometry (round trips, signs, Limelight's own distance formula), the calibration plan's safety check and its clearance from the hive, where the pollen should appear at every viewpoint for five camera tilts, the fit finding a known mount again from made-up samples with noise, the delay fit; then the log reader's self test |
| Calibration report (`tools/vision/fit-log.cmd <bringup log>`) | from a Pollen Camera Calibration log: the three angles to enter and where the pollen really was, every look's error after the fit in the picture and on the floor, the pollen's reported size against how wide it should look, and from the turning test the camera's delay against the latency the camera reports. It runs the same fit class as the robot |

The report also prints the OTHER POLLEN IN VIEW (from the `CALBLOB` lines of 2026-12-06: field positions of every pollen the camera saw besides the calibration pollen). The report reads the log lines `CALMOUNT`, `CALDATA`, `CALBLOB` and the sample rows by their column names ([support-opmodes.md](support-opmodes.md) section 1.3): renaming one breaks it.

**Floor map from a log** (`tools/vision/map-log.cmd <auto log>`, 2026-12-06; [vision.md](vision.md) section 7.4): builds an auto's floor map again from the `MAPSETUP` and `MAPF` lines with the robot's own classes, prints the clusters (kind, position, about how many elements, size, long axis, pictures, viewpoint spread, times, place), checks them against the robot's own final `MAPC` lines, notes blobs that sit at one place in the picture whatever the robot does (parts of the robot), and draws the map on the field to `robot-logs/plots/floor-map/<day>_<log>.png`. `name=value` after the log changes a setting of the map or a value of the mount for that replay; `--at <seconds>` stops the replay there; `--out <file>` names the picture. `map-log.cmd --selftest` checks the map on a made-up field and drive and draws `build/visioncheck/floor-map-selftest.png`.
