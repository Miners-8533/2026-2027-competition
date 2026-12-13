# Mechanisms coordinator

The one object every opmode talks to for the intake, flywheel, pusher, ramp and both element counts. It owns the rules that involve more than one actuator. The actuators themselves are specified in [intake-and-ramp.md](intake-and-ramp.md), [flywheel.md](flywheel.md) and [pusher.md](pusher.md); the counts in [element-counting.md](element-counting.md).

## 1. Shape

- Built from whatever the hub configuration contains. A missing mechanism is simply absent and every rule skips it, so the coordinator works on a partly built robot.
- An opmode issues **commands** (requests), then calls **update** once per loop with the current pose. Update decides what each actuator does this loop, then updates each actuator. In an auto, update is the every-loop work of the action runner.
- **Stop all** is for the end of an opmode. It drops anything queued or running and switches the intake, flywheel and pusher off at once. It replaces the last update: an update after it could restart the intake or start a queued salvo.

**Per-opmode settings.**

| Setting | Competition TeleOp | Autos | Default |
|---|---|---|---|
| Intake always on | yes | yes | no |
| Flywheel stops after a salvo | no (runs from Start) | no (runs from Start) | yes, 0.5 s after |
| Target cell follows the pose | yes | no (each launch names its cell) | no |
| FULL actions allowed | only if `FULL_AUTO` is set in the code (it is false) | no | no |
| Launch grid on | yes (`setLaunchGrid(true)` at Start) | yes (Solo, Daryl and Blaser's Gambit switch it on from Start; the preload's speed comes from it too) | no |
| Jam retries | 2 | 1 | 2 |
| Ramp commanded at INIT | no | yes | yes |
| Flywheel position POLLEN commanded | at Start | at INIT | first update |
| CS5 held count at the first loop (only while CS5 is on; it is off since 2026-12-06 and nothing is saved or restored) | the last opmode's saved count, else 0 | 4, the preload | 0 |

## 2. Launch speed

Each update computes one **setpoint** for the flywheel.

1. **Target cell.** If "follows the pose" is on: the nearer of the alliance's two cells, switching only when the other cell is 6 in closer (so it does not flip-flop). Otherwise the cell the opmode set.
2. **Distance.** In order of priority: the backup mode's fixed distance; the Hive Dash's launch-spot distance while a dash runs; else the distance from the pose to the target cell.
3. **Setpoint.** Launch map speed for that distance plus the operator's **speed trim**.
4. **Launch grid** (only when allowed and switched on, never in backup mode): if the grid has a value for the spot, its speed plus the trim replaces the map's. During a dash the grid is looked up for the launch spot.
5. **Flywheel encoder lost:** the setpoint is the flywheel's base speed plus the trim, whatever the distance.
6. **A nectar load** (the load type of section 3.3, or a nectar element of a mixed salvo) adds the nectar delta to the pollen speed: the flat `NECTAR_SPEED_DELTA` (100 ticks/s), or, when the opmode calls `setNectarDeltaByDistance(true)` (the competition TeleOp since 2026-12-09 late, `TeleOpCompetition.NECTAR_DELTA_BY_DISTANCE`; in its run of 2026-12-10 01:47 hub clock, build 1f77514), `NECTAR_DELTA_A` 18.5 + `NECTAR_DELTA_PER_IN` 2.21 x the distance to the cell in inches, kept between `NECTAR_DELTA_MIN` 60 and `NECTAR_DELTA_MAX` 200 ([aiming.md](aiming.md) section 4.1). The autos keep the flat value.

Setting the dash distance at the start of a dash sends the flywheel straight to the speed it will need on arrival, instead of following the changing distance along the route and arriving above the launch band.

**The flywheel runs** while any of these holds: spin requested, a launch queued, a salvo running, or a stop pending. Otherwise its target is 0.

## 3. Launching a salvo

**Request.** A launch request is refused if the flywheel or pusher is missing or the pusher is faulted, and ignored if one is already queued or running. Otherwise:

- a running pusher check is aborted;
- a running reject is **cancelled** (this is the operator's way out of a jam in that direction);
- a reject waiting for an unlock is cancelled;
- the launch is **queued** and a 3 s timer starts (an eject has 6 s, `EJECT_TIMEOUT_SEC`). In the competition TeleOp the timer **restarts when the launch gate ends** (section 3.2), so the 3 s is counted from the end of the gate's wait, which can be up to 2.5 s after the request.

**Queued.** Each update while queued:

1. Send the flywheel to the setpoint.
2. The salvo starts when **all** hold: the flywheel is in the launch band (96 to 104 percent, filtered), the pusher is stopped (wherever it rests), and the flywheel position servo has finished travelling.
3. If the 3 s pass first, the launch is dropped with a notice that says which condition failed.

The first time a queued launch waits on the band, a log line says whether the speed is above or below it.

**Start of a salvo.**

- The pusher lock is released (the salvo sweeps from the lock position).
- The pusher starts its salvo.
- The **launched tally** grows by the number taken to be in the robot, at most 4. Since 2026-12-06 (`COUNT_BY_ENTRIES` false; in the TeleOp builds from 2026-12-07 22:16, hub clock) that is the slot count's count; from 2026-11-17 to 2026-12-06 it was the CS5 entry held count (ran in the practice TeleOps of 2026-11-17 and later). The `SALVO started` line writes both the entry count and the counter.
- The CS5 entry count, when CS5 is on, is reset to 0, which ends the entry FULL. The slot count follows the sensors as the arm sweeps.

**The band is checked once.** A salvo that has started is never interrupted by the flywheel speed.

**End of a salvo.** When the pusher is stopped again:

- the salvo counter increases (the TeleOp watches it to release the target lock);
- a log line records the lowest flywheel speed and where the arm settled;
- a pusher check is requested (section 6);
- if "stops after a salvo" is on, the flywheel stops 0.5 s later.

**A salvo that did not complete** (the pusher gave up on a jam or the timeout, or faulted): the entry count and the launched tally are put back as if nothing left the robot, plus whatever entered since. A robot that shows too many is launched or rejected again; that is safer than one that shows 0 while jammed and keeps collecting.

When the pusher **gave up**, the salvo still ends as a salvo: the salvo counter increases, the pusher check is asked for (and then skipped, because the pusher gave up) and the flywheel's stop is scheduled. When the pusher **faulted**, the salvo is dropped without any of these. A fault drops a running reject in the same way.

While a launch is queued or a salvo runs, and for 0.6 s after, the run log writes a row on every loop.

The subsections below are the competition TeleOp's additions of 2026-12-05 for a load of pollen and nectar. They need the load as [load.md](load.md) describes it. The autos and the tuners launch as above. All of it ran in the practice TeleOps of 2026-12-05 20:48 to 2026-12-06 01:00; none of it in a match.

### 3.1 The mixed salvo

A load that holds both pollen and nectar is launched by `MixedSalvo`: the arm stops where the kind changes, and the position servo and the speed follow each element ([flywheel.md](flywheel.md) section on the position servo; [pusher.md](pusher.md)). Any other load, and a mixed load the salvo refuses, goes out in one sweep. Switch: `MIXED_SALVO_ENABLED`; only an opmode that calls `setMixedSalvoAllowed` gets it.

A mixed salvo ends as failed, with the arm where it is and its elements taken to be still held, in three cases: the pusher faults; the flywheel reads under half its target for 0.12 s during a move (an element wedged in the wheel; not tested while the flywheel is in open loop or its encoder is lost, because the speed is not read then); or a move of the arm ends short of the predicted exit of its group's last element (2026-12-07, code review; in the TeleOp builds from 2026-12-07 22:16, hub clock; in the 229 group moves logged up to 2026-12-06 the arm ended 9.6 deg or more past that exit).

**Start held (2026-12-09, user; `requestLaunchHeld`; ran from 2026-12-09 19:01, hub clock, build 727b33f: 5 `LAUNCH START HELD` lines that day and 5 on 2026-12-10).** The TeleOp's launch pressed before the aim lock is aligned is queued with its start held: the gate, the servo, the flywheel's band and a mixed salvo's ready move go on, and the salvo starts only after `releaseLaunchStart` (the 3 s band timeout counts from the release); `cancelHeldLaunch` drops it (as a timed-out launch: a mixed load whose arm went to the ready angle is kept with the firm hold). Until the start the load stays open: if an element breaks the beam after the load was fixed, or a pollen decision meets the pollen-only flag's veto or a nectar in the tracker, the load is fixed again through the gate (`LAUNCH LOAD fixed again: ...`), and while held the gate also waits until the pollen-only flag is past WAIT (a just-entered element has been read). Why: in the mechanisms test `held-aim` a nectar that entered 0.4 s after the press was not yet read when the gate fixed PP, and the sweep went at the pollen settings (a flywheel jam on the robot); with the rule it went at the nectar settings. Log lines `LAUNCH START HELD ...`, `LAUNCH START released after T s: ...`, `LAUNCH dropped after T s held: ...`.

**Aim-wait approach (2026-12-09, user; `AIM_WAIT_APPROACH`; in the TeleOps of 2026-12-10 00:19 and 01:47, hub clock: three `AIM-WAIT APPROACH` lines).** While a held launch waits for the aim, an all-pollen load (the pollen-only fast launch) on a full track sends the arm forward from the HOLD to four pollen's launch-ready angle, 85 deg, the way the fast approach starts a salvo (`Pusher.startApproachOnly`: the boost power, handed back by the model, and a cut early by the coast so it rests at about 85, not past it, where the stack is carried forward and CS1 empties). Only on a full track: the intake is stopped there, so no element can arrive behind the forward arm (the reason the move for an aim lock alone was dropped on 2026-12-07). Aligned while the arm still moves: the move becomes the salvo without a stop (`Pusher.continueApproachAsSalvo`); aligned after it stopped: the salvo starts from 85 as from the old pre-ready angle (the fast approach is not used there). The tally keeps the load seen at the HOLD (`LAUNCHED 4`, not 3 when CS1 reads empty at 85). A dropped launch sends the arm back to the HOLD once it is still (`AIM-WAIT APPROACH return`); a load fixed again as mixed or nectar sends it back before its own start (`AIM-WAIT APPROACH undone`). The feed wheel runs at its ready-move power while the arm moves. Why: with the pre-ready move off a full pollen load starts at the HOLD, and its sweep took about 0.15 s longer than one from 85 (TeleOp of 2026-12-09 19:01, one salvo); 4 of that run's 6 presses came 0.18 to 0.56 s before ALIGNED. Mechanisms test scenarios `aim-early`, `aim-late`, `aim-drop` ([tools.md](tools.md) section 2.1). Log line `AIM-WAIT APPROACH: the all-pollen load ... goes from A to 85 deg past the HOLD while the lock turns`; the salvo's command line `salvo continues the aim-wait approach without a stop at A deg past HOLD (V deg/s)`.

### 3.1a Launch pieces for an auto (2026-12-10, Daryl)

Built for the Daryl auto ([autos.md](autos.md) section 4; [auto-pieces.md](auto-pieces.md) section 2.2). The competition TeleOp calls none of them. The partial salvo, the assumed load without its sensor check and the speed wait ran in Daryl's runs of 2026-12-10 (02:19 to 02:41 hub clock, builds b65b6cc to 822aeb2; the speed wait only at 02:41); everything else here is built, not run.

**The partial salvo** (`requestPartialLaunch(n)`, action `launchPartial(n)`; n 1 to 3). Launches the first n elements of a four-pollen load and leaves the rest at the front of the track, with the back of the track free for what comes in next. Refused (`PARTIAL SALVO refused (why)`) without the flywheel and a calibrated, unfaulted pusher, while a partial salvo already runs, or while a launch is queued or a salvo or reject runs. A running pusher check is aborted. The intake and the feed wheel go on as they are. Stages:

1. **Wait** for the flywheel's launch band, at most `PARTIAL_BAND_WAIT_SEC` 1.5 s (then it goes on and the log says NOT in the band), and for the pusher to be stopped. If the arm rests more than the HOLD tolerance (8 deg) PAST the HOLD and at most `REHOME_MAX_PAST_DEG` 130 deg past it, it is first moved back to the HOLD so the forward move counts from where the elements are (`PARTIAL SALVO: the arm rests ... back to the HOLD first`); farther than that, it logs and counts from the nearest HOLD. An arm resting short of the HOLD is left (the forward target, from the nearest HOLD, is right as it is), and so is an arm that a pollen ready move (below) sent ahead on purpose.
2. **Forward** to the n-th element's predicted exit plus `MixedSalvo.MARGIN_DEG` (15 deg), by the mixed salvo's arc model for four pollen (`MixedSalvo.predictedExitDeg`) and its fast move (500 deg/s, 1000 deg/s2, power 0.65). The move ends when it arrives or after `PARTIAL_MOVE_MAX_SEC` 2.0 s (`move TIMED OUT`).
3. **Back** to the HOLD it started from, the same fast move and time limit. Then the launched tally grows by n and `PARTIAL SALVO done` is logged.

The action `launchPartial(n)` finishes at the end of stage 2 (the elements are out); stage 3 runs while the auto drives on. `launchPartial(n, marginDeg)` finishes earlier, as soon as the arm is marginDeg past the n-th element's predicted exit (`isPartialOut`; Daryl 8 deg; log line `PARTIAL SALVO element n out: ...`), while the arm stops and goes back. While any stage runs the coordinator counts as busy (launch requests, rejects, the pusher check and the ready moves are refused or wait).

**The assumed load** (`setAssumedLoad(letters)`, `setAssumedLoad(letters, checkWithSensors)`). The next launch takes its load from the letters, first out first (for example `PPNN`), instead of from the track sensors. Used once; null clears it.

- From the moment it is set, in nectar mode, the load type (the flywheel speed and the position servo) follows its **first** element (`LOAD TYPE -> ... (the ASSUMED load ...)`), whatever the sensors read. Why: in the 02:24 run the nectar read during the swoop sent the flywheel to the nectar speed and the mixed salvo then waited about 0.7 s for it to come down.
- At the launch: letters of one kind are launched as one sweep at that kind's position and speed; a mixed load is launched as a mixed salvo in that order when mixed salvos are usable at that moment (`setMixedSalvoAllowed`, nectar mode, the servo configured; tested at the launch itself, so allowing it in the same loop as the request works), with the mixed salvo's fast move for its launch-ready move; otherwise `ASSUMED LOAD ... not used` is logged and the launch goes on as usual.
- **With the sensor check:** the track sensors are read once, just before the arm leaves the HOLD (at the early ready move below, or else at the launch), because the arm's own move disturbs them afterwards. A steady reading made only of pollen and nectar replaces the assumption (a mixed reading is launched in the order read, all pollen as a pollen sweep, all nectar as a nectar sweep); with no valid sensors, a changing reading, or an empty or unknown reading the assumption is kept. Log line `LOAD CHECK <when>: assumed ..., sensors read ... -> ...; the sensors AGREE | the sensors DISAGREE: their reading is used | ...: the ASSUMPTION is kept`.

**Early ready moves** (`requestAssumedReadyNow(why)`, `requestPollenReadyNow(readyDeg, why)`; both return false and log `EARLY LAUNCH READY refused` / `POLLEN LAUNCH READY refused` with the reason). Send the arm from the HOLD ahead of the launch, by the mixed salvo's fast move; the launch then finds the arm there. Refused unless the pusher is calibrated and not faulted, nothing else runs (no launch queued, salvo, reject, partial salvo or pusher check), the pusher is stopped, and the arm rests no more than `EARLY_READY_SHORT_TOL_DEG` 30 deg short of a HOLD and no more than `EARLY_READY_HOLD_TOL_DEG` 15 deg past it (the encoder re-home rests the arm short of the HOLD; the move targets an angle from the nearest HOLD).

- `requestAssumedReadyNow`: to the assumed mixed load's launch-ready angle (`MixedSalvo.launchReadyDeg`); it makes the sensor check first. Refused without an assumed mixed load.
- `requestPollenReadyNow(readyDeg)`: to readyDeg past the HOLD for an all-pollen salvo (Daryl 110 deg, about 15 deg short of where the arm first touched a four-pollen stack, 125 to 138 deg in the ready moves of 2026-12-07; NaN gives the four-pollen launch-ready angle, 85; Daryl's preload 141, `Pusher.LAUNCH_READY_DEG`, at Start). Refused when the track reads a nectar. The plain salvo then sweeps from there, and a partial salvo starts from there without going back to the HOLD.

The auto decides when to call them (`DuoKit.readyWhenClose`, as late as the predicted salvo start allows).

**The next launch's speed wait and approach** (`setNextLaunchWithin(ticksBelow)`, `setNextLaunchApproach()`). One-shot settings for the next launch; both are cleared when a salvo starts and when a launch is dropped.

- *Within:* the launch is released only when the filtered speed is also within ticksBelow of the setpoint (Daryl's preload 15), for at most `NEXT_LAUNCH_WITHIN_MAX_SEC` 2.0 s from the request; after that the band alone decides, so the launch is never dropped by it. Log lines `LAUNCH SPEED for the next launch: ...`, then `LAUNCH SPEED met: ...` or `LAUNCH SPEED NOT met, released by the cap: ...`. Why: Daryl's preload started at the band's bottom edge while the flywheel was still spinning up (1352 of 1396 ticks/s) and 2 of 4 missed.
- *Approach:* while the launch waits for the flywheel, an all-pollen load resting at the HOLD sends the arm to the launch-ready angle (`Pusher.LAUNCH_READY_DEG`, 141) by the plain position move, and the salvo sweeps from there once the move is done (`LAUNCH APPROACH: ...`). Nothing happens for a nectar or mixed load. Why: the arm sat at the HOLD for 1.18 s of spin-up and then swept 408 deg in 1.24 s.

**Early release** (`isLastElementOut(marginDeg)`, action `launchUntilOut(marginDeg)`). True while a salvo runs and the arm has passed the rearmost element's predicted exit plus the margin, counted from the HOLD the salvo started from: `MixedSalvo.C_POLLEN_DEG` 358.1 or, for a mixed load ending in a nectar, `C_NECTAR_DEG` 340.2, plus `OFFSET_DEG` -20, plus the margin (with Daryl's 15: 353 deg for a pollen, 335 for a nectar). One log line, `SALVO last element out: ...`. The action launches as the launch action does and finishes at that moment, so the auto moves on while the arm finishes its sweep; a launch that never starts or stops short ends as the launch action does. It ends early only for a salvo it started itself (a salvo still finishing from an earlier early release is not counted).

**The pusher check after a salvo, on or off** (`setPusherCheckAfterSalvo(on)`; true by default, the TeleOp never changes it). Off: no check is requested after a salvo and the arm is re-homed by the encoder instead (section 6). Daryl turns it off at INIT for the whole auto (`DuoAutos.D2_PUSHER_CHECK` false).

### 3.2 The launch gate

A launch request does not fix the load at once. It waits until the load tracker's count has settled and every element is firm, and only then decides the load type, the servo position, the speed and whether it is a mixed salvo.

- It waits at most `LAUNCH_GATE_MAX_SEC` 0.8 s, counted only while the tracker is not frozen by an arm move, and `LAUNCH_GATE_HARD_SEC` 2.5 s in all.
- **Safe choice.** When the load is not launched as a mixed salvo (the count did not settle, the salvo refused, or the tracker and the sensors disagree) and any nectar was seen, the one sweep uses the NECTAR position and speed.
- Why: the 20:48 run of 2026-12-05 launched 0.1 to 0.6 s after elements arrived, sent a nectar at the pollen position twice (two flywheel jams) and two mixed loads as all nectar.
- When the gate ends the launch timer restarts (section 3), so the wait for the flywheel's band still has its full 3 s.
- Every launch writes a `LAUNCH SUMMARY` line with the load, the gate wait and whether the tracker and the sensors agreed. Switch: `LAUNCH_GATE_ENABLED`.

### 3.2a Pollen-only fast launch (2026-12-09, user; ran from 2026-12-09 19:01, hub clock, build 727b33f)

Pollen only is the common load, and for it the count does not matter: a one-kind sweep launches 1 to 4 the same way. So a separate flag (`PollenOnlyFlag`) answers one question all the time, from every raw read of CS1 to CS4 (ElementCounter's raw slot: no presence debounce, no tracker): is everything held pollen?

- **The rule.** A read is pollen evidence, not-pollen evidence (red or blue nectar, other), empty, or no evidence: CS4 reading the arm, a sensor within `ARM_GUARD_DEG` 25 deg of the arm's face, or a read whose colour shift from that sensor's empty track is under `FAINT_FLOOR` 0.07 (an element's edge). `VETO_READS` 2 not-pollen reads in a row on one sensor LATCH a veto until the load has left (a completed salvo; a salvo that gave up or a failed mixed salvo keeps it). An empty track does not clear it: a nectar can sit between two sensors and the track read empty (TeleOp 2026-12-08 19:25). ALL-POLLEN: no veto, some sensor's last evidence is pollen, and after a beam break block CS1 has read the new element twice (or `FRESH_TIMEOUT_SEC` 0.6 s passed with every sensor read since); otherwise NOTHING or WAIT.
- **The launch.** With `Mechanisms.POLLEN_ONLY_FAST`, ALL-POLLEN at the request (or at any moment while the gate waits) ends the gate: one sweep at the pollen position and speed, no mixed salvo, no carried load, no count. Any other answer goes through the gate (section 3.2) as before. The competition TeleOp only (the gate's opmodes); an eject and an operator count override never use it.
- **Why.** In the TeleOps of 2026-12-08 evening, 60 of 173 all-pollen one-sweep salvos waited more than 0.3 s in the gate (56 s in all, the 90th percentile 1.08 s), mostly the count settling three against four after the pre-ready move.
- **Tested first on the PC.** Replay (`tools/logs/pollen_flag_replay.py`, [tools.md](tools.md) section 4.3), 321 launches of 2026-12-07/08 judged by the CS4 sweep check: 215 of 219 pollen-only loads ALL-POLLEN (the other 4 single faint pollens: NOTHING), 0 of 84 loads with a nectar, no false veto; the same with the latch cleared only at a salvo's end. In the mechanisms test (`load4-fire`) the salvo starts 0.04 s after the press; in `mixed-fire` CS2's two red reads veto and the mixed salvo runs as before.
- **Fast approach (`POLLEN_FAST_APPROACH`, 2026-12-09, user; ran from 2026-12-09 19:01, hub clock).** The sweep of a pollen-only fast launch starts with the arm at `Pusher.APPROACH_BOOST_POWER` 0.65 up to four pollen's launch-ready angle (`MixedSalvo.launchReadyDeg` of PPPP, 85 deg) and then sweeps at the usual power: no all-pollen load reaches further back, so no count is needed. The hand-back is predicted from the pusher model ([pusher.md](pusher.md) section 3). It saves about 0.06 to 0.15 s to the first exit when the arm starts at the HOLD (70 of the 173 all-pollen salvos of 2026-12-08 evening; the other 103 started at the pre-ready angle and gain nothing). The sweep speed itself is unchanged (the user, 2026-12-09: a faster salvo rate needs a test, and a slower one is being considered). A carried load (`CARRY_LOAD_AT_READY`) is still taken for the tally and the summary on this path.
- **Log.** `POLLEN FLAG <state> (<why>) | stack ...` at every change (not during a salvo); `POLLEN ONLY at the press` or `after N s of the launch gate`; the `LAUNCH SUMMARY` gains `pollen-only flag at the press <state>` for every launch, and a fast one shows `POLLEN-ONLY FAST (no gate)` in place of the gate's check. Switches: `Mechanisms.POLLEN_ONLY_FAST`, `PollenOnlyFlag.ENABLED`.
- **The empty press guard (2026-12-10, built, not run).** The flag also counts its element reads since the last reset (`elementReads()`: pollen or not, clear of the arm, above the faint floor). With the beam break count at the salvo's start and the clean end of the salvo, it answers `emptyPressRefusal()`: the TeleOp ignores a launch press within 1.0 s of the salvo when nothing entered and no sensor saw an element ([teleop.md](teleop.md) section on the driver's A). Switches: `Mechanisms.EMPTY_PRESS_GUARD`, `EMPTY_PRESS_WINDOW_SEC`; `setEmptyPressGuardAllowed` (the competition TeleOp only).

### 3.3 The load type, and getting ready before the request

- **The load type** (the servo position and the speed) changes only when the load is confident: the tracker is firm and has an element, and the track is full or an aim lock is held (the driver's target lock, a Hive Dash). A launch request still fixes it at the gate. Before, it followed every flicker (113 servo moves in the 20:48 run). Switch: `LOAD_TYPE_CONFIDENT_ONLY`.
- **Pre-ready: OFF since 2026-12-09 (the user; `PRE_READY_ENABLED` false; in the TeleOps of 2026-12-10 00:19 and 01:47, hub clock, which have no pre-ready line).** The arm stays at the HOLD on a full track. In the TeleOp of 2026-12-09 19:01 two of three full four-pollen salvos were asked during the pre-ready move (about 1.1 s, 0.3 s of it settling at 85 deg) and started 0.81 and 0.84 s after the press, against 0.19 s for one from the HOLD with the fast approach (its sweep about 0.15 s longer). A full pollen load now launches from the HOLD with the fast approach; a mixed load makes its launch-ready move after the request (`READY_MOVE_ENABLED`), overlapped with the aim when the start is held. The full hold at ready and the carried load below no longer come into play while it is off. What follows is the move as it was.
- **Pre-ready (as built 2026-12-05).** When the load is confident and the track is full, the arm goes by itself to the load's launch-ready angle (the first element's predicted exit less 30 deg, at most 141 deg past the HOLD), so the salvo starts with the first element nearly at the flywheel. It goes back to the HOLD `PRE_READY_RELEASE_SEC` 0.6 s after the condition ends, counted from the arm's arrival. Switch: `PRE_READY_ENABLED`. **Ready angle cap (2026-12-07 22:52, `MixedSalvo.READY_MAX_DEG` 85; in the TeleOp builds from 2026-12-07 23:15, hub clock):** the pre-ready moves to 77 to 88 deg left the stack unchanged; the move of a four-pollen load to 106 deg (exit 176 less 70) made the stack read 3 as soon as the arm got there (CS1, at about 106 deg, went empty), the arm was sent back by the release, and the 4th read again. The angle is now at most 85. **Full hold at ready (2026-12-08 late, user; `FULL_HOLD_AT_READY`; ran from 2026-12-08 02:13, hub clock, `FULL HOLD` lines in that day's logs; not reached while pre-ready is off, from 2026-12-10):** at 85 deg the same loop ran in the TeleOp of 2026-12-08 02:01 with the feed wheel standing still (9 times in a row, every 3.3 s, from 35 s to the end: the move carried the stack forward, the 4th pollen left CS1, the load read PPP, full ended, the intake ran again, the release sent the arm back, the pollen was under CS1 again, full again; 8 times at 01:34 and 4 at 23:15 the night before, when the turning wheel often carried the pollen along). Now once full and with the arm at (or on its way to) the ready position, full stays decided with the load it had (and the pre-ready keeps that load's ready angle) until a launch is asked for, a salvo, a reject, the operator's outtake or a load keeper's clear, the arm leaves for another job, or the track reads `FULL_HOLD_DROP` (2) fewer than it held. Log lines `FULL HOLD AT READY` and `FULL HOLD AT READY over: <why>`. It ran in the TeleOp of 2026-12-08 02:13 (b4bb324): no loop (the arm went to the ready position once per full load and stayed until the launch). The count lags the letters while the arm moves (it read 0 and 2 of 4 for a loop at a time), so since that night the drop must last `FULL_HOLD_DROP_SEC` 0.5 s with the arm still (in the TeleOp builds from 2026-12-08 02:27, hub clock). **Load carried through the ready move (2026-12-08, user; `CARRY_LOAD_AT_READY`; ran from 2026-12-08 18:46, hub clock: 89 `LOAD CARRIED` lines that day):** the full hold kept full, but everything else still took the reading at the ready angle: in the TeleOp of 2026-12-08 02:27 all eight four-pollen loads read PPPP at the HOLD, the move took the 4th off CS1, and the screen, the FULL warning, the launch gate and the tally said 3 (`LAUNCHED 3`), while the beam thread counted 4 and the exit check ([tools.md](tools.md) section 4.2) found four exits. Now the load held when the full hold began (the tracker's answer before the move) is carried: when the tracker reads that load less one back element (fewer than `FULL_HOLD_DROP`, the front ones the same), it is the load of the launch gate (so a mixed load keeps its back element in the plan: PPPN read PPP would have gone out as a pollen sweep), the salvo's `LAUNCHED` tally and `LAUNCH SUMMARY` load, the driver's count, and the FULL warning's count; any other reading is believed as before. It ends with the launch it goes into, or with the hold when no launch takes it. Log lines `LOAD CARRIED: the tracker reads ... ; the load held before the move, ..., is the load of this launch` and `LOAD NOT CARRIED` (the reading differs otherwise). Mechanisms test scenario `ready-carry` ([tools.md](tools.md) section 2.1).
- **Ready recheck (user, 2026-12-13 after Q57; `RECHECK_AFTER_READY`, on; the competition TeleOp only, `setReadyRecheckAllowed`; built, not run).** At the HOLD rest (-25 deg) CS4 sees the arm, so an element under it is not counted: in Q57 salvo 10 the load PPNN was planned as PNN (CS4 read A) and the 2nd pollen went out at the nectar settings; the sensors read RRPP once the arm reached 85 deg. Now, once the arm has settled at the launch-ready angle of a mixed load fixed at the press (not an assumed load), the track is read until `sensedLetters` is the same `RECHECK_STEADY_LOOPS` 3 loops in a row (at most `RECHECK_MAX_SEC` 0.3 s; the salvo waits). More elements, all definite (P/N) and still mixed: the salvo is re-planned from the new reading. Same count, fewer (the arm can cover one), a ? or arm letter, one kind only, or no steady reading: the plan stays. Log line `READY RECHECK ...: planned X, now reads Y ...: <decision>`. In 102 TeleOp loads from 2026-12-10 to 12-13 two had more held than planned with CS4 = arm at the press, both in Q57; the replay re-plans both right (PNN -> PPNN, NP -> NPP), the reading already steady when the arm arrived.
  - **Not for an aim lock alone (the user, 2026-12-07; `PRE_READY_ON_AIM_LOCK` false, true brings it back).** The intake runs on during an aim lock, and an element that arrives while the arm is forward ends up behind the arm: it missed the salvo and went alone with the next one (2026-12-05 22:00, launches 4 and 5, 11 and 12). On a full track the intake is stopped, so nothing can arrive.
  - **What it costs:** only a mixed salvo makes a ready move. In the four TeleOp logs of 2026-12-05 and 12-06 a mixed salvo asked with the arm already at its ready angle started a median 0.67 s after the request (14 launches), one asked with the arm at the HOLD or the nectar wait 1.62 s (5 launches, four of them 1.0 to 1.2 s on the move). Of the 24 launches with the arm already forward 11 were full; 6 of the other 13 were mixed and now pay that second. Built 2026-12-07, not run on the robot.
- **Launch-ready move at the request.** A mixed load that was not pre-readied makes the same move while the launch waits for the flywheel. Switch: `READY_MOVE_ENABLED`.
- "Full" here is the "full now" answer of [load.md](load.md) section 5.4.

### 3.4 The firm HOLD

After a mixed salvo that finished, and after a pusher check, the arm goes back to the nearest HOLD and tries again, up to `FIRM_HOLD_TRIES` 3 times, until it rests within `FIRM_HOLD_TOL_DEG` 2.0 of it. Switch: `FIRM_HOLD_ENABLED`.

**What starts it** (only with the load keeper, that is the competition TeleOp): a mixed salvo that did not fail (an ordinary one-sweep salvo only with `FIRM_HOLD_AFTER_EVERY_SALVO`, false) and the pusher did not give up or fault, with no lock wanted and no launch queued; a pusher check that left the arm more than `FIRM_HOLD_TOL_DEG` from a HOLD with the track empty (`FIRM_HOLD_AFTER_CHECK`); and a launch dropped on its timeout after the arm had gone to the launch-ready angle. After a salvo the pusher check, when it is on, follows the firm HOLD. **What ends it early:** a launch queued, a reject started, the operator's outtake, or a pusher fault (`FIRM HOLD dropped: ...`).

### 3.5 The eject

The operator's left bumper + A ([teleop.md](teleop.md)) empties the track as one full sweep at the nectar position and the nectar speed, whatever the sensors read, so the robot does not have to drive backward for a reject.

- It is never held back by the flywheel: with the flywheel lost, in open loop or given up on a jam it goes at once; otherwise it waits for the launch band at most `EJECT_SPINUP_MAX_SEC` 1.5 s.
- Refused without nectar mode, the launch map or the position servo.

### 3.6 Flywheel jam recovery

A flywheel driven at full power that reads under `FLY_JAM_SPEED` 150 ticks/s for `FLY_JAM_DETECT_SEC` 0.30 s, just after it was at speed, and whose motor draws `FLY_JAM_MIN_AMPS` 6.0 A or more, has an element wedged in it. The current condition (2026-12-07, code review; in the TeleOp builds from 2026-12-07 22:16, hub clock) keeps a wheel that still spins with an encoder that has stopped reading from being reversed: that wheel draws little and is left to the flywheel's encoder-lost test. The four jams in the logs of 2026-12-05 drew 9.0 to 10.3 A once stopped. The salvo stops, and since 2026-12-07 (in the TeleOp builds from 2026-12-07 22:51, hub clock) the arm first backs `FLY_JAM_ARM_BACKOFF_DEG` 40 off from where it pressed (only when it is 20 deg or more past the HOLD, counted round the turn: in that run the arm stood at 229 deg, which reads -131 from the nearest HOLD, so the first version did not back off at all; fixed the same night, in the TeleOp builds from 2026-12-07 23:15), while the wheel coasts `FLY_JAM_COAST_SEC` 0.8 s; then the wheel reverses (`FLY_JAM_REVERSE_POWER` -0.60 for 0.7 s; it was -0.35 for 0.5 s). If the speed is not back after `FLY_JAM_VERIFY_SEC` (2.5 s since the run of 2026-12-07 22:52; 0.9 s before, too short: the wheel was freed by the first reverse, which spun it backward to -340, and was still at 480 to 660 ticks/s 0.9 s later, so two tries and "not cleared" were declared on a free wheel and the next launch spun it up normally) there is one stronger try (1.6 times, limited to -1), then a notice, and the wheel is held OFF (`Flywheel.setJamHold`: power 0, not ready, no encoder-lost test) until a reject, an eject or a launch ends the hold and the jam is judged again. Why (TeleOp 2026-12-07 22:36): the arm stayed pressed at 250 deg while two reverses of -0.35 and -0.56 could not turn the wheel (3.5 to 5.6 A, a stall is 9 to 10 A), and the not-cleared wheel was then driven at full power again, read as ENCODER LOST and run open loop at 0.40 on a wheel that was only jammed. After a jam is freed, the elements the salvo did not launch go out by an automatic eject (`FLY_JAM_AUTO_EJECT`). The reverse direction and strength were guesses. In the logs of 2026-12-05 they freed two jams at the first try (the 21:29 TeleOp; each was followed by the automatic eject, whose sweep ran to its end with 2 and 3 elements held) and did not free the other two after both tries (the 21:57 TeleOp: the speed stayed at 0, the notice came up).

**No reverse (2026-12-08 late, user; `FLY_JAM_NO_REVERSE`; in the TeleOp builds from 2026-12-08 02:27, hub clock):** the first try moves the flywheel position servo to NECTAR (the wider gap) and backs the arm off `FLY_JAM_ARM_BACKOFF_DEG` 40, and the wheel stays driven at its speed: no coast and no reverse, so no time is lost spinning down and back up. Cleared when the speed is back to half the setpoint within `FLY_JAM_NO_REVERSE_VERIFY_SEC` 1.5 s (the servo is held at NECTAR until then; the automatic eject at NECTAR follows when something is held). Not cleared: the second try is the reverse release (coast, then 1.6 times `FLY_JAM_REVERSE_POWER`), then the hold OFF as before. Why: the jam at 184 s in the TeleOp of 2026-12-08 02:13 (an NNPP mixed salvo, group 2 at POLLEN) took 2.6 s from the jam to cleared with the reverse, the wheel coming back from -360 ticks/s. Log lines `FLYWHEEL JAM release (try 1 of 2): the flywheel servo goes to NECTAR ...` and `FLYWHEEL JAM CLEARED after 1 try(ies) (the servo at NECTAR and the arm backed off, no reverse), <s> s after the release began`.

## 4. Reject

A reject is a pusher reverse together with an intake outtake.

- A running pusher check is aborted.
- If the pusher is locked or locking: unlock first, cancel any queued launch, and start the reject by itself when the unlock finishes.
- A queued launch or a running salvo is **cancelled** by a reject (the operator's way out of a jam).
- The intake runs OUT for the whole reject move.
- When the pusher stops, the reject is done and the CS5 entry count (when CS5 is on) is reset.

## 5. Intake

The intake mode is decided fresh each update. Later rules override earlier ones.

**With "intake always on" (TeleOp and autos).**

1. IN.
2. During the FULL sequence (section 7, TeleOp with FULL AUTO only): whatever the sequence says.
3. OUT while a reject runs or the manual outtake is held.
4. IN if an auto has forced the intake in (section 9), unless rule 3 applies.
5. OFF during an operator calibration sweep of the pusher.
6. In the competition TeleOp (the load keeper, [load.md](load.md) section 5.3): OFF while the track is full by width, unless the operator holds the intake in or an auto forces it; and during an automatic clear the keeper sets the intake and the feed wheel.

**Without it (the default, used by some test opmodes).**

1. IN if the intake was requested or the ramp is deployed.
2. A full robot stops it, clears the request and raises a notice. Full here is the confirmed answer of section 7.1 (from 2026-12-07; all four track sensors lit on 2026-12-06; by the CS5 entry count before).
3. OUT while a reject runs or the manual outtake is held.
4. OFF while the pusher is locked or locking.
5. OFF during a calibration sweep.

**Manual load control** (`setManualLoadControl(true)`: the competition TeleOp since 2026-12-09 late, and the Solo, Solo Hat Trick and Daryl autos since 2026-12-10; [teleop.md](teleop.md) section 7.1). The load keeper does nothing (rule 6 above does not apply), there is no fifth-element outtake and no pre-ready move, and the feed wheel runs forward exactly while the intake runs IN and stands still otherwise. In an auto the caller also makes no launch-ready request, so the arm rests at HOLD until a salvo.

**The intake kick** (`scheduleIntakeKick(afterSec, sec, power, checkSec, label)`, 2026-12-10; ran in Solo 01:27 and 01:52 and in Daryl 02:19 to 02:41, hub clock). After afterSec the intake runs OUT at the given power (`Intake.setOutPowerOverride`; the garden jam kick uses -1.0, full speed) for sec seconds, then IN again, whatever the intake rules above say; under manual load control the feed wheel stands still during it. Log lines `INTAKE KICK scheduled`, `start`, `end` and, checkSec after the end, `after`, each with the intake current and what is held. Used by the garden jam kick of Solo and Daryl (0.5 s after the slide, 0.10 s; [auto-pieces.md](auto-pieces.md) section 2.3).

Every change of mode is logged. The stretches during which the intake ran OUT are remembered so that elements leaving past CS5 are not counted as entries (CS5 is off since 2026-12-06).

**The feed wheel** (`FeedWheel`, a continuous-rotation servo under CS1; built by the coordinator since 2026-12-05 in every opmode that uses it, unless `FeedWheel.FEED_WHEEL_PRESENT` is false or the servo is not configured). After the intake mode is decided, the coordinator drives it each loop: toward the hold at `FeedWheel.POWER` (0.9 of full speed since 2026-12-08; 0.5 on the old pulse range before, the same speed) whenever the intake is not OUT (also while the intake is OFF: `RUN_WHEN_INTAKE_STOPPED`, and through a locked pusher: `STOP_WHEN_PUSHER_LOCKED` false), and backward at half of that (`OUT_FRACTION` 0.5) while the intake is OUT. Two things override it: during an automatic clear the load keeper sets it (backward, then stopped), and `setFeedWheelEnabled(false)` stops it (the Intake Count Study's D-pad). **It stands still while the track is full** (`FEED_WHEEL_STOPS_WHEN_FULL`, 2026-12-07, user; ran from 2026-12-07 22:51, hub clock; not in force under manual load control, which the TeleOp has had on since 2026-12-10): the one rule for full (`isFullNow`) or the load keeper's width stop, latched until the track has not been full for `FEED_WHEEL_FULL_RELEASE_SEC` 1.0 s; it stands still while the intake is OUT too (a reversing wheel would pull the load out). Why: on a full stack of four the wheel squeezed the first element partway up the feed ramp until it touched the flywheel and launched by itself (TeleOp 2026-12-07 22:36 and the next run). **Since 2026-12-08 (user; in the TeleOp build of 2026-12-08 01:34, hub clock) it runs gently instead of standing still**: toward the hold at `FeedWheel.FULL_POWER` 0.05 while full (0 = stand still; 0.25 ran in the 01:34 TeleOp of 2026-12-08 and was still too hard, 0.10 ran in the Solo autos of 01:47 and 01:50 and the user wanted it slower), and with `FEED_WHEEL_FULL_UNTIL_LAUNCH` it stays gentle until the load leaves (a salvo, a reject, the operator's outtake, a keeper's clear, or the track empty for 1.0 s), not when the full reading drops (the arm's ready move to about 84 deg made CS1 read empty and the wheel ran at full power again 8 times in 150 s). The servo's pulse range is set to 1000 to 2000 us (`PWM_MIN_US`, `PWM_MAX_US`; goBILDA's continuous range for the Super Speed), so a power is the fraction of full speed; `POWER` became 0.9 for the same speed as the old 0.5 on the SDK's 600 to 2400 us, a forward bias that keeps the stack together without pushing the first element up the ramp; still stopped while the intake is OUT and during the fifth-element outtake. Why: standing still, one element stayed at CS1 behind a four-pollen sweep in 10 of 41 and 9 of 16 such salvos in the 2026-12-08 tuner runs (none in about 24 earlier ones). **Later the same day (user; in the TeleOp build of 2026-12-08 02:01, hub clock): stopped when full, slow only for the ready move** (`FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE`, true): during the full-track hold the wheel stands still, and runs at `FULL_POWER` 0.05 only while the arm moves forward to a ready position (the pre-ready move or a launch's ready move); the hold ends when a salvo starts, so the sweep has the wheel at its normal speed (standing still into the sweep is what left a pollen at CS1). False: slow for the whole hold. **Full speed in the ready move (2026-12-08 late, user; `FeedWheel.READY_MOVE_POWER` 0.9; ran from 2026-12-08 02:27, hub clock: `FEED WHEEL ready move` lines that day):** at 0.05 the move to the ready angle pushed the last pollen of a four-pollen load back out into the intake at 02:13 (37.9 s; the user watched it), it came back in behind the arm, the salvo launched three and the operator launched the fourth by itself. The wheel now runs at the normal speed during the forward move and stands still again when the move ends (before 2026-12-07, when the wheel ran all the time, none of about 24 four-pollen salvos left one behind). Log lines `FEED WHEEL at 0.90: the arm moves to the ready position` and `FEED WHEEL ready move over`. **The wheel follows the intake (2026-12-08 late, user; `FEED_WHEEL_RUNS_WITH_INTAKE`; in the TeleOp builds from 2026-12-08 02:13, hub clock):** the hold also ends when the intake runs IN on a track that is not full, so the intake and the wheel go by the same full (at 02:01 the intake ran again 8 times while the wheel was still held; log line `FEED WHEEL runs again: the track is not full and the intake runs in`). Log lines `FEED WHEEL stands still: the track is full, slow at 0.05 only while the arm moves to the ready position`, `FEED WHEEL slow at 0.05: the arm moves to the ready position`, `FEED WHEEL slow move over` and `FEED WHEEL runs again`. **The fifth element** (`BEAM_FIFTH_OUTTAKE_ENABLED`, 2026-12-07, user; in the TeleOp builds from 2026-12-07 23:15, hub clock; not acted on under manual load control, on in the TeleOp since 2026-12-10; TeleOp only): with the track full (the same rule) for `BEAM_FIFTH_SETTLE_SEC` 0.6 s and nothing else going on (no salvo, launch, reject, clear, arm move, or the operator's intake or outtake), a pass of the beam break (the beam thread's merged count rises) or a block of `BEAM_FIFTH_BLOCK_MS` 150 ms is a fifth element. The intake runs OUT, with the feed wheel standing still, until the beam has been clear `BEAM_FIFTH_CLEAR_SEC` 0.25 s (at least 0.5 s, at most 1.5 s); a cooldown of 0.5 s follows. Log lines `FIFTH ELEMENT #n` and `FIFTH ELEMENT OUT done`. Separate from the CS5-based `clearingFifth` of the FULL actions (off with CS5) and from the load keeper's clear of a fourth element that does not fit. It has no feedback and the coordinator does not read it. It ran in six TeleOp logs of 2026-12-05 and 12-06 and in the bring-up opmodes, not in an auto (hardware: [robot_design/mechanisms.md](../robot_design/mechanisms.md)).

## 6. Automatic pusher check

**When it is wanted.**

- After every finished salvo, unless the opmode has switched that off (`setPusherCheckAfterSalvo(false)`, section 3.1a: the Daryl auto, for the whole auto; built 2026-12-10, not run). The arm is then re-homed by the encoder as after a skipped check, below.
- Once after the first update of an opmode, if the pusher's zero has not been verified since it was assumed (a power cycle, an install, or a zero set by hand).

**When it starts.** Within 2 s of being wanted, as soon as all hold: nothing else is busy (no launch queued, salvo, reject, manual outtake or counter override), the CS1 to CS4 count reads 0, the pusher is stopped, and 0.4 s have passed. Otherwise it is skipped with a log line that says why. It is also skipped if the pusher gave up on its last move.

**While it runs.**

- Anything busy, or an element appearing in the count, aborts it.
- CS4's reading is kept out of the element count; during a sweep all four sensors are (the arm passes each).
- For 0.8 s after it ends the sensors stay out of the count.

**Warnings.** "Zero not verified yet" until a check succeeds; "zero uncertain" after a check ends LOST.

**Operator calibration sweep.** Refused, with a notice saying why, unless the counter reads and holds nothing, nothing is busy, and the intake is not requested and the ramp not deployed. Pressing it again while it runs stops it. The intake is held off until it ends.

> In the always-on TeleOp the track rarely reads empty right after a salvo, so in practice the automatic check is often skipped and the arm rests 40 to 60 deg past HOLD between salvos.

**Re-home after a skipped check (2026-11-19; `REHOME_AFTER_SKIPPED_CHECK`, true).** When the check after a salvo is skipped because the track did not read empty within its 2.0 s, and the arm rests more than the HOLD tolerance (8 deg) and at most 130 deg (`REHOME_MAX_PAST_DEG`) past a HOLD, the arm is reversed to that HOLD by the encoder, so that the intake keeps its room. It is the same reverse-only seek as unlocking the lock, at 0.25 power, and it needs the robot idle and no lock wanted. It is never done forward (that would sweep the elements into the flywheel) and never from farther than the limit (a reverse that far could push elements out; a log line says so). A queued launch, a salvo, a reject, a manual outtake, a pusher fault or a launch-ready request stops it. Log lines: `PUSHER RE-HOME: the check was skipped and the arm rests <deg> past HOLD ...`, `PUSHER RE-HOME done: the arm is <deg> past HOLD`, `PUSHER RE-HOME stopped: <why>`, `PUSHER RE-HOME not done: ...`. The same re-home follows a salvo while the pusher check is switched off ([pusher.md](pusher.md)).

> At the Novi Qualifier (2026-11-21) the check after a salvo was skipped every time, in every match: a stale CS3 baseline kept the track from reading empty ([element-counting.md](element-counting.md) section 1.6). The re-home ran each time (3 to 4 times in an auto, 6 to 13 in a TeleOp). In the last match's auto the arm rested 46 to 52 deg past HOLD and ended 6 to 11 deg behind HOLD about 0.35 s after the re-home began. A check ran and passed only three times all day in a match, once each in the TeleOps of Q17, M10 and M11.

## 7. FULL and the pusher lock

### 7.1 Declaring FULL

**The definition (the user, 2026-12-06): the robot is full when one more pollen would not fit.** It is not "four elements": NPN and NNN are full with three. The definition, its numbers and its users are in [load.md](load.md).

**As built (2026-12-07; in the TeleOp builds from 2026-12-07 22:16, hub clock) it is one rule with two answers** ([load.md](load.md) section 5.4; switch `FULL_BY_FIT`):

| Answer | Decides |
|---|---|
| full now (`isFullNow`): the rule holds on the steady load | the intake stop in the TeleOp, the pre-ready move and the load type (section 3.3), `N HELD` in green on the screen |
| full, confirmed (`isFull`): it has held for `FULL_CONFIRM_SEC` 1.0 s, with the arm still where the load tracker runs (an arm move restarts it, `FULL_RECONFIRM_AFTER_ARM_MOVE`) | the "Full" warning, the end of a gather in an auto, the intake stop without "intake always on" (section 5), the lock when full (off) |

The confirmed answer lets go only after the rule has stopped holding for `FULL_RELEASE_SEC` 0.3 s, so a flicker shorter than that does not restart the 1.0 s. With `FULL_BY_FIT` false the old rules come back: all four track sensors lit (`isFull`), or the width (the load keeper's stop).

**Until 2026-12-06** the robot was FULL when 4 elements had entered by the CS5 entry count since the track was last emptied, and the track sensors played no part. CS5 is switched off ([element-counting.md](element-counting.md)), so that FULL is never declared now, and what was built on it does not run: the FULL sequence of section 7.2, the TeleOp's auto-launch when FULL, and the lock when FULL. The competition TeleOp did not act on it either (`FULL_AUTO` false).

### 7.2 The FULL sequence (TeleOp, FULL AUTO)

**Not in use:** it starts from the CS5 entry FULL, which is never declared while CS5 is off (section 7.1). Kept as the record of what was built.

| Step | Intake | Pusher | Screen text |
|---|---|---|---|
| 0. For 0.1 s after FULL | IN | still | `FULL: INTAKE RUNNING ON` |
| 1. For the next 0.1 s | OUT | still | `FULL: REVERSING` |
| 2. Until the lock is reached | OFF | moves to the lock | `FULL: LOCKING` |
| 3. Locked | OUT | locked | `FULL: LOCKED, INTAKE OUT` |

- Step 0 lets the fourth element, which was counted as it passed the sensor, finish entering.
- Step 2: the lock goes forward from wherever the arm rests, as long as that is between 8 deg before a HOLD and 130 deg past it.
- **If the lock is refused, the intake goes back IN** (`FULL: LOCK REFUSED`). A stopped intake with the arm open lets the elements roll out.
- The operator's right trigger overrides the whole sequence: the intake runs IN and a locked pusher unlocks.
- A salvo (which goes from the lock) or a reject (which unlocks first) ends FULL.
- FULL also arms the TeleOp's auto-launch ([teleop.md](teleop.md)).

**Variant, switched off.** If "intake OUT while locked" is turned off, the intake stays stopped in step 3 and a *fifth-element watch* runs instead: once CS5 has read empty for 0.5 s (so an element resting there is one of the four), a reading 8 counts above empty for 0.3 s sends the intake OUT for at least 0.6 s, until CS5 has read within 3 counts of empty for 0.3 s; it gives up after 3 s and waits 2 s before trying again.

### 7.3 The pusher lock

Lock states: none, locking, locked, unlocking.

**A lock is refused when:** the pusher or the counter is missing; the robot is busy; the pusher is faulted or gave up on its last move; a pusher check is running or wanted; the lock has already failed 2 times since the last salvo, reject or new request; or the arm is not in a position to lock from.

**Locking.** The CS1 to CS4 count is frozen (the arm will sit in view of sensors). When the arm stops, it is *locked* if within tolerance of the lock angle; otherwise the attempt has failed, the count is unfrozen, and it may be tried again up to the limit.

**The launch-ready request has its own, narrower refusals** (`wantedLockRefusal`; the lock of a target lock, a Hive Dash, or an auto's `requestLaunchReady`): the pusher missing or not calibrated, no counter, a salvo, a queued launch or a reject running, a calibration sweep by hand, a reject waiting for an unlock, a pusher fault, a pusher that jammed or gave up on its last move (launch or reject first), and the two failed tries. The arm's position, a running pusher check, a re-home or a seek do not refuse it: they are stopped and the arm goes to the launch-ready angle ([pusher.md](pusher.md) section 3).

**Unlocking** happens when: the reason for the lock has ended (after 0.5 s, and no launch is pending); the operator forces the intake in; or a reject is requested. When the arm stops, the count is unfrozen.

**The reasons to lock (2026-11-19 to 2026-11-21, user).** The arm goes to the launch-ready position (`LAUNCH_READY_DEG`, 141 deg past HOLD since the night of 2026-11-19; first 156 deg: right behind the stack at the bottom of the feed ramp; [pusher.md](pusher.md)), so that the salvo from it is shorter.

- **An auto asks for it before a salvo** (`requestLaunchReady`, 2026-11-20): at Start for the preload, and on the last leg to each launch spot. It is one request, which ends when the next salvo starts. Every shown auto uses it. It ran in every auto at the Novi Qualifier (in the last match's auto the arm locked at 135 to 144 deg, 0.63 to 0.69 s after the request).
- **The TeleOp asks for it during a target lock or a Hive Dash,** whatever the count says (even 0), only while `TeleOpCompetition.LAUNCH_READY_IN_TELEOP` is true. That switch is **false since 2026-11-21** (the user, at the Novi Qualifier, after two matches with it): in the TeleOp the arm stays at HOLD and every salvo starts from HOLD.

No count and no FULL ever locks the pusher (`FULL_LOCKS_PUSHER` is false). The master switch `PUSHER_LOCK_ENABLED` is on.

**Preload pre-position (autos; no longer used).** At the very start of an auto the arm was moved to the 90 deg lock angle while the flywheel spun up, so the preload salvo turned 310 deg instead of 400 and finished about 0.3 s sooner. This called the pusher's lock move directly and is independent of the switches above. Only the hidden programs Cybugs and Primary did this until their deletion on 2026-12-07 (`preparePusherForLaunch`, 90 deg); the shown autos ask for the launch-ready position at Start instead (141 deg: the salvo from it turns 259 deg). Since 2026-12-07 `preparePusherForLaunch` and `Pusher.startLock()` have no callers; they are kept in the code.

## 8. Ramp

- **Deploy:** at once.
- **Stow now:** at once, with no check. The TeleOp and the autos use this.
- **Stow (checked):** remembered and carried out when the robot's origin is clear of every flower, or at once if the pose is not trusted. A warning shows while it waits. No competition opmode uses this at present.
- Deploying the ramp turns the intake on in the non-always-on mode.

## 9. Commands for autos

Each is an action ([motion.md](motion.md)).

| Action | Finishes when |
|---|---|
| Launch | the queued launch has completed or been dropped |
| Launch until the last element is out (`launchUntilOut(marginDeg)`, section 3.1a) | the arm is marginDeg past the rearmost element's predicted exit, or as Launch |
| Partial launch (`launchPartial(n)`, `launchPartial(n, marginDeg)`, section 3.1a) | the forward move of the partial salvo is done, or with a margin once the arm is marginDeg past the n-th element's predicted exit (the arm returns to the HOLD afterwards) |
| Reject | the reject has completed |
| Set intake on or off | same loop |
| Force intake in, on or off | same loop. While on, the intake runs IN whatever any count says; a reject or outtake still wins |
| Deploy | the ramp has settled |
| Stow now | the ramp has settled |
| Stow (checked) | the stow has happened and settled |

Plain calls an auto makes between actions (each returns at once): `setOpenCell`, `setLaunchGrid`, `setLaunchMaps1D`, `requestLaunchReady` (Blaser's Gambit only since 2026-12-10), `setManualLoadControl`, `setMixedSalvoAllowed`, `scheduleIntakeKick` (section 5), and the pieces of section 3.1a: `setAssumedLoad`, `requestAssumedReadyNow`, `requestPollenReadyNow`, `setNextLaunchWithin`, `setNextLaunchApproach`, `setPusherCheckAfterSalvo`.

## 10. Backup mode

Entered by the TeleOp when the pose cannot be trusted; one way until the opmode ends. The launch distance becomes a fixed value given by the TeleOp, the target cell stops following the pose, the launch grid is not used, and a warning shows. The speed trim still works.

## 11. Warnings and notices

- A **warning** is a standing condition, recomputed every update. Each has a code and a sentence. The codes are what other software acts on (the competition screen); the sentences are for the log and the verbose screen. Each warning is logged when it appears and when it clears.
- A **notice** is a one-off message shown for 4 s and logged.

| Warning code | Condition |
|---|---|
| Counter override | the element counter is being ignored |
| Counter not reading | one of the track sensors CS1 to CS4 has stopped answering (CS2 is a place again since 2026-12-05) |
| Full | the full rule, confirmed (section 7.1: one more pollen would not fit, `FULL_BY_FIT`; with it off, all four track sensors lit). 4 held by the CS5 entry count only with `COUNT_BY_ENTRIES` true (the state of 2026-11-17 to 2026-12-06) |
| Opponent nectar | the other alliance's nectar is at a named sensor; reject is the operator's decision |
| Launch map empty | no speed source; the manual setpoint is in use |
| Flywheel encoder lost | open loop at a fixed power |
| Flywheel open loop | the manual open-loop switch is on |
| Ramp not configured | servo positions missing |
| Backup mode | no pose |
| Stow waiting | a checked stow is pending |
| Pusher not calibrated / stalled / jammed | as named |
| Pusher zero not verified / uncertain | see section 6 |

## 12. Dormant features

These exist in the coordinator but no control reaches them in the competition opmodes: the counter override, the pose override as a separate switch, the manual flywheel open loop, the manual setpoint (the launch map is never empty), the intake toggle, the spin toggle, and clearing a pusher fault (faults are off).

## 13. Parameters

| Name | Value |
|---|---|
| Launch timeout | 3.0 s |
| Flywheel stop delay after a salvo | 0.5 s |
| Notice duration | 4.0 s |
| Target cell hysteresis | 6 in |
| Burst logging after a salvo | 0.6 s |
| Empty-track health line | every 1.0 s |
| Pusher check: wait / settle / count hold-off after | 2.0 s / 0.4 s / 0.8 s |
| Arm near CS4: behind HOLD / ahead of HOLD | 70 deg / 70 deg |
| Entry capacity | 4 |
| Held count an auto starts with (CS5 on only) | 4 |
| Full rule (`FULL_BY_FIT`) / confirm / release | on / 1.0 s / 0.3 s |
| Launch gate: wait / in all | 0.8 s / 2.5 s |
| Eject timeout / spin-up wait | 6.0 s / 1.5 s |
| Count by entries (full, the Full warning, the intake stop, the tally) | off since 2026-12-06: these come from the slot count (on from 2026-11-17 to 2026-12-06) |
| FULL: intake runs on / reverses | 0.1 s / 0.1 s |
| Lock: release delay / maximum tries | 0.5 s / 2 |
| Lock for a target lock or dash (`PUSHER_LOCK_ENABLED`) | on since 2026-11-19, as the launch-ready position; of the autos only Blaser's Gambit asks for it since 2026-12-10 (Solo, the Solo Hat Trick and Daryl keep the arm at HOLD under manual load control), the TeleOp does not since 2026-11-21 (`LAUNCH_READY_IN_TELEOP` false, section 7) |
| Fifth watch (variant, off): arm after / dwell / clear | 0.5 s / 8 counts for 0.3 s / 3 counts for 0.3 s |
| Fifth watch: minimum out / give up / retry after | 0.6 s / 3 s / 2 s |
| Manual setpoint (unused) | 1350 ticks/s |
| Nectar speed delta: flat / by distance (`NECTAR_DELTA_A`, `NECTAR_DELTA_PER_IN`, `NECTAR_DELTA_MIN`, `NECTAR_DELTA_MAX`) | 100 ticks/s / 18.5 + 2.21 x in, between 60 and 200 |
| Partial salvo: band wait / move limit (`PARTIAL_BAND_WAIT_SEC`, `PARTIAL_MOVE_MAX_SEC`) | 1.5 s / 2.0 s |
| Next-launch speed wait, longest (`NEXT_LAUNCH_WITHIN_MAX_SEC`) | 2.0 s |
| Early ready moves: arm at most this far past / short of the HOLD (`EARLY_READY_HOLD_TOL_DEG`, `EARLY_READY_SHORT_TOL_DEG`) | 15 deg / 30 deg |

## 14. Log columns

Every sample row of the run log carries the coordinator's state: setpoint, flywheel target, speed and ready flag; pusher state, angle, speed and current; intake mode; ramp target; CS1 to CS4 count and slots; launch state; number of warnings; overrides; pusher check status; flywheel power and current; pusher lock state; active hold power; intake current; CS5 total entries, held count, FULL flag, latest proximity and raw samples; launched tally; the CS5 load order; CS2's raw samples; the beam break's state and count. See [logging.md](logging.md).

**Column names**, in order: `setpoint`, `fly_target`, `fly_vel`, `fly_ready`, `pusher_state`, `pusher_deg`, `pusher_vel`, `pusher_amps`, `intake_mode`, `ramp`, `count`, `slots`, `launch`, `warnings`, `overrides`, `check`, `fly_power`, `fly_amps`, `pusher_lock`, `pusher_hold`, `intake_amps`, `cs5_entries`, `cs5_held`, `cs5_full`, `cs5_prox`, `cs5f` (the raw samples), `launched_total`, `cs5_load` (the load order, one letter per held element, the first one in first; [element-counting.md](element-counting.md) section 2.8; added 2026-11-17), (`cs2f`, the raw samples of CS2 on the feed ramp, was here from 2026-11-18 to 2026-12-04 and is removed since 2026-12-05: `LaunchSensor` is deleted), `beam_blocked` and `beam_count` (the beam break in the reworked intake: whether it is blocked now, and how many blocks since the opmode started; [element-counting.md](element-counting.md) section 2.9; added 2026-12-03), `cs5s` (the summed color of CS5's samples in the form of `cs5f`, the signal of the color count; [element-counting.md](element-counting.md) section 2.10; added 2026-12-03), the twelve columns of the mixed salvo work of 2026-12-05 (`fly_pos`, `load_type`, `trk`, `trk_kinds`, `trk_state`, `gate`, `fly_jam`, `eject`, `mixed`, `pre_ready`, `keeper`, `aim_lock`), and from 2026-12-06 `beam_thr` and `beam_thr_raw` (the beam thread's elements and blocks) and `cs1_occ`, `cs1_raw`, `cs1_full`, `cs1_conf` (the CS1 full flag), empty in an opmode that does not ask for them, and from 2026-12-07 `full_now` and `full` (the two answers of the rule for full, section 7.1), then `pusher_power` (the power the pusher motor was given this loop, in any state) and `feed_wheel` (the feed wheel's power, positive toward the hold; the load fit takes three or four elements as packed only while it runs forward) ([element-counting.md](element-counting.md) sections 2.9 and 2.9a), and from 2026-12-08 (in the logs from 2026-12-08 18:46, hub clock) the exit check's four: `pusher_plan_err_deg` (a position move's profile position less the arm's, degrees, + = the arm is behind the plan), `pusher_plan_dps` (the profile's speed, deg/s) and `pusher_ff` (the feed-forward power; `pusher_power` less it is the PID's answer to a load), all three empty when no position move runs, and `fly_ticks`, `fly_read_ms` (the flywheel encoder's count, read with its speed in the same bulk read) ([tools.md](tools.md) section 4.2).

**Salvo logging for the launch consistency study (2026-12-10, logging only, built, not run).** `fly_read_ms`: how old the flywheel's encoder read is when the row is made (ms). The per-element record (`ElementTracker`) now runs for every one-sweep salvo, bang-bang too (the autos and the tuner), with the boost only under the seeded band, so the `SALVO elements` line appears for every salvo. Each element also gets one `SALVO EXIT k` / `MIXED SALVO EXIT k` line as the arm passes its predicted exit: the flywheel's raw and filtered speed, the target and the raw difference, the read's age, the time since the previous exit, and the arm speed (deg/s), flywheel power, battery and heading. No behaviour changes.

**Current every loop in a salvo (2026-12-08, user; in the TeleOp builds from 2026-12-08 18:46, hub clock):** while a salvo (one sweep, mixed, eject) or a reject runs, the pusher and the flywheel read their motor current on every loop instead of every 250 ms (`CURRENT_EVERY_LOOP_IN_SALVO`, true), so `pusher_amps` and `fly_amps` show the load of each element. It costs two blocking hub reads a loop for the 1.5 to 4 s of a salvo; the `LOOP PROFILE` sections `mech.pusher` and `mech.flywheel` show it. It follows the salvo flag as of the loop before (a salvo started this loop is read from the next). False: the 250 ms refresh as before.

**The count in use (2026-12-06):** `COUNT_BY_ENTRIES` is false, so full, the screen's count and the launched tally come from the slot count ([element-counting.md](element-counting.md), the first section). **The launch sweep of a mixed salvo** (`isLaunchSweep`, which the TeleOp's drive hold follows) ends when the arm has passed the last element's predicted exit plus `MixedSalvo.MARGIN_DEG` (`DRIVE_HOLD_ENDS_AT_LAST_ELEMENT`, true; built 2026-12-06, in the TeleOp builds from 2026-12-07 22:16, hub clock): the arm finishes its travel 0.33 to 0.37 s later (the 00:38 Mixed Salvo Test). A one-sweep salvo's window is unchanged (to 360 deg of its 400).

## 15. Status

In the Hartland build: the queued launch with the launch band, reject, always-on intake, the pusher check, jam handling, the preload pre-position, backup mode. Added 2026-11-17 and run in practice TeleOps that day: the entry count as the only count for full and the tally, and the held count carried between opmodes. Added 2026-11-17: stop all at the end of the autos (run in every auto since 2026-11-19), and the kind of each entry with the load order (run from 2026-11-18 while CS5 was on; logged only; [element-counting.md](element-counting.md) section 2.8). Added after Hartland: the CS5 entry count and FULL (the edge counter and the present sequence ran in practice on 2026-11-17, where the count ran low; the re-arm level raised for it on 2026-11-18 ran from that evening until CS5 was switched off on 2026-11-20), the lock retry limit, the put-back after an incomplete salvo, stop all, the flywheel position hold, and the launch grid. **At the Novi Qualifier (2026-11-21):** the launch grid for the speed, the launch-ready request of the autos, the re-home after a skipped check, the flywheel position held at POLLEN, and stop all at the end of the autos ran in every match; CS5 and CS2 were switched off (since 2026-11-20), so there was no held count, no FULL and a launched tally of 0.

## 16. Target T4: a coordinator made of parts

Not in the code. See "As built and target" in the [README](README.md).

### 16.1 The weakness

One class holds every rule of this page, about 1,700 lines on 2026-11-17 and about 2,760 on 2026-12-07, with live rules, switched-off variants and unreachable features side by side. None of it can be exercised without the robot, unlike the dashes and the counting rule, so every change to a rule is first tested in a practice session.

### 16.2 Requirement

1. Opmodes still talk to one object, with the same commands and the same single update. **Sections 2 to 11 do not change.**
2. Each group of rules is its own part and is pure logic: a snapshot in, decisions out. Each can be checked on a PC from recorded log rows.
3. Nothing unreachable, and no switched-off variant without an end date.

### 16.3 Design

The coordinator itself keeps five jobs: build the actuators that exist; read them once; run the parts in a fixed order; apply their decisions to the actuators; log.

| Part | Decides | Section |
|---|---|---|
| Held count | how many are held, full, the starting load (target T3) | [element-counting.md](element-counting.md) section 5 |
| Speed selector | the target cell, the distance, the flywheel setpoint, whether the flywheel runs | 2 |
| Launch sequencer | queued, started, ended or dropped; the put-back; burst logging | 3 |
| Reject sequencer | unlock first, cancel a launch, run, finish | 4 |
| Pusher check scheduler | wanted, started, skipped, aborted | 6 |
| FULL sequence and lock | the steps of the sequence; the lock states | 7 |
| Intake arbiter | the intake mode, from the ordered rules | 5 |
| Ramp | deploy, stow, checked stow | 8 |
| Warnings | the standing list and the notices | 11 |

- **The order the parts run in each update is behavior.** It is written down from the code when the split is made and kept: a launch request and a reject in the same loop, or FULL and a salvo start in the same loop, must come out as they do today.
- **The order as built** (read from the code 2026-11-17; redone 2026-12-07 after the load tracker, the load keeper, the mixed salvo and the firm HOLD were added). A command (launch, reject, a ramp move and the rest) acts at once when the opmode calls it, before the update. The update then runs:
  1. the flywheel position safety net;
  2. the slot count: one sensor read (every loop in a sweep), then its warnings (counter override or not reading, the Full warning from the last loop's confirmed answer, opponent nectar);
  3. the CS5 entry count (nothing while CS5 is off), then the beam break, the beam thread and the CS1 full flag (logged only), and the entry FULL when `COUNT_BY_ENTRIES` is true;
  4. the counts' log lines (the baselines once, the empty-track line, a change of the count, `TRACK RAW`);
  5. the target cell;
  6. the load: the load tracker's update (frozen while the arm moves), the steady load string, FULL BY FIT (the two answers), the load type and the flywheel position servo;
  7. the distance, the setpoint with the nectar delta, the launch grid, the lost-encoder setpoint, and their warnings;
  8. the backup-mode warning (outside the ramp's block since 2026-12-07), then the ramp: a checked stow that has become due;
  9. the pusher's events and warnings: a reject that has finished, then a salvo or mixed salvo that has finished (the firm HOLD, or the pusher check, is wanted), then a fault;
  10. the firm HOLD move;
  11. the pusher check: wanted at the start; aborted or updated while it runs; started or skipped while it is wanted;
  12. the pre-ready move;
  13. the load keeper: the nectar wait position, the width stop, the clear;
  14. the queued launch: dropped on its timeout, otherwise the launch gate, the ready move and the start when its conditions hold;
  15. the pusher lock;
  16. burst logging, then the flywheel's target with its stop after a salvo;
  17. the intake's mode, and the feed wheel;
  18. the actuators, in the order intake, flywheel, pusher;
  19. the log of the warnings that appeared or cleared.
- Two consequences to keep: a launch the opmode requests is tested in the same update, so a salvo can start in the loop it was requested in; and the end of a salvo or a reject is seen one update late, because the pusher is updated last.
- A part never talks to an actuator or to another part. It gets what it needs in its snapshot and returns decisions; the coordinator carries them.
- The per-opmode settings of section 1 stay one table, handed to the parts.
- The log columns of section 14 and the event prefixes do not change, so the tools keep working and old logs replay through the new parts. **That replay is the acceptance test:** each part, fed the logged rows of the Hartland matches, must produce the logged decisions.

### 16.4 What is deleted

**Unreachable: nothing in any opmode calls them.**

| Feature | Note |
|---|---|
| Counter override toggle | and the "counter override" warning with it |
| Pose override as a separate toggle | backup mode stays |
| Flywheel open-loop toggle | the automatic open loop on a lost encoder stays |
| Intake toggle, spin toggle | |
| Checked stow as a direct command | the action form stays only if an auto uses it |

**Not deleted, although no competition opmode uses them:** the manual setpoint and clearing a pusher stall. The tuner and study opmodes call them.

**Switched-off variants.** Each is kept until what replaced it has run in a match, then removed. The repository history keeps it.

| Variant | Kept until |
|---|---|
| Peak counting ([element-counting.md](element-counting.md)) | edge counting has run in a match |
| The fifth-element watch | the FULL sequence with the intake OUT has run in a match |
| The non-always-on intake rules | no opmode uses them; today some support opmodes do |
| Lock for a target lock or a dash | **kept for now** (team decision, 2026-11-17). It was built and never run, and the always-on intake works against it; it stays switched off and is carried into the lock part of section 16.3 until the team decides otherwise. As built since then: switched on again on 2026-11-19 as the launch-ready position, run in the autos at the Novi Qualifier, and not asked for by the TeleOp since 2026-11-21 (section 7) |

### 16.5 Waits on

Target T3, and the team's go-ahead for the unreachable features listed above. The switched-off variants follow their own "kept until" rows. No robot run is needed for the split itself; the replay proves it.
