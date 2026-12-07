# Mechanisms (ROBOT_1)

Four actuators on top of the chassis: the intake, the pusher, the flywheel (with a position servo) and the ramp. This page gives their hardware and the physical constants. What the software does with them belongs in `specs/`.

## The element path

Everything enters and leaves at the **front** of the robot.

```
floor or flower -> [ramp] -> intake -> CS5 -> track: CS1, CS2, CS3, CS4 -> feed ramp -> flywheel -> out the front
                                              (the pusher arm sweeps this track)
```

- The robot handles two elements: **pollen** (about 2.8 in) and **nectar** (about 3.6 in).
- The **track** is a curved channel the elements ride along. With the pusher arm at its HOLD position the track holds **4 pollen**, which is also the most a robot may control (rule G407).
- The stack fills from the flywheel end: the first element in comes to rest at CS4.
- The **feed ramp** is the fixed end of the track that turns the elements up into the flywheel. It is not the deployable ramp.
- There is **no mechanical detent** at the entrance. With the intake stopped and the arm not across the entrance, held elements can roll back out. The **feed wheel** (below, a prototype since 2026-12-04) is meant to bias them forward, as a soft substitute for a detent.
- The track was recolored on 2026-11-05, which changed what the color sensors read when it is empty.

**Starting configuration:** ramp stowed, pusher arm at HOLD, four pollen preloaded in the track, the whole robot inside the 18 in cube.

## Intake

| Item | Value |
|---|---|
| Actuator | one motor, `intake`, no encoder; model **NOT RECORDED** |
| Position | at the front, the same end as the launcher |
| Takes | pollen and nectar, from the floor and from the deployed ramp |
| Operating points | full power in; half power out |
| Free-running current | about 1.0 A in, about 1.5 A out |

The intake failed mechanically once (2026-11-05) with no sign in the data of the time; its current is now readable for that reason.

**Reworked 2026-12-03 (user).** The intake now has a singulated second stage with the new `CS5` and a digital beam break (`beamBreak`) in it, so the path in the diagram above has these two sensors where CS5 alone stood. The stage's geometry (where each sensor sits, how the elements are singulated, any added motor or servo): **NOT RECORDED**. Whether the pusher or the track capacity changed with it: **NOT RECORDED**; the numbers on this page are from before the rework.

## Feed wheel (prototype, 2026-12-04)

A highly compliant wheel at the start of the rotary transport, **under CS1** (user: "more or less"), driven by a **continuous-rotation goBILDA servo**. Its job is to help elements into the transport and, above all, to bias them on toward the hold, so that nothing sits under or rolls back under CS1 while the track is not full. The hypothesis it serves (not verified): with the wheel running, an element that CS1 sees persistently means the track is **full** ([specs/support-opmodes.md](../specs/support-opmodes.md), Intake Count Study).

| Item | Value |
|---|---|
| Configuration name | `feedWheel` (in the hub configuration and driven in the TeleOp logs of 2026-12-05 and 12-06; [hub-configuration.md](hub-configuration.md)) |
| Actuator | one continuous-rotation goBILDA servo; a **goBILDA Super Speed servo** (user, 2026-12-05); exact part number **NOT RECORDED** |
| Wheel | highly compliant; diameter, durometer, surface speed: **NOT RECORDED** |
| Hub and servo port | **NOT RECORDED** |
| Direction that moves elements toward the hold | the wheel ran backwards with `FeedWheel.REVERSED` false in the Pit Check of 2026-12-05 (the user watched it), so the code now has it true; **NOT RECORDED** whether true is right (rerun Pit Check and confirm with the intake running in) |
| Position | under CS1; its place against CS5, CS2 and the beam break: **NOT RECORDED** (the user expects it may change what CS5 and CS2 read) |
| Interaction with the pusher arm | the arm passes through the wheel, which is compliant and lets it pass; some interaction is expected (user). Effect on the salvo time or the arm's current: **NOT RECORDED** |
| Feedback | none: a continuous-rotation servo has no position or stall signal |

Intended behavior (user, 2026-12-04, changed 2026-12-05: it runs all the time): runs toward the hold at all times, including while the intake is stopped and while the pusher is locked (`FeedWheel.STOP_WHEN_PUSHER_LOCKED` false), and backwards while the intake runs out; it does **not** stop on a full count until the count to full has been shown reliable. **Since 2026-12-05 (user) `Mechanisms` creates it and runs it with the intake in every opmode that uses the mechanisms** (the TeleOps, the autos and the tuners; `Mechanisms.feedWheel`, switched off with `FeedWheel.FEED_WHEEL_PRESENT`); the Intake Count Study only enables and disables it (D-pad left). It runs toward the hold **even while the intake is stopped** (`FeedWheel.RUN_WHEN_INTAKE_STOPPED`, 2026-12-05, user) and runs backwards only while the intake is set OUT; a locked pusher does **not** stop it (`STOP_WHEN_PUSHER_LOCKED` false). The load keeper takes it over during an automatic clear (backward, then stopped). It ran in six TeleOp logs of 2026-12-05 and 12-06 and in the bring-up opmodes; it has not run in an auto (the newest auto log is 2026-12-01).

## Pusher

One arm, with some thickness, that rotates around the curved track and pushes the stack to the flywheel.

| Item | Value |
|---|---|
| Actuator | one motor, `gate`: goBILDA 5203 series, 26.9:1 |
| Drive | a belt; the pusher pulley has **20 teeth**, so one skipped tooth is 18 deg of arm rotation |
| Encoder | relative (no index), 751.8 ticks per arm revolution, confirmed to about 0.03 deg per turn |
| Encoder polarity | counts **down** when the arm moves forward |
| Hard stops | **none**: the arm turns continuously, almost always forward |
| Belt ratio | 1:1 is an inference (the motor's own 751.8 ticks per output turn equal one arm turn); **NOT RECORDED** |
| Arm length, track radius | **NOT RECORDED** |
| Arm color | grey (the color sensors tell it from the elements by this) |

**Angles.** The arm's position is an angle on a circle, measured forward from HOLD.

| Position | Angle | What it is |
|---|---|---|
| HOLD | 0 deg | the back of the arm limits the track to 4 elements; the arm must be here at power-up |
| Lock | 90 deg | the arm lies across the intake entrance: nothing rolls out and a fifth element cannot enter (the autos' preload position until 2026-12-07; `Pusher.startLock()` and `Mechanisms.preparePusherForLaunch` have no caller since the deletion of Cybugs and Primary that day, and the shown autos ask for launch ready instead) |
| Launch ready | 141 deg (2026-11-19: 156 moved back 15 deg by the user, to be farther from the flywheel; it landed at 152 to 160 deg) | the lock position of a target lock or dash, asked for by the autos only since 2026-11-21 (the competition TeleOp starts every salvo from HOLD): behind the stack with the first pollen at the bottom of the feed ramp. The first pollen is in front of CS2 (top of the feed ramp) after 171 deg of arm travel, the next three at 226, 288 and 328 deg (192 salvos, 2026-11-18) |
| Center of CS4's view of the arm | 326.7 deg (33 deg behind HOLD) | where the arm is parked to check its position |
| Rest after a salvo | 40 to 60 deg | a salvo turns the arm a full turn and 40 deg more |

- The arm sweeps the whole track, through the feed ramp, so it reaches the last element.
- **Where the held elements sit (the user, 2026-12-07).** Only the third and the fourth element are touched by the feed wheel. While the wheel spins forward it presses them, and the elements ahead of them, against the back of the arm or the feed ramp. With one or two elements in the track nothing holds them: they can roll anywhere between the entrance and the arm.
- **An element that arrives while the arm is at a ready position (behind the stack, near the entrance) ends up behind the arm** (the user, 2026-12-07) and does not go with that salvo.
- A full salvo from HOLD is 400 deg of travel; from the lock position (90 deg) it is 310 deg, from launch ready (141 deg) 259 deg.
- HOLD placed by eye varies by about 5 deg.

**The encoder is the only position reference.** There is no home switch. The software assumes the arm is at HOLD when the robot is initialized, and CS4 seeing the arm is the only way to detect and correct a wrong zero or a skipped belt tooth.

**Measured behavior.**

| Quantity | Value |
|---|---|
| Speed at power 0.30 | about 354 deg/s; a salvo takes about 1.2 s |
| Speed at power 0.37 | about 433 deg/s; a salvo takes about 1.0 s |
| Travel to the lock position | 0.3 to 0.5 s |
| Current while moving | median 0.22 A (99th percentile 0.9 A, up to 4.4 A at the start of a move) |
| Current when stuck | 1.4 to 2.5 A at zero speed; the motor stalls at only about 2.5 A |
| Holding at rest | the motor brake resists motion but not a steady push: left alone, the arm creeps more than 10 deg from where it stopped |

## Flywheel (the launcher)

| Item | Value |
|---|---|
| Actuator | one motor with an encoder, `fly_motor_enc`; model **NOT RECORDED** |
| Second motor | removed from the robot (`fly_follow` is gone) |
| Hood | fixed angle; value **NOT RECORDED** |
| Wheel size, ticks per wheel turn | **NOT RECORDED** (all speeds are in encoder ticks per second) |
| Encoder polarity | counts up when the wheel turns the launching way |
| At zero power | floats: the wheel can only coast down, it is never braked |
| Launch line | leaves the front, 2.5 in to the **right** of the robot's centerline, parallel to it |

The 2.5 in is the value in use; the Launcher Offset Finder measured 2.2 in on 2026-11-03.

**Measured behavior.**

| Quantity | Value |
|---|---|
| Top speed | about 2200 ticks/s |
| Launch speeds in use | 1325 to 1650 ticks/s, for 28.6 to 82.2 in from the hive cell |
| Power that holds 1350 ticks/s | 0.38 to 0.42 (more on a lower battery) |
| Spin-up from rest to launch speed | 1.1 s or more |
| Speed reading | moves in steps of 20 ticks/s (1.5 percent at 1350) |
| Speed during a salvo | dips as each element passes and is not recovered between elements |

### Flywheel position servo

A servo, `fly_pos`, moves the flywheel between a position for launching pollen and one for launching nectar. What it moves mechanically: **NOT RECORDED**.

| Item | Value |
|---|---|
| Pollen position | 0.45 (confirmed still good by the user, 2026-12-05) |
| Nectar position | 0.30 (confirmed still good by the user, 2026-12-05) |
| Travel time | 0.25 s to nectar, 0.10 s to pollen (timed by hand) |
| Feedback | none; the servo sags when no opmode drives it, so its position is unknown until first commanded |

Until 2026-12-05 the servo only ever held the **pollen** position, and the launch speeds above were measured there. Since 2026-12-05 (nectar mode, `Mechanisms.NECTAR_MODE`) the coordinator sets the nectar position for a nectar load and the pollen position for a pollen load ([specs/flywheel.md](../specs/flywheel.md)). A nectar jams at the pollen position and a pollen misses from the nectar position.

## Ramp

Two servos lower a ramp so that pollen released from the bottom opening of a FLOWER rolls straight into the intake.

| Item | Value |
|---|---|
| Actuators | two goBILDA torque servos, `depolLeft` and `depolRight`, in positional mode; part number **NOT RECORDED** |
| Arrangement | a mirrored pair moving one ramp |
| Stowed | left 1.0, right 0.0 (the full range again from 2026-11-21, the user; it was left 0.75, right 0.25) |
| Deployed | left 0.0, right 1.0 |
| Travel time | 0.8 s (measured by the team) |
| Feedback | none; the positions are commanded values |
| Reach from the robot origin when deployed | **NOT RECORDED** (the code uses a 24 in placeholder as "clear of a flower") |

- The stowed position was moved toward deployed in steps (from left 1.0 / right 0.0) at the team's request; it must still keep the robot inside the 18 in cube.
- The servos sag when no opmode drives them, so after an auto the ramp may hang partly down.
- The flower's retrieval opening is about 3.55 in tall and 3.57 in deep. Only pollen may be taken from a flower (rule G418).
- **The deployed ramp can catch on the flower stand** if the robot turns while still against it. Back straight out first.
- Whether the launcher works with the ramp deployed has not been established.
