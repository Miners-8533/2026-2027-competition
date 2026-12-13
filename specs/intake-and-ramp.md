# Intake and ramp

The two simple actuators. Both only do what they are told; when they are told is decided by the coordinator ([mechanisms.md](mechanisms.md)).

Hardware: [robot_design/mechanisms.md](../robot_design/mechanisms.md).

## 1. Intake

**Interface.** A mode: OFF, IN or OUT. It takes effect at once and is re-applied every loop. A power scale (0 to 1, default 1) multiplies both powers.

| Mode | Motor power |
|---|---|
| IN | 1.0 |
| OUT | -0.5 |
| OFF | 0 (brake) |

**OUT power override** (`setOutPowerOverride`, 2026-12-10; ran in Solo 2026-12-10 01:27 and 01:52 and in Daryl 02:19 to 02:41, hub clock): a caller can give another OUT power in place of -0.5 until it sets it back (NaN). The coordinator's intake kick uses it for the autos' garden jam kick, -1.0 for 0.10 s ([mechanisms.md](mechanisms.md) section 5; [auto-pieces.md](auto-pieces.md) section 2.3).

**Current watch.** Added after the intake failed mechanically in a run and the log showed nothing.

- While the intake is commanded, its motor current is read every 100 ms. While it is OFF nothing is read and the value is 0.
- **High current:** 6 A or more for 0.5 s while commanded is reported as a possible jam or stall.
- **Low current:** under 0.4 A for 1.0 s while commanded IN is reported as a roller that is not turning or not coupled.
- Each stretch is reported when it begins and when it ends (with its length and peak), or when the intake is switched off during it.
- The reports go to the run log only. **Nothing acts on them**: there is no automatic reversal. The thresholds are first guesses.

**Actions for autos:** set a mode; run a mode for a given time and then switch off.

| Name | Value |
|---|---|
| IN power / OUT power | 1.0 / -0.5 |
| Current refresh | 100 ms |
| High current: at least / for | 6.0 A / 0.5 s |
| Low current: below / for | 0.4 A / 1.0 s |

## 2. Ramp

**Interface.** Two commands, *deploy* and *stow*. Each sets both servos straight to their positions from the chassis profile, with no rate limiting.

**Rules.**

- With no feedback, **settled** means the travel time (0.9 s since 2026-12-07, from the video of the Ramp and Flywheel Timing: deploy about 0.6 s, stow about 0.7 to 0.75 s; it was 0.8 s; in the builds run from 2026-12-08 01:34, hub clock) has passed since the last command.
- If any of the four positions is not set in the chassis profile, the ramp never moves.
- **Built for an auto or a test opmode:** the stowed positions are commanded at INIT. The robot must start stowed to fit the starting cube.
- **Built for the competition TeleOp:** nothing is commanded at INIT. The servos sag when an auto ends and the ramp may be stuck or down, and rule G403 forbids powered movement in the transition between auto and TeleOp. The position is reported as unknown until the first command, which is a stow at Start.

**Clear of a flower.** A helper answers whether the robot's origin is farther than the clear distance from all four flower centers. The coordinator can use it to delay a stow until the robot has driven out from under a flower. The competition TeleOp stows at once and does not use it.

| Name | Value |
|---|---|
| Travel time | 0.9 s (0.8 s until 2026-12-07) |
| Robot length, ramp deployed | **23.6 in** (measured 2026-12-13 from the autos' flower rams, below; 17.5 in stowed) |
| Ramp reach | 16.0 in ahead of the robot's origin, **6.1 in past the front bumper** (the front is 9.88 in ahead of the origin, the back 7.6 in behind it) |
| Clear distance | 24 in, origin to a flower center (`Ramp.CLEAR_DISTANCE_IN`; a placeholder chosen before the reach was measured; no competition opmode uses the check) |
| Flower centers used by the check | (-68.45, -23.4), (-23.4, 68.45), (23.4, -68.45), (68.45, 23.4): the route planner's values since 2026-11-17 ([field.md](field.md); the manual's figures, 68.6 and 24.0, before) |

**The deployed length (measured 2026-12-13).** Each auto flower gather logs the pose where the ram stopped against the wall (`AUTO JOSTLE start at (x, y, heading)`). The wall is at 71 in, so 71 less the origin's distance from it is the ramp's reach. 84 rams in the auto logs from 2026-12-08 to 2026-12-12: the Blue Wall flower 16.0 in (median of 37, 14.4 to 18.7), the Red Wall flower 15.9 in (10, 15.0 to 16.7), the audience flower 16.2 in (33, 15.4 to 17.6). The spread is mostly Pinpoint pose error (about 1 in) and rams that stopped short; no change was seen with the ramp of 2026-12-12 (Blue Wall 16.1 in before, 15.5 in after, 7 rams).

**For flower clearance: the deployed ramp adds 6.1 in at the front.** Any leg driven with the ramp down (a flower approach, a back-out, a turn near a flower stand or a wall) must clear with a front edge 16.0 in ahead of the origin, not the stowed 9.88 in; if the ramp is as wide as the robot (its width is not recorded), its front corners are then about 17.4 in from the origin (with the half width 6.85 in), so the turning radius grows from 12.0 in to about 17.4 in. Path checks and pre-position poses that assume the stowed footprint are 6.1 in short at the front while the ramp is down.

Until 2026-11-17 these centers were read from the manual's figures (68.6 and 24.0), which differ by a fraction of an inch from the CAD values. Since then `Ramp` reads the route planner's constants (`HiveRoute.FLOWER_NORMAL_IN` 68.45 and `FLOWER_OFFSET_IN` 23.4), so the field has one definition of them ([field.md](field.md)).
