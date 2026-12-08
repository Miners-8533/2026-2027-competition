# Mixed Launch Study (restored 2026-12-04)

The question: can a mixed load of pollen and nectar, in any order, be launched and scored by stopping the pusher only where the type changes, with the flywheel position servo moving at each stop, and what does that cost in time? The user's rulings (2026-12-04): our own alliance's nectar is what we launch in a mixed group; **rejecting the opponent's nectar is not a concern** (the drive team does not pick it up).

**Update 2026-12-05.** The flywheel speed now follows the servo (FLYWHEEL is the pollen speed, NECTAR is added at the nectar position), the study started at the real speeds (1410 and +100, from the Launch Grid Tuner run) instead of 750 (changed back to 750 and +0 after the first run, next paragraph), and the log records each speed change and the seconds the flywheel takes to reach its band ("FLYWHEEL TARGET" and "FLYWHEEL in its band"). The user's ruling the same day: a pollen launched from the nectar position is absolutely no good, so a mixed load cannot go out at one position and the servo must change per type. The Mechanisms nectar mode (a mixed load counts as nectar) is therefore only a placeholder.

**First run (2026-12-05 16:15, load seating by hand, feed wheel running):** the first element of every load left DURING the approach move (flywheel dip of 84 to 92 ticks/s and a flywheel current spike in the move), so the exits the user marked were really elements 2, 3 and 4, and the screen's "Exits vs prediction" was misleading. Re-attributed that way, every exit (pollen and nectar, three loads) was about 41 deg EARLIER than the old model plus OFFSET 21 (-39 to -46). OFFSET is now -20 and the approach is 50 deg before the predicted first exit (was 35). The defaults are now a SLOW flywheel (750 ticks/s, NECTAR + 0) so nothing is thrown far (user); a real-speed run needs 1410 and +100. Exits may depend on the speed: repeat test 1 at the speed in use.

**Status.** Restored from the deleted flywheel-servo-prototype branch (commit `ad39e14`, written 2026-11-16); compiles with the merged pusher position control ([pusher.md](pusher.md) section 8); **ran on the robot six times on 2026-12-05, 16:05 to 16:40**. Opmode: Mixed Launch Study (Bring-up). The test steps below are from its first test sheet, adjusted to what is known now. Where this page and what the robot does differ, the page is wrong: write down what was seen.

## 1. What is fixed and what is measured

| Item | Value | Source |
|---|---|---|
| Flywheel position servo | `fly_pos`: pollen 0.45, nectar 0.30; 0.30 s to pollen, 0.40 s to nectar as timed in code since 2026-12-07 (0.10 / 0.25 before; the video shows the move takes about 0.22 to 0.27 / 0.30 to 0.35 s) | 2026-11-15, [flywheel.md](flywheel.md) |
| Element widths on the arm | pollen 57.5 +/- 1.1 deg, nectar 85.1 +/- 1.9 deg; the element resting on the arm about 10.6 deg shorter | `tools/logs/arc_length_fit.py`, 31 exits, 2026-11-16 |
| Exit angle past the load's HOLD | an element on the arm leaves at C[type] less the widths behind it: C pollen 358.1, nectar 340.2 deg (model B, 15 deg steps); the 5 deg steps left about 21 deg LATER | same |
| Which gap jams | a nectar at the pollen position jams; a pollen at the nectar position goes out but misses | 2026-11-16 logs |
| What fits at HOLD | 4 pollen, or 1 nectar + 3 pollen; 3 nectar fit; 2 nectar + 2 pollen: "not 2 + 2" (the user, 2026-12-04). Since then the Mixed Salvo Tests of 2026-12-05 held and launched the orders with a nectar last (NPPN, PNPN), while the three with a pollen last (NNPP, NPNP, PNNP) are pushed out into the intake; the intent is that every order of 2 + 2 works ([load.md](load.md) section 2) | the user; the logs of 2026-12-05 |
| Not measured | the **window**: how far past an exit the arm can go before the next element touches the wheel at the wrong gap | the first goal of this study |

The reworked intake (2026-12-03) may have changed the track length or the HOLD fit: **NOT RECORDED**. Treat the widths above as unverified for the present robot until Test 1 confirms them.

## 2. The opmode

Two ways to move the arm on a typed, hand-loaded load (the order the elements went in, first in = first out):

- **STEP (A):** the arm turns in 5 deg steps; the first A of a load goes in one move to `APPROACH_BEFORE_DEG` (50 since 2026-12-05; 35 in the first run) short of the first predicted exit. The servo never moves by itself here (D-pad up toggles it), so after an element has left the arm can keep stepping at the OLD gap until the next element, of the other type, touches the wheel: the degrees between are the window. It measures where each element leaves (its type typed in), the window pollen-then-nectar (the wheel grabs the nectar and the flywheel stalls; the opmode sees the stall, stops the arm and backs it off `BACKOFF` 30 deg, and switches the flywheel off if it has not recovered 1 s later), the window nectar-then-pollen (the pollen is pushed out without a launch), and whether a back-off clears the wheel.
- **RUN (RB):** the whole load the way a match would: elements of one type go through with the arm moving; the arm stops only where the type changes, at the predicted exit of the last element of that type + `MARGIN` (6), optionally backs off `REVERSE` deg, the servo moves, the arm goes on. It logs the seconds from the first move to the last stop and the value per second (a nectar counts `NECTAR_VALUE` pollen; the user: 1.67 toward a tip), to compare with the pollen-only salvo (about 1.1 s for 4 pollen, 2026-11-14).

**Controls** (gamepad 1): X pollen onto the load, B nectar; Y clears the load (the servo goes to NECTAR, the arm turns forward to the next HOLD); A one step (held: repeat), Back + A one step back; RB run the load; LB flywheel on / off; RT intake toggle, LT outtake. D-pad left = the front element LEFT (a real launch; after a RUN: every element scored), D-pad right = it came out WEAK (after a RUN: one missed, once per missed element), D-pad down = it is TOUCHING the wheel, D-pad up = servo to the other position. Back + D-pad up / down chooses a number and Back + D-pad left / right changes it: FLYWHEEL (the pollen speed, 750 ticks/s, slow on purpose since the first run; 1410 for a real-speed run), NECTAR + (0; 100 for a real-speed run), STEP (5), OFFSET (-20; 21 in the first run), MARGIN (6), REVERSE (0), BACKOFF (30), RUN ACCEL (400), RUN TOP (400), SERVO WAIT (0.05 s). The numbers keep their values until the app restarts. Mark as soon as you see it, with the arm at rest.

**Before you start:** arm at HOLD and the track empty; INIT, Start (the servo goes to NECTAR); stand where the pollen and nectar speeds score (near-cell spot 4, 5 or 6, about 38 in from the cell, aimed at it by hand: 1410 pollen, 1510 nectar); hands out of the launcher, the elements really fly. Refused: STEP or RUN with the arm past a HOLD (press Y), or with the flywheel off (LB).

## 3. Tests (in this order; one number changed at a time)

1. **Four pollen: is the prediction right?** Load 4 pollen, type X X X X, LB, A then single presses; D-pad left at each launch; Y after the fourth; twice. Add the screen's "Exits vs prediction" average to OFFSET.
2. **Pollen then nectar: the window at the pollen gap** (stalls the flywheel on purpose). Type X B. Step until the pollen launches (D-pad left), do not touch the servo, keep stepping (D-pad down if the nectar touches the wheel) until the stall and the back-off. Watch whether the nectar rolled back clear of the wheel. D-pad up, step until the nectar launches. Y. Three times: this is the most important number.
3. **Nectar then pollen: the window at the nectar gap.** Type B X. Step until the nectar launches, do not touch the servo, keep stepping until the pollen is pushed out (D-pad right). Y. Twice.
4. **Nectar then pollen: how late can the gap close?** As test 3, but after the nectar launches press A twice more (10 deg), then D-pad up (servo to pollen); mark the pollen's launch; repeat with 4 and 6 presses; stop when the pollen comes out weak.
5. **Mixed loads, servo changed right after each exit:** P N P P, then N N P; mark every launch.
6. **RUN baseline:** P P P P twice. 7. **One type change:** N P P P, P P P N, N N P, P N N. 8. **Two type changes:** P N P P, P P N P, N P N. 9. If a run stalled at a pollen-then-nectar change: `REVERSE` 20 and repeat. 10. Optionally `RUN ACCEL` 800 on P P P P and one mixed load that worked, to separate the arm's time from the servo's.

Set `OFFSET` from test 1 and `MARGIN` to about half the smallest window.

## 4. After

Run `python tools/logs/pull_logs.py`. Also write down what the marks cannot say: whether the nectar rolled back clear of the wheel after the back-off (test 2); any step where two elements left together; where a weak pollen went; any RUN element that launched but missed, and which; anything the opmode did that this page does not describe. The log has the flywheel and pusher current every 40 ms, to look for an "element left" signal. `tools/logs/arc_length_fit.py` refits the widths and exit angles from the marks.
