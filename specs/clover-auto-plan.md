# Auton - Clover (plan and time budget)

Built 2026-12-13 (the user's second auto for playing with team 8646 KAOS); **built, not run**. Code: `AutonDuoClover.java`, switches `DuoAutos.C_*`. See [kaos-auto-plan.md](kaos-auto-plan.md) for KAOS's timing (they launch only into the blue audience cell, on a timer).

## Idea

Same start as KAOS Pass up to the garden salvo of 4 into the audience cell. Then Supremo's nectar swoop, and a **nectar count**: the human player puts out 2 nectar after an early tip 2, else 1. So the count tells which case we are in.

- **EARLY** (2 nectar; tip 2 settles about 10.5 s): the rear cell is up again, so the mixed salvo goes at once.
- **LATE** (1 nectar; tip 2 from KAOS's flower salvo): the mixed salvo waits until **23.0 s** (`C_MIXED_LATE_NOT_BEFORE_SEC`, user 2026-12-13; 21.5 before). KAOS cannot switch off its tip detection, so its first landing is our tip-1 settle (4.8-5.8 s) + 1.6-2.1 s and tip 2 settles 21.0-24.6 s (typical 22.3); 23.0 covers about 69 % of the combinations. With 23.0 the late flower salvo no longer fits before 30 s (see the late table).

The blind pick runs straight after the swoop in both cases, because we are not full and would wait anyway.

## Sequence

1. Preload into the rear cell; garden slide and kick; one full-power leg to (56, 36); all 4 garden pollen into the audience cell (as KAOS Pass).
2. The nectar swoop (as Supremo), with the count running beside it:
   - the beam break (15 ms thread, merged blocks) counting 2 blocks within 2.0 s of the swoop start means TWO at once;
   - otherwise TWO if the track reads two nectar letters held 0.5 s;
   - otherwise ONE.
   - The count never holds the auto up; it runs beside the swoop, the via and the seam-start legs.
3. The blind pick on Supremo's seam path: via (-20, 44), seam start (-46, 7.5), ram into the rear wall, back off, turn, press, slide into the corner.
4. Sideways off the wall to (flush + 7, 50) at heading 90, then the rear spot (-55.6, 26.2), **aiming while driving**. The mixed salvo goes at once when EARLY, not before 21.5 s when LATE. Assumed load NNP / NP, checked by the track sensors.
5. **Blue Wall flower**: EARLY as Supremo; LATE the fast approach below, the salvo from the rear spot (the closer spot is a switch, off):
   - ramp requested down at once;
   - a pass point on the flower line at y 44 (no stop, slowed to ram power within 8 in);
   - a 0.45 s ram, the jostle, and the extra press only when EARLY;
   - the back-out, then a pass 5 in along the line at heading 90 (the ramp clears the stand before the turn);
   - the salvo into the rear cell from the **measured grid spot (-43.1, 34.8)**, aiming while driving.
6. The park dash (as KAOS Pass, drive FLOAT): via (-20, 44) at 15 deg to (30, 57.4).

## Aim while driving

`DriveToPose.withLiveHeading` and `DuoKit.launchLegAimed`. Within 12 in of the spot (`C_AIM_LIVE_WITHIN_IN`), the heading target is the aim at the cell from the live pose: bearing plus the launch data's residual. The 15 rear-spot arrivals of 12-10 and 12-11 stopped about 1.6 in short and 0.5 to 1.3 deg short of the aim, and the aim then took 0.16 to 0.23 s. Only Clover uses it (`C_AIM_WHILE_DRIVING`). Clover's launch legs run at full power (`C_LAUNCH_LEG_POWER` 1.0).

## Time budget (seconds into the auto)

*est* marks a leg never driven. Each *est* leg could be off by about 0.4 s.

Shared part:

| Time | Step | Source |
|---|---|---|
| 0.4-8.2 | Preload, garden slide, straight leg, garden salvo of 4 (audience) | KAOS Pass estimate |
| 8.2-10.0 | Swoop start 1.03, swoop 0.78 | measured (Supremo) |
| about 10.0 | **Count known**: TWO by about 9.0-9.2 (beam), ONE at 10.7 | log study |
| 10.0-12.2 | Via to the seam start | *est* 2.2 |
| 12.2-15.5 | Ram 0.88, back off 0.3, turn 0.42, press 0.63, slide about 1.1 | measured |
| 15.5-16.8 | Off the wall and to the rear spot at full power, arriving aimed | *est* 1.3 |

EARLY (2 nectar): the Blue Wall flower exactly as Supremo (`C_EARLY_OLD_FLOWER`), only the aim while driving is new.

| Time | Step |
|---|---|
| 16.8-18.4 | Mixed salvo (2 nectar + about 1 pollen), no aim step |
| 18.4-24.3 to 25.9 | Supremo's flower: pre-position 1.4, ram 0.6, jostle 1.1-2.0, extra press 0-0.66, back-out 0.5, rear spot 1.4, salvo 0.9 (4th pollen out at the end) |
| 24.3-25.9 to 26.5-28.2 | Park dash from the rear spot (2.2-2.3 measured from there) |

- 1.8 to 3.5 s to spare. Three rear-cell salvos: tip 3 possible.

LATE (1 nectar):

| Time | Step |
|---|---|
| 16.8-23.0 | Wait at the rear spot, aimed (about 6.2 s; 21.5 until 2026-12-13) |
| 23.0-24.5 | Mixed salvo (1 nectar + up to 3 pollen) |
| 24.5-26.1 | Fast flower: pass + ram (the ramp is already down) |
| 26.1-27.1 | Jostle, capped at 1.0 s (`C_LATE_JOSTLE_MAX_SEC`, user 2026-12-13) |
| 27.1-27.6 | Back-out |
| 27.6-28.6 | Turn hold, then the closer flower salvo spot (-43.1, 34.8), aiming while driving (`C_LATE_CLOSER_SPOT` ON since 2026-12-13, user) |
| 28.6-29.5 | **Flower salvo, 4th pollen out about 29.5 s** (est; thin margin) |
| (history) | The rows below are the 21.5 s timing with the original rear spot |
| 23.0-28.5 to 29.4 | Fast approach, no extra press, the ORIGINAL rear spot (user, 2026-12-13; `C_LATE_CLOSER_SPOT` off, no turn hold): pass + ram 1.6, jostle 1.1-2.0, back-out 0.5, rear spot 1.4, salvo 0.9 |
| 28.0-28.9 / 28.5-29.4 | Flower salvo: 1st pollen out / 4th pollen out |
| after 28.5-29.4 | **No park expected.** The dash still starts (about 2 s needed, 1.0-1.9 s left); it only scores if the coast carries the robot in. |

Salvo timing from the logs: 22 Daryl/Supremo wall flower salvos (2026-12-10 to 12-12), aim start to the 4th pollen out 0.9-1.2 s, the pollen 0.10-0.21 s apart. With the robot arriving aimed, the 4th leaves about 0.9 s after arrival.

## What was cut for the late case (flower cycle 6.1-7.0 s before, 5.1-6.0 now)

| Change | Saves |
|---|---|
| Rolling ram: pass at y 44, ram limited to 0.45 s (0.6) | about 0.4 |
| Closer flower salvo spot (24.2 in from the back-out, 38.4 before) | about 0.3-0.4 |
| Aim while driving | about 0.2 |
| Launch legs at 1.0 (0.85) | about 0.1 |
| No extra press (LATE) | 0-0.66 |

## ZERO case (user, 2026-12-13; switch `C_ZERO_CASE`, on; built, not run)

Nothing coming in from the nectar swoop means our preload missed and **tip 1 never happened** (the human player puts nectar out only after a tip). Q47 was this case: Clover counted ONE, waited to 23.0 s, launched an empty mixed salvo and never reached the flower salvo.

- **Check** at the rear via (-20, 44): no beam block since the swoop leg started and an empty track, at least `C_ZERO_MIN_SEC` 1.5 s after the swoop started (it waits there if the via comes sooner). A TWO already counted is never ZERO.
- **ZERO**: no seam blind pick, no wait, no mixed salvo. The fast Blue Wall flower (pass at y `C_PRE_Y`, ram `C_RAM_SEC`, jostle capped at `C_ZERO_JOSTLE_MAX_SEC` 1.0 s, back-out, turn hold) and its salvo into the **1st (rear) cell** from spot 4 (-43.1, 34.8) at once: the rear cell is still up, so this makes tip 1.
- **Blind pick back**: via (`C_ZB_VIA_X`, `C_ZB_VIA_Y`) = (-10, 46), south and east of the flower; along the swoop line y 61 from x `C_ZB_START_X` 2 to `C_ZB_END_X` 44 at `C_ZB_POWER` 0.65, heading 0 (intake leading), intake on under a full guard; the audience spot (56, 36).
- **Audience salvo** not before `C_ZERO_AUD_NOT_BEFORE_SEC` 19.5 s (tip 1 swung), mixed allowed (late nectar may come in with the pollen); then the park straight into the zone (no via).

| Time (s) | Step (estimate; legs before 11.3 s measured in Q47) |
|---|---|
| about 11.7 | ZERO decided at the via |
| 11.7-15.2 | Flower: pass, short ram, jostle (cap 1.0), back-out |
| 15.2-16.2 | Turn hold, spot 4, aiming while driving |
| 16.2-17.1 | Flower salvo into the rear cell (tip 1) |
| 17.1-21.0 | Blind pick back to the audience spot |
| 21.0-22.0 | Salvo into the audience cell |
| 22.0-23.5 | Park |

The garden salvo (about 8 s) still goes into the audience cell while it is down: Clover cannot know about the missed preload before then. KAOS's first launch (after their tip detector sees our tip 1 at about 17.5-19.5) lands about the time of our audience salvo.

## Open

- Never run. Check the count lines (`CLOVER COUNT ...`), the beam thread in an auto (its first run in an auto), and the rolling ram's contact speed (the straight approach is what gave the better yield).
- The ramp has not been checked for width: the turn hold assumes it may be as wide as the robot.
- A LATE tip 2 at 22.7 s (the worst KAOS timing) would mean the 21.5 s mixed salvo goes into a tipping cell (G417); 21.5 is the same floor as KAOS Pass.
