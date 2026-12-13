# KAOS Pass auto: plan (2026-12-12; BUILT 2026-12-12 as "Auton - KAOS Pass" (`AutonDuoKaosPass`, [autos.md](autos.md) section 4c), NOT run)

A new auto, **"Auton - KAOS Pass"** (`AutonDuoKaosPass`), for playing with team 8646 KAOS. It is Supremo up to the garden, then different. Supremo itself is not changed. All new values are `K_*` switches in `DuoAutos`; the shared `D2_*` / `S_*` values are reused where noted. Blue frame below; red is mirrored by `forAlliance` as in every duo auto.

## What we ask KAOS

- **No tip detection** in the auto they run with us. Use a fixed delay so their **first element lands at about 6.2 s** into the auto:
  - about **4.5 s** if the delay replaces their tip-detector wait (detect to landing measured 1.6-2.1 s);
  - about **3.0 s** if it sits at the very start of their auto (no-wait landing measured 3.1 s).
- Preload 4 and their flower salvo of 4 go **only into the blue audience cell**. They take the flower near them (the audience-wall flower); the Blue Wall flower is ours.
- **Rare case:** if both preloads land fully (their 4 + our 4 = 8), the audience cell tips at about 8-10 s. Their flower salvo at about 18 s would then be aimed at a down cell, so they should skip it or retarget it.
- **Park:** we may dash into the loading zone along the Blue Wall from the hive side at the very end. They take the far, audience end of the zone.

## What we measured (2026-12-12)

From the Day 1 stream (Woodie Flowers), the user's slow-motion practice video and two 1080p windows:

- **KAOS preload:** 4 launched, **3 stayed** in the cell (Q4 and Q34, 1080p).
- **KAOS timing:** detect to first landing 1.6 s (Q39) and 2.1 s (practice). Their flower salvo starts 12.4-13.1 s after the first salvo; each salvo takes about 2 s.
- **Our tip 1** settles 4.8-5.2 s (Q13, Q25, Q41), 5.8 s worst.
- **Hive tips** (139 tips, both fields): about 1.5 s of creep, then the swing. Median 1.7-2.2 s from first motion to rest, max 3.1 s.
- **Tip weights:** a cell tips at about 8 pollen-weights. A nectar is about 1.7 pollen (3 nectar + 3 pollen tips the starting cell).

## Expected tip 2

- **Likely:** the audience cell holds KAOS 3 + our 3-4 = 6-7, so it does not tip early. KAOS's flower salvo (launching about 18.0-18.7 s) makes 8 with its 1st-2nd element at about 18.9-19.6 s. **Tip 2 settles about 21.1 s typical, 22.7 s worst.**
- **Early (rare):** KAOS 4 + our 4 = 8 at about 8.2 s, so tip 2 settles about 10.5 s.
- The robot cannot see the hive, so the flower salvo waits for a fixed floor: **`K_FLOWER_SALVO_NOT_BEFORE_SEC = 21.5`** (user, 2026-12-12). Reset it from the first real match with KAOS.

## The sequence

Times use Q41's step times; legs marked **(new)** are estimates.

| # | Time (s) | Step | Into / notes |
|---|---|---|---|
| 1 | 0.4-2.3 | Preload 4 (as Supremo) | rear cell; tip 1 settles about 5.1 |
| 2 | 2.3-7.0 | Garden slide and jam kick (as Supremo), then **one straight leg at full power to the audience spot, no east helper** (it sat 0.2 in off this line; user, 2026-12-12), intake on, the arm to launch-ready on arrival | KAOS preload lands about 6.2-8.2 |
| 3 | 7.0-8.2 | **Garden salvo of all 4** (`K_GARDEN_COUNT = 4`, was Supremo's partial 2) | audience cell, now 6-7 |
| 4 | 8.2-9.2 | **(new) Nectar grab, leg:** from the audience spot to the grab start (`K_GRAB_X` about 30, y 44), heading 90 (the intake toward the Blue Wall). Intake at **10 %** (`K_GRAB_INTAKE_POWER = 0.10`), the pusher parked where it **blocks the track** (`K_GRAB_BLOCK_DEG`), so the 2N stay in the intake mouth | — |
| 5 | 9.2-10.2 | **(new) Perpendicular approach** to the Blue Wall at slow power, to y about 55 (the front about 6 in off the wall): the 2N held in the mouth | — |
| 6 | 10.2-10.5 | **(new)** Back off the wall (y 50), still holding | — |
| 7 | 10.5-13.3 | **(new) Carry** along y 50 at heading 180 (front corners at y 56.9, clear of the Blue Wall flower stand at y 66.05), then turn into the corner: **(-57, 57) at heading 135** (the 2N touch both walls), reduced power (`K_CARRY_POWER`) | — |
| 8 | 13.3-13.6 | **(new) Release:** back off one nectar diameter to (-53.5, 53.5) and **outtake gently** (`K_RELEASE_OUTTAKE_POWER`); the 2N roll into the corner | 2N left at about (-63.5, 68) and (-68, 63.5) |
| 9 | 13.6-15.1 | **(new)** Back out to the wall flower pre-position (-23.4, 38), turning to heading 90, the **outtake still running** until clear | — |
| 10 | 15.1-17.5 | Blue Wall flower: ram, jostle, back-out (as Supremo, full guard) | — |
| 11 | 17.5-18.5 | Rear launch spot (-55.6, 26.2) with the flower load | — |
| 12 | 18.5-**21.5** | **Wait** (`K_FLOWER_SALVO_NOT_BEFORE_SEC = 21.5`) | tip 2 settles about 21.1 |
| 13 | 21.5-22.5 | Flower salvo | **rear cell**, about 3 pollen |
| 14 | 22.5-24.5 | **(new) Corner grab:** intake on, into the corner at (-57, 57) heading 135, where we put the 2N (about 1.0 s there), then **turn to heading -90 in place at (-57, 57)** (the footprint needs a 12 in turning radius; the slide start is only 9 in off the walls, too close to turn there), then sideways to the reversed-gather start (-61.2, 62) | — |
| 15 | 24.5-25.6 | Reversed slide along the rear wall to y 12, **full power** (`K_SLIDE_POWER = 1.0`, not Supremo's clock rule) | — |
| 16 | 25.6-28.1 | Aim and **blind salvo** (mixed allowed: 2N + 1-2 pollen) | **rear cell**, about 8 pollen-weights, so **tip 3** about 29-31 s (counts as auto if done before TeleOp) |
| 17 | 28.1-30.0+ | **(new) Park dash, always:** to the via (-20, 44) at heading 15, not stopping, then **straight at 15 deg toward (40, 60)**, never stopping (user, 2026-12-12: the vector points into the zone so the coast carries on along it). The front-left bumper corner enters the zone with the centre at about (16, 54), 37 in past the via; the Blue Wall is 31 in further along the line, more than a coast. Drive set to **FLOAT** for the dash. The via stays: a straight line from the blind salvo clears the hive foot bar by only about 2.5 in. | Bumper in the zone about 30.1 s at full power: the coast should carry it in. |
| 18 | — | Ramp stowed **before** the dash (G403); flywheel stopped. | — |

**Early tip 2 case:** no wait at step 12. The flower salvo runs 18.5-19.5 s, the blind salvo ends about 25.1 s and the dash reaches the zone about 27.1 s, a clean park.

**Why the intake carry, not a launched pass (user, 2026-12-12):** it does not rely on a guessed launch, needs no flywheel brake and spin-up, raises no question about launching elements at the floor, and we know where the 2N are for the corner grab. It costs about 2.3 s against the launched pass, all of it taken out of the wait in the likely case, so the end time is the same.

## Cell counts

- **Audience cell:** KAOS 3-4 + our 4, then KAOS's flower 4 makes tip 2.
- **Rear cell:**
  - flower about 3 pollen;
  - blind 2N + 1-2 pollen, about 4.4-5.4 pollen-weights;
  - total about 7.4-8.4, so tip 3 is likely but not certain.

## Switches (new, `DuoAutos.K_*`)

- `K_GARDEN_COUNT = 4`
- `K_GRAB_X = 30` (to set from where the 2N sit), `K_GRAB_INTAKE_POWER = 0.10`, `K_GRAB_BLOCK_DEG = 90` (the pusher angle that closes the track; user), `K_GRAB_APPROACH_POWER`
- `K_CARRY_POWER`, `K_CORNER_X/Y = -57, 57` at heading 135, `K_RELEASE_BACKOFF_IN` (one nectar diameter, about 5), `K_RELEASE_OUTTAKE_POWER`
- `K_CARRY_ENABLED = true`: off means the 2N go through the track and are launched with the flower load
- `K_FLOWER_SALVO_NOT_BEFORE_SEC = 21.5`
- `K_CORNER_GRAB = true`, `K_CORNER_GRAB_SEC = 1.0`
- `K_SLIDE_POWER = 1.0`
- `K_PARK_DASH = true`, `K_PARK_DASH_TARGET = (40, 60)`, `K_PARK_VIA_HEADING_DEG = 15`, `K_PARK_DASH_FLOAT = true`

## Open items before or while building

1. **Where the 2N sit:** the swoop sweeps y 61 from x 44 to 10 (14 until 2026-12-13) because they are not in one spot; a perpendicular approach only catches what is in front of the intake. Set `K_GRAB_X` from our videos or add a short sideways sweep.
2. **Holding:** the 2N must stay in the mouth with the intake at 10 % and the pusher blocking, through the turn and the carry. Test on our field.
3. **Release:** the back-off and outtake power so the 2N stay near the corner instead of being pushed back out.
4. **Full guard:** the flower stops at 4 held; the blind gather holds 2N + up to 2 pollen.
5. **Opmode list:** add "KAOS" to the States list (comp TeleOp, Solo, Daryl, Supremo, Flower Side, KAOS).
6. **Docs:** a specs/autos.md section, the controls/guide pages if any text changes, and a KAOS partner briefing page.
7. **Pictures:** to-scale plan pictures in robot-logs/plots/kaos-plan (drawn by a scratch script; footprint ROBOT_1, 17.48 x 13.70 in, origin 7.6 in from the back).
8. **Test on our field first:** the grab and carry, the release (do the 2N stay in the corner?), the corner grab and the dash coast distance. Then mark it run.

## As built (2026-12-12)

- The park dash stops at (30, 57.4) inside the zone if there is time (user: come to a stop, rely on the coast only when the auto ends first); the drive FLOATs from the dash on.
- The carry: `Mechanisms.setCarryMode` (HOLD / RELEASE / NONE: the intake at a power scale, the feed wheel still) and `requestCarryBlock` / `requestCarryUnblock` (the arm to K_GRAB_BLOCK_DEG, 90, past its rest spot and back). The intake scale is only written when it changes, so the other opmodes see no extra motor write.
- First guesses to set on our field: `K_GRAB_X` (where our 2N sit), `K_GRAB_INTAKE_SCALE`, `K_RELEASE_OUT_SCALE`, the coast distance.
- 2026-12-12 (user): the block angle is 90, not 141; a 1.0 s dwell after the back-off with the outtake on (`K_RELEASE_DWELL_SEC`), taken from the later wait; the intake stays at 0.10 IN during the carry (`K_CARRY_INTAKE_SCALE`, 0 = stopped).
- 2026-12-12 (user): the intake STOPPED during the carry (`K_CARRY_INTAKE_SCALE = 0`) from the end of the grab's back-off; the intake's grip holds the nectar.
- 2026-12-12 (user): the grab goes to y 60 (`K_GRAB_AT_Y`; the front about 1 in off the Blue Wall) at 0.7 and backs off at 1.0 (`K_GRAB_BACK_POWER`): the wall jams the nectar firmly into the intake.
