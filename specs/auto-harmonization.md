# Bringing Solo, Hat Trick and Blaser's Gambit up to Daryl (plan, 2026-12-10, NOT built)

The user (2026-12-10): every lesson from the Daryl work of 2026-12-08 to 12-10 should go into **Solo**, and so into **Solo Hat Trick**, which extends `AutonSolo`. **Blaser's Gambit** follows. This page lists every change, where it lives in Daryl, where it goes in Solo, and the concerns. Nothing here is built.

**Order (the user):** test Daryl first, then make the update from this page.

## 1. Ground rules for the update

- **Use the shared kit, not copies.** Daryl's pieces live in `DuoKit` (legs, ready moves, launch steps) and `AutonDuoBase` (INIT options). `AutonSolo` is its own `LinearOpMode` with private copies of the older helpers. Solo should create a `DuoKit` (`new DuoKit(telemetry)`; same package) and call its helpers, so later Daryl changes reach Solo and Hat Trick by themselves. This is the same idea as the harmonization rule for the launch. Moving Solo onto `AutonDuoBase` as a whole is a bigger rewrite: not part of this update.
- **Set the kit's static options at INIT, every run.** `DuoKit.aimAlignedDeg`, `DuoKit.aimAcceptOnArrival`, `DuoKit.releaseMarginDeg` and `DuoKit.maps1D` are **static**: they keep the last auto's values in the robot app's process. `AutonDuoBase` sets them for the Duo autos. If Solo uses the kit, Solo must set all four itself at INIT, or it runs with whatever Daryl (or Blaser's Gambit) left there.
- **One switch per item, on by default,** in `AutonSolo`'s `@Config` block, named `S2_*` (Solo's 2026-12 harmonization). Any one can be turned off at the field without a rebuild. Hat Trick inherits them.
- **Mark everything built, not run,** and run Solo (or at least Daryl) once before an event.

## 2. The changes that apply to Solo

| # | Daryl lesson | In Daryl | In Solo today | The change in Solo | Proposed switch |
|---|---|---|---|---|---|
| 1 | **Pusher check off** after every salvo; the encoder re-home brings the arm back instead | `m.setPusherCheckAfterSalvo(DuoAutos.D2_PUSHER_CHECK)` (false), e6fffce. Reason: the 02:41 checks parked the arm 33 deg behind the HOLD while intaking and twice ended aborted, once 170 deg off | not set: the check runs | call `setPusherCheckAfterSalvo(false)` at INIT, logged | `S2_PUSHER_CHECK = false` |
| 2 | **Early spin:** the flywheel starts before the CONFIG lines are written | `AutonDuoBase` `spinBeforeConfigDump()`; `DuoAutos.D2_SPIN_BEFORE_CONFIG`, a822e81 | `setSpinRequested(true)` after the SETUP and CONFIG lines | request the spin first thing after Start, before the config dump | `S2_SPIN_BEFORE_CONFIG = true` |
| 3 | **Preload arm at Start:** the arm goes to launch-ready 141 deg at once with the fast move, during the spin-up and the aim | `m.requestPollenReadyNow(Pusher.LAUNCH_READY_DEG, ...)`, falling back to `m.setNextLaunchApproach()` if refused, a822e81 | `launchReady()` does nothing with `TELEOP_LOAD_CONTROL` on, so the preload turns the full ~400 deg from HOLD (slower than Solo at Novi) | the same two calls before the preload launch | `S2_PRELOAD_ARM_AT_START = true` |
| 4 | **Preload speed wait:** the preload waits only until the wheel is within 15 ticks/s | `m.setNextLaunchWithin(DuoAutos.D_PRELOAD_SPEED_WITHIN)` (15), 822aeb2 | the normal launch band | the same call before the preload | `S2_PRELOAD_SPEED_WITHIN = 15` |
| 5 | **Late ready moves:** the arm stays at HOLD while intaking and moves to 110 deg (four pollen) as late as the predicted arrival allows | `k.readyWhenClose(leg, drive, m, spot, D2_READY_AIM_SEC 0.2, D2_READY_MOVE_SEC 0.5, D2_READY_BUFFER_SEC 0.2, D2_POLLEN_READY_DEG 110)`, fbb1efe and 674da4c | with load control the arm stays at HOLD until each salvo: every salvo turns the full sweep | wrap each launch-spot leg in `readyWhenClose`: launch spot 1 (garden), launch spot 2 (flower), the third launch spot; Hat Trick: rear launch spot 1 (seam) and 2 (wall flower) | `S2_LATE_READY = true`, values shared with Daryl's `D2_READY_*` |
| 6 | **Move on once the last element is out,** this many degrees past its predicted exit, instead of waiting for the whole salvo | `DuoKit.releaseMarginDeg` = `D2_RELEASE_MARGIN_DEG` (15) through `DuoKit.launchStep` / `m.launchUntilOut`, 17d7c0f | each launch waits for the whole salvo (`mechanisms.launch()`) | Solo's launch steps go through `DuoKit.launchStep` with the margin set at INIT | `S2_RELEASE_MARGIN_DEG = 15` (NaN = off) |
| 7 | **Aim accepted on arrival** within a 1.3 deg window | `D2_AIM_ALIGNED_DEG` 1.3, `D2_AIM_ACCEPT_ON_ARRIVAL` true, through `DuoKit.withAimOptions`, fbb1efe | Solo's own `AimAtCell` with the default window | Solo's aims through `DuoKit.withAimOptions` / `withLaunchData`, the options set at INIT | `S2_AIM_ALIGNED_DEG = 1.3`, `S2_AIM_ACCEPT_ON_ARRIVAL = true` |
| 8 | **No ramp-stow waits before a salvo** (the ramp does not block a shot; the 02:41 run stood 0.39 s waiting) | removed in fbb1efe; the ramp stows during the aim and the salvo | `timed("ramp stow (wait)", rampTo(m, false))` before the flower salvo, the third salvo and Hat Trick's wall flower salvo | drop those waits; **keep** the ramp-deploy wait before each flower ram and the final stow at the end (the autos end stowed) | `S2_NO_STOW_WAIT = true` |
| 9 | **Slide ends when the robot stops moving** (at least 0.6 s, then 2 loops under 3 in/s), instead of a fixed time | `k.slideLegUntilStill(..., D2_SLIDE_MIN_SEC, D2_SLIDE_STILL_IN_PER_S, D2_SLIDE_STILL_LOOPS)`, a822e81 | `ramLeg(..., GARDEN_SLIDE_POWER, GARDEN_SLIDE_SEC 1.3)` then `waitUntilFull` (hold 0 s) | use `slideLegUntilStill` with Daryl's values | `S2_SLIDE_UNTIL_STILL = true` |
| 10 | **Back-outs that don't stop** | `k.backOutPassLeg(..., D2_BACKOUT_PASS_TOL_IN 2.5)`, 17d7c0f | `backOutLeg` (stops) for the flower, the wall flower and Hat Trick's wall flower | `backOutPassLeg` with the same tolerance | `S2_BACKOUT_PASS = true` |
| 11 | **Helper passes that don't stop** | `k.crossPassLeg(..., D2_PASS_TOL_IN 4.0)` for the east helper, 17d7c0f | `crossLeg(..., pass=true)` (a pass at the default tolerance) for the helper and the final helper | `crossPassLeg` with Daryl's 4.0 in | `S2_HELPER_PASS = true` |
| 12 | **Pre-positions without a settle** (the ram that follows corrects the rest) | `k.wallPreLegSettle(..., D2_PRE_SETTLE_SEC 0.0)`, a822e81 | `leg("flower pre-position")` and the wall pre-positions with the default settle | `wallPreLegSettle` with 0 s, Daryl's 2.5 in / 4 deg tolerances | `S2_PRE_SETTLE_SEC = 0.0` |
| 13 | **Park right after the last salvo,** no time guard | 694542b | already: the park is tried after the last salvo, whatever the time | none (check it stays so) | none |
| 14 | **Long legs at full power** | `D2_LONG_LEG_POWER` 1.0, 822aeb2 | `CROSS_FIELD_MAX_POWER` already 1.0 | none | none |
| 15 | **Feed wheel still during the preload's wait** (user, 2026-12-10: the 19:36 to 19:39 Daryl runs had the wheel at 0.90 pushing the 4 pollen against the arm at 141 deg for about 1.5 s; the sensors lost 1 or 2 and one pollen was left after the salvo) | `m.holdFeedWheelUntilSalvo(...)` at Start when `DuoAutos.D_PRELOAD_FEED_WHEEL_STILL` (true); the wheel is free again when the salvo begins. Built, not run | the wheel runs with the intake from Start (`TELEOP_LOAD_CONTROL`) | the same call at Start, with item 3 | `S2_PRELOAD_FEED_WHEEL_STILL` |
| 16 | **The preload assumed, not counted** (user, 2026-12-10: "it was loaded with 4, we should not count but assume") | `m.setNextSalvoLoad(DuoAutos.D_PRELOAD_ASSUMED_LOAD, ...)` ("PPPP"): the salvo's count, predicted exits and summary use it whatever the sensors read. Built, not run | the sensors' count (3 or 2 after the ready move) | the same call before the preload launch | `S2_PRELOAD_ASSUMED_LOAD` |
| 17 | **A last nectar is out only when CS4 no longer sees it** (user, 2026-12-10: the 19:48 Daryl run's PPNN salvo hung up at 190 to 206 deg, 3.1 A for 0.25 s, and the last nectar was still at CS4 at 346 deg where the predicted-exit rule (320 + 15) had already moved on; the robot started driving as it left) | `Mechanisms.isLastElementOut`: with a nectar last and `NECTAR_OUT_BY_CS4` (true), the step also waits until CS4 reads no nectar, at most to `NECTAR_OUT_MAX_DEG` 375 past the HOLD. Built, not run | Solo waits for the whole sweep (no early move-on yet; item 6) | comes with item 6: the same `launchUntilOut` | none (Mechanisms switch) |

## 3. Daryl lessons that do not apply to Solo

- **The partial salvo** (`m.launchPartial`, `D2_PARTIAL_*`) and its pre-move and early end: Solo has no partial salvo.
- **The mixed salvo, the assumed PPNN load and its check against the track sensors** (`setAssumedLoad`, `D2_CHECK_LOAD`): Solo launches one kind per salvo.
- **The nectar swoop** and **the rear via point** after it: not on Solo's route. Hat Trick already parks through its own via point.
- **The wall jostle deadline** values: Solo has its own deadlines (section 4).

## 4. Concerns

1. **Daryl's newest pieces have not run.** The time review (a822e81) and the code-review fixes (e6fffce) came after the last Daryl runs (02:24 and 02:41 on 2026-12-10, hub clock). Solo is the auto that ran in six matches at Novi. Hence: Daryl is tested first (the user), the switches in section 2, and one Solo run before an event.
2. **Solo is slower today than at Novi.** Since the load-control change of 2026-12-10 (`TELEOP_LOAD_CONTROL`, not run), every Solo salvo turns the full sweep from HOLD, the preload included. Items 3 and 5 are what win that time back, so they are not optional.
3. **Hive clearance.** Solo's helper leg already passes 2.5 to 3.1 in from the hive bar (Novi logs). Legs that do not stop end early and cut corners; Daryl's 02:41 run rode the hive's foot bar on such a leg. Run the path check (`tools/hive/DuoPathCheck.java`, as for Daryl's legs in 21f6115; Solo's legs to be added to it) on every changed Solo and Hat Trick leg before the field.
4. **The arm still turning while the robot drives on** (item 6 with item 1): after the flower salvo the next step deploys the ramp for the wall flower. Daryl does the same after its salvos. Watch the first run's log for the ramp and the pusher together.
5. **Jostle deadlines become slack.** Salvos ending earlier leave the absolute deadlines (`JOSTLE_DEADLINE_SEC` 23.0, `THIRD_JOSTLE_DEADLINE_SEC` 24.0, `FINAL_JOSTLE_DEADLINE_SEC` 26.5, Hat Trick's `HT_WALL_JOSTLE_DEADLINE_SEC` 25.5) with spare time. Harmless; the first runs show whether to move them later to gather more.
6. **The kit's static options** (section 1): a missed one silently takes the previous auto's value.

## 5. Blaser's Gambit

It already extends `AutonDuoBase` and uses the kit, so most items are a few lines. As of 2026-12-10 it has: no load control (it still uses the launch-ready position, as at Novi), the pusher check on, the default aim options, `releaseMarginDeg` NaN, no early spin, stopping back-outs and the ramp waits. Items 1, 2, 6, 7, 8, 10, 11 and 12 apply directly through `AutonDuoBase` overrides and `DuoKit` calls. Items 3 to 5 apply only if it also moves to load control (decide then). Its garden is the older one-leg garden, not the slide, so item 9 does not apply; moving it to the slide would be a route change, decided separately.

## 6. After the update

- Update [autos.md](autos.md) sections 3, 6a and 6b and the controls doc only if a driver-visible behaviour changes (none of the items above is a binding).
- Remove this page's "NOT built" once built, and keep it as the record of what was carried over.
