# Element sensing: the track sensors, the entry sensors and their counts

**What this page is.** The reference for the sensors that see elements and for the counts made from them. What the robot is trying to know (how many it holds, what kind each element is, whether it is full), who needs it and which rule is in use is in **[load.md](load.md)**; read that first.

| Part of this page | Sensors | State |
|---|---|---|
| **The track sensors and the slot count** (section 1) | CS1 to CS4 along the track | **in use**: the kinds, the count and full all come from them. Also the pusher check (the track reads empty), the opponent-nectar warning and seeing the pusher arm |
| **The entry count** (sections 2.1 to 2.8, 2.10) | CS5 at the entrance | **switched off 2026-12-06**: it misses elements since the intake rework. Kept as the record of how it was built |
| **The beam break** (section 2.9) | a beam across the second stage | **logged only**, read on its own thread in the competition TeleOp |
| **The CS1 full flag** (section 2.9a) | CS1 with the feed wheel | **logged only** in the competition TeleOp |

**From 2026-12-06 the SLOT count is the count again, and CS5 is dropped as a count** (the user, after the log review below; `Mechanisms.COUNT_BY_ENTRIES` false; in the TeleOp builds from 2026-12-07 22:16, hub clock). Full (`isFull`: the autos' jostle end, the "Full" warning, the non-always-on intake stop), the driver screen's `N HELD` and the launched tally come from the counter on CS1 to CS4. **Since 2026-12-07 full is one rule, `Mechanisms.FULL_BY_FIT`** (the robot is full when one more pollen would not fit, so NPN and NNN are full with three; [load.md](load.md) section 5.4; in the TeleOp builds from 2026-12-07 22:16, hub clock), worked out from the track sensors' letters or the load tracker; `ElementCounter.isFull` (all four sensors lit, section 1.3) is only the fall-back with `FULL_BY_FIT` false. **CS5 is also switched OFF from the same day** (the user; `EntryCounter.CS5_PRESENT` false): nothing reads it, its thread is not started, its columns are empty and there are no `CS5 ENTRY` or `CS5 KIND` lines, no held count or load order is saved or handed from an auto to the TeleOp, and no FULL by entries exists (so the TeleOp's auto-launch when FULL and the lock when FULL have no source). Why: its reads cost loop time for a count nothing uses (a CS5 thread at 20 ms took the TeleOp loop from 26 to 40 ms in the study of 2026-11, section 2). The Intake Count Study still turns it on for itself (the Pusher Calibration Test did too; the opmode was deleted 2026-12-07; it is in git history). The paragraphs below this one describe the entry count as it was built and are kept for the record.

**Why (the logs of 2026-12-05 and 12-06, after the intake rework of 2026-12-03).** CS5 misses elements at its new place:

| Evidence | Result |
|---|---|
| Launch Grid Tuner runs of 2026-12-05, 115 pollen loads in which all four slot sensors read an element; the CS5 color rule (+60 / +30) replayed on its recorded signal | it reached 4 in 13 loads |
| The same runs, 74 nectar loads (the beam break saw the elements pass) | CS5 count 0 in 65 |
| Height of a pass in the summed color | pollen: half the passes under +60 (median +69, a quarter under +34); nectar: median +24, 95 % under +60 |
| A lower threshold (+22 / +12) | 4 in 58 of the 115, under 4 in 40, over 4 in 17 |
| Elements that entered while the count was paused for a salvo | 6 of 590 beam blocks, so the pause is not the cause |
| TeleOps of 2026-12-05 21:57 and 22:00 and 2026-12-06 01:00, 24 launches with a summary line | the CS5 load order was 1 to 3 elements shorter than the launched load in all 24 |

There is no count truth in those runs: the slot sensors are a lower bound. The slot count's own weak points (section 1) are unchanged, and a stale empty reading still makes a false element (section 1.6).

**The entry count was the count the robot relied on from 2026-11-17 to 2026-12-06 and no longer is (REVERSED 2026-12-06: see the top of this page and section 5).** The rest of this paragraph is how it was (team decision, 2026-11-17; built 2026-11-17; first run on the robot in ten practice TeleOps of 2026-11-17, where it undercounted: section 2.7). The slot count undercounts in a crowded track, which is the worse error on this robot, so it no longer says how many are held. One switch ("count by entries", `Mechanisms.COUNT_BY_ENTRIES`) returned the jostle end, the "Full" warning, the non-always-on intake stop and the launched tally to the slot count, in case the entry count misbehaved on the robot; it was switched to false on 2026-12-06. With the switch on and CS5 missing or not answering the robot was never full by it and there was no fall-back: a jostle ended on its deadline and the screen showed a question mark. How the coordinator uses the counts is in [mechanisms.md](mechanisms.md).

**CS5 was switched off in the code from 2026-11-20 to 2026-12-03, ON from 2026-12-03 to 2026-12-06** (the user; counting by color: section 2.10) **and is OFF again since 2026-12-06** (the user; `EntryCounter.CS5_PRESENT` false; see the top of this page). **CS2 is a place in the slot count again since 2026-12-05** (the user; section 1.8): it is back between CS1 and CS3 as a REV Color Sensor V3, the counter reads four sensors (CS1 to CS4), and the launch sensor class (`LaunchSensor`, with its switch `CS2_PRESENT`) is deleted, so CS2 has no switch any more (built 2026-12-05; in every run since that day's 12:10 Intake Count Study). From 2026-11-18 to 2026-12-05 CS2 was off the track and the slot count had three places (CS1, CS3, CS4). With the CS5 switch off the robot runs as if the sensor were not there, with no change to the hub configuration: its object is not built, no thread is started, nothing is written to or read from the sensor, and one log line at INIT says that it is deliberate (`CS5 SWITCHED OFF ...`). **While CS5 is off and `COUNT_BY_ENTRIES` is false (the state since 2026-12-06; in the TeleOp builds from 2026-12-07 22:16, hub clock):**

- **The slot count is the count in use.** The match screen's `N HELD`, FULL (the one rule of `FULL_BY_FIT`), the "Full" warning, the end of a flower jostle in an auto, the intake stop without "intake always on" and the launched tally all come from CS1 to CS4. No held count or load order is handed from the auto to the TeleOp (there is no entry count to save), and the FULL sequence and the TeleOp's auto-launch when FULL, which start from the CS5 entry FULL, have no source.
- **The slot count's other jobs** are unchanged: the pusher check's "the track reads empty", seeing the pusher arm, the opponent-nectar warning, and the `N held (slots)` text of the log lines with the `count` and `slots` columns.
- **CS2 is a place in the slot count** (since 2026-12-05, section 1.8), so its log columns are filled.
- **How it was from 2026-11-20 to 2026-12-03, the Novi Qualifier included (CS5 off with `COUNT_BY_ENTRIES` true, so no count anywhere):** the match screen showed `? HELD`, the robot was never FULL (no FULL sequence, no "Full" warning), a flower jostle ended on its cycle limit or its deadline, no count was handed from the auto to the TeleOp and the launched tally stayed 0. The slot count ran on CS1, CS3 and CS4 (CS2 was on the feed ramp and not recorded: its log columns and the launch summary were empty) for its own jobs only, and nothing acted on its number.
- The Pusher Calibration Test switched both on while it ran and restored them when it ended (the opmode was deleted 2026-12-07; it is in git history). Pit Check reports each switch and whether its sensor is configured.

The Novi Qualifier of 2026-11-21 was played with CS5 off and the entry count in use, that is with no count (the last bullet above). Sections 2, 5 and 6 describe the code as it runs with the switches on; none of it was removed.

Sensor physics and measured signatures: [robot_design/sensors.md](../robot_design/sensors.md).

**The reworked intake and the beam break (2026-12-03, the user).** The intake was reworked into a singulated second stage with CS5 in it and a digital beam break. The beam break counts the elements that go through that stage. It is **read, counted and logged only** (`subsystems/BeamBreak`): `beam_blocked` and `beam_count` in every sample row, `BEAM BREAK` event lines, and a per-salvo line next to CS5's entry count. Nothing in the match code acts on it (CS5's entry count stayed the count until 2026-12-06, then the slot count took over; the beam break is still logged only). Its configuration name is `beamBreak`, on the Control Hub's digital input 3. Which level means blocked: `BeamBreak.BLOCKED_IS_HIGH` is false (a broken beam reads LOW), still marked not verified in the code; the logs agree with it (the first reading was `clear`, pin HIGH, in 54 of the 56 logs of 2026-12-03 to 12-06 that read it; the other two, Shot Consistency Test logs of 2026-12-05 23:49 and 2026-12-06 00:00, started `BLOCKED` with the pin LOW; why was not looked into), and a pass blocks it for 30 to 45 ms (section 2.9). It is read once per loop, so a block shorter than a loop (about 25 to 30 ms) can be missed; the log keeps the shortest block seen. CS5's new position is NOT RECORDED in its geometry. See section 2.9.

## 1. Slot count (CS1 to CS4)

### 1.1 Reading

- **One sensor is read every 40 ms**, in rotation, and never more than one per loop. A full refresh of the four takes about 160 ms, and more when the loop itself is longer than 40 ms (three sensors and about 120 ms while CS2 was on the feed ramp, 2026-11-18 to 2026-12-05). (Each read blocks about 13 ms and the sensors only produce a new value every 100 ms.)
- **In a sweep the order changes** (`ElementCounter.SWEEP_READING`, 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock). A sweep is a salvo, a reject, or the arm's ready move before a launch (the pre-ready move, or a position move while a launch is queued): the load then slides past CS4, which is a second look at what was held ([load.md](load.md) section 7). The owner says when (`setSweep`); the Mixed Salvo Test does the same during its salvo, and the Track Sensor Position Study keeps the sweep on for the whole run, with `SWEEP_CS4_EVERY` set to 4 so that all four sensors are read equally often (it puts the statics back at the end). In a sweep:
  - **CS4 is read on every loop** (`CS4_EVERY_LOOP_IN_SWEEP`, 2026-12-08, the user; in the TeleOp builds from 2026-12-08 18:46, hub clock), and one of CS1 to CS3 as well on every second loop (`SWEEP_OTHER_EVERY` 2): loop by loop CS4, CS4 + CS1, CS4, CS4 + CS2, CS4, CS4 + CS3. Each of CS1 to CS3 is still read once in six loops, as before, so the counter stays valid. A loop with two reads logs two `TR` lines. `SWEEP_READ_PERIOD_MS` (0 = every loop) still sets the period. The Track Sensor Position Study turns this off for its run and keeps its own order;
  - before 2026-12-08 (and with `CS4_EVERY_LOOP_IN_SWEEP` false): a sensor on every loop, CS4 every second read (`SWEEP_CS4_EVERY` 2): CS4, CS1, CS4, CS2, CS4, CS3. In the TR logs that was a CS4 read about every 83 ms, about 18 deg of arm travel apart (9 in 10 within 25 deg, the largest 43);
  - CS4 measures its colour every 25 ms in place of the SDK's 100 ms (`CS4_FAST_IN_SWEEP`). The resolution stays the SDK's 16 bit, a 25 ms exposure at either rate, so the brightness scale and the stored empty reading do not change; the proximity and the distance are not touched. The rate is set by reflection, as for CS5; if that fails CS4 stays at 100 ms and a `SWEEP READING` line says why. It is set back when the sweep ends and when the opmode stops.
  - Why: the arm sweeps at about 320 deg/s, so a pollen is under CS4 for about 0.18 s. Read every 160 to 240 ms, CS4 saw about one value per pollen; now about one every 60 to 80 ms (20 to 25 deg of arm travel).
  - Nothing in the count, the slots or the rules changes. The cost was up to about 5 ms a loop during the sweep, and one hub write at its start and end. With the burst read (below) CS4 on every loop and a standard read on every second loop should cost about the same hub time as the one standard read per loop before; the loop profile (`mech.counter`) of the first run will tell.
- **CS4 is read by one burst read** (`ElementCounter.CS4_BURST_READ`, 2026-12-08, the user; in the TeleOp builds from 2026-12-08 18:46, hub clock), at all times. The SDK's read of a REV Color Sensor V3 is three I2C transactions (the status byte, the 9 colour bytes, the 2 proximity bytes: the about 13 ms of a standard read). The burst is ONE transaction of 15 bytes from `MAIN_STATUS` (status, proximity, IR, green, blue, red), as the CS5 thread read it: about 7 ms with the main loop running in the CS5 study (its 2-byte proximity read alone was about 3 ms).
  - The bytes are turned into exactly the SDK's numbers (Hardware 12.0.0: blue times 1.55, red times 1.07, each over 65535 times the gain; the SDK's alpha formula; the SDK's proximity-to-inches fit, `RevColorSensorV3.inFromOptical`). The shares, the alpha, the distance, the stored empty reading, the limits and the `TR` lines therefore mean what they meant.
  - At all times, not only in a sweep: the burst also clears the sensor's "new colour" status bit, and an SDK read that finds the bit clear hands back its own cached colours, which could be from before the sweep. The pusher check's look for the arm (`armSeenNow`) uses the burst too.
  - Three failed bursts in a row turn it off for the run (a `CS4 BURST READ OFF` line says why; CS4 is then read by the SDK); a single failure reads that turn by the SDK.
  - CS4's reads in a sweep are marked `b` in the `TR` lines (`f` is CS4 read by the SDK at its 25 ms rate). The `TRACK READ log` line at the start says how CS4 is read.
  - Why: the CS4 sweep check ([tools.md](tools.md) section 4.1) decides each element from a group of reads, and a pollen is under CS4 for about 80 deg of arm travel. At about 9 deg between reads (every loop) it gets about twice the reads it got. The chip measures every 25 ms, faster than the loop, so every read is a new value.
- The counter is **valid** only while every sensor has been read within the last 1 s. Callers must not act on it otherwise.
- The four track sensors CS1 to CS4 must be configured, or the counter does not exist (CS2 is needed again since 2026-12-05).

### 1.2 Per-sensor result

Each sensor reports one of: EMPTY, POLLEN, RED NECTAR, BLUE NECTAR, OTHER, PUSHER ARM.

**Presence** (is anything there) is judged against that sensor's own stored empty reading, with separate on and off thresholds so a reading near a threshold does not flicker.

| Test | Turns ON when | Turns OFF only when all are below |
|---|---|---|
| Color shift: distance between the red/green/blue shares and the empty shares | 0.05 | 0.03 |
| Brightness ratio to the empty level (and at least 0.02 above it) | 2.0 | 1.6 |
| Nearer than the empty distance by | 1.5 cm | 0.8 cm |

A new presence state must persist 150 ms before it is reported.

**CS3 does not use the distance test** (`ElementCounter.CS3_PRESENCE_BY_DISTANCE` false, 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock). Its empty distance wanders (section 1.6) and the distance does no work there: all 340 pollen and nectar readings at CS3 in the Mixed Salvo Test logs of 2026-12-05 and 12-06 were present by colour, and a pollen at CS3 is only about 1.0 cm nearer than the empty view, under the 1.5 cm that turns a sensor on. Pit Check judges CS3 the same way (so did Color Sensors Test, deleted 2026-12-07).

**Kind** (what a present object is), tested in this order on the color shares:

1. **Pusher arm** (CS4 only): blue from 0.34 to 0.42, red at most 0.28, green within 0.10 of blue, and no distance condition (changed 2026-11-19, user: CS4's empty view now reads about 3 cm and the arm 2.5 to 3.0 cm, as near as pollen; before: blue at least 0.36, green within 0.06 of blue, at least 4.0 cm away. Pollen's blue is 0.18 to 0.27 and nectar's 0.44 and up, so the color alone separates them). Checked on the robot since: the pusher check, which needs CS4 to read the arm, passed (`PUSHER CHECK OK`) 68 times in the TeleOps of 2026-12-01 to 12-06 ([pusher.md](pusher.md) section 7).
2. **Red nectar:** red at least 0.28, red not below blue (less 0.01), green at most 0.42, blue under 0.34 (relaxed 2026-12-05, user, from the 13:29 study run where nectar sat far from CS2 and CS3 and read red 0.30; was: red at least 0.35, red not below green, blue under 0.30).
3. **Blue nectar:** blue at least 0.40, blue at least 0.04 above green, red at most 0.25 (relaxed 2026-12-05 the same way; was 0.44 and 0.08). Replayed on that run: red nectar right 41 % to 79 %, blue 67 % to 84 %, pollen 99 % unchanged, no read of one kind named another. Nectar of either colour can be asked for with `isNectar(slot)`, `nectarSensors()` and `hasNectar()`; OTHER is not counted as nectar (it is also the edge of a pollen).
4. **Pollen:** green at least 1.5 times blue, red at most 0.35.
   - **At CS1 to CS3 a reading that would be OTHER is a pollen from 1.40 times** (`POLLEN_RELAXED_CS1_TO_CS3`, `POLLEN_RELAXED_GREEN_OVER_BLUE` 1.40; 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock). It applies only to a reading whose colour is away from the empty track's (section 1.4). A pollen squeezed beside a blue nectar reads just under 1.5 (N P P N read as B O P B from CS1: shares 0.26 / 0.44 / 0.30, 1.9 times the empty brightness, 1.7 cm nearer). The limit is not lower because the OTHER readings beside a red nectar reach 1.29, and a nectar taken for a pollen is the worse mistake; there are only 14 such readings, all with the robot standing. Not at CS4: its OTHER is also the arm's edge. Replayed with the empty-colour rule on the 223 OTHER readings of the Mixed Salvo Test logs (shares logged to two decimals): 162 read empty, 23 become pollen (all at CS2 but one; the three with a typed label are the N P P N loads), 38 stay OTHER.
5. Otherwise **other**.

### 1.3 The count

- **Count** = the number of sensors that see an element. The pusher arm is not an element.
- The reported count changes only after the raw count has been steady:

| Change | Must be steady for |
|---|---|
| Rising | 150 ms |
| Rising to 4 (full) | 1000 ms |
| Falling | 300 ms |

The end sensor flickers for about a second while an element moves, hence the windows. A fourth element is reported about 1.3 s after it is first seen.

- **Gap flag:** an element seen without a neighbor on its flywheel side is still moving or a misread. It still counts.
- **Full by the count:** the count is 4 (`ElementCounter.isFull`, with the longer steady window above). It can happen again since 2026-12-05 (CS2 back in the track); with three sensors (2026-11-18 to 2026-12-05) it could not (section 1.8). **This is no longer the rule the robot uses (2026-12-07, the user; `Mechanisms.FULL_BY_FIT` true; in the TeleOp builds from 2026-12-07 22:16, hub clock):** the robot is full when one more pollen would not fit, so NPN and NNN are full with three, and the confirmation (1.0 s steady, with the arm still) comes from that rule, not from this count. `isFull` is only the fall-back with `FULL_BY_FIT` false. The rule, its two answers (`isFullNow` and `isFull`) and its users are in [load.md](load.md) section 5.4 and [mechanisms.md](mechanisms.md) section 7.1.

### 1.4 Things that are kept out of the count

| Situation | Effect |
|---|---|
| The arm is near CS4 (from 70 deg behind HOLD to 70 deg ahead of it) | an OTHER reading at CS4 is taken as the arm's edge and not counted, and it is left out of the load letters too (2026-12-07; before, the letters showed it as `?`, one element more than the count); pollen and nectar readings still count |
| CS1 reads OTHER with its colour shares less than `CS1_OTHER_MIN_SHIFT` 0.08 from its empty baseline (2026-12-05, user: the feed wheel is seen as OTHER; all 28 CS1 OTHER readings in the 17:56 to 18:54 Mixed Salvo Test logs had a shift of 0.071 or less, while pollen at CS1 shifts 0.09 and more) | CS1 reads EMPTY (0 turns it off); CS2 to CS4 are unchanged. Built, not run on the robot; it reaches the production count too |
| CS2, CS3 or CS4 reads OTHER with its colour shares less than `OTHER_MIN_SHIFT` 0.05 from its empty baseline (2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock) | the sensor reads EMPTY: it shows the empty track's colour and is only held "present" by its brightness or distance. Of the 223 OTHER readings with raw values in the Mixed Salvo Test logs of 2026-12-05 and 12-06, 148 were under 0.05 (CS2 51 of 83, CS3 62 of 83); no pollen or nectar reading at any sensor was under 0.062. Hand fed with the robot standing: to be checked on a driven run with the `TRACK RAW` lines. 0 turns it off |
| **Nectar edge** (`NECTAR_EDGE_RULE`, 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock): a sensor reads OTHER, a sensor next to it reads nectar, and not all four sensors hold something | that OTHER is the nectar's own edge and is not an element: it is not counted and not in the load string. The slot text of the log still shows the O. Not applied with all four sensors holding something: then each sensor has its own element, or it is the three-nectar picture below |
| **Lone OTHER at CS3** (`LONE_CS3_OTHER_RULE`, 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock): CS3 reads OTHER and CS1, CS2 and CS4 hold nothing | not an element. An element alone in the track rests at CS4, against the arm |
| A pusher check is running | CS4 is not counted |
| A pusher check is sweeping | no sensor is counted (the arm passes all of them) |
| For 0.8 s after a pusher check | no sensor is counted |
| The pusher is locked | the count is **frozen** at its value; the sensors are still read and logged |

**Pollen and nectar count while the count is ignored (2026-12-08, user; in the builds run from 2026-12-08 21:42, hub clock; `ElementCounter.COUNT_KINDS_WHILE_IGNORED`).** In the four "not counted" rows above (a pusher check, its sweep, the 0.8 s after it, a re-home) a sensor that reads a **pollen or a nectar** still counts; only OTHER and the arm are left out, which is what those rows are for. The arm reads OTHER or PUSHER_ARM, never a pollen or a nectar. Why: in the Solo Hat Trick of 2026-12-08 19:11 (hub clock) two garden pollen read `PP..` and then `..PP` for 2.5 s while the pusher check swept, the count stayed 0, and the launch-ready lock then froze it at 0 (`0 held (..PP)`).

**Four nectar letters are three nectars (2026-12-05, the user: "4 nectars cannot ever physically fit under our 4 color sensors").** A nectar is wide, so three packed nectars (255 deg of the arm) cover all four sensors and the sensors read NNNN. `ElementCounter.normalizeLetters` (used by `sensedLetters`, the load string of the Mixed Salvo Test and of the comp TeleOp's mixed salvo) turns four letters that are all nectar, a `?` beside nectar counting as nectar and at least two definite N, into `NNN`. Every other string is one letter per sensor as read. A four-letter string with three N and a P (NNNP, PNNN) is four elements, a problem load that the clear resolves (tested on the robot by the user, 2026-12-05: it resolves). The 19:45 run read NNNN seven times for three nectars: the automatic clear took one out, the intake took it back in, and it read NNNN again each time.

**A pollen and three nectar letters are a pollen and two nectars (2026-12-11, user; `ElementCounter.PNNN_IS_PNN`, default on; built, NOT run).** Four letters, first out first, of a pollen at CS4 and nectar letters (N, or ? as a nectar's edge, at least two N) at CS3, CS2 and CS1 are read as `PNN` by `normalizeLetters` and by `LoadTracker.normalize`: a pollen and three nectars cannot fit (57.5 + 3 x 85 = 312 deg of the 270). The review of 2026-12-05 to 12-11 found two nectars behind the pollen in 5 of 5 such loads (the CS4 sweep), and none the other way. Two nectar letters behind a pollen are left alone (one nectar in 6 of 21: the evidence is mixed).

### 1.5 Other answers

- Whether CS4 sees the pusher arm now, and how many times CS4 has been read (the pusher check waits for fresh reads).
- The first sensor, from the intake end, that holds the **opponent's** nectar (red for a blue robot, blue for a red one), or none.
- The kind of the element at CS4 (it launches first).
- A compact text of the slots for the log, for example `.-RB`: CS1 to CS4 in the order of their numbers (P pollen, R red nectar, B blue nectar, O other, A arm, a dot for empty). Since 2026-12-05 CS2 shows its own symbol; from 2026-11-18 to 2026-12-05 the second place was always a dash, because CS2 was not a place along the track (the text kept four places so that the tools read alike).
- For each sensor: the latest brightness, distance, shares, and color shift from its empty reading.

### 1.6 The stored empty readings

The empty readings are constants in the code (values in [robot_design/sensors.md](../robot_design/sensors.md)). They cannot be measured at the start of a match because the robot starts loaded. They are re-measured in the pit when the lighting or the track changes.

**CS3's empty distance wanders (found 2026-12-07 in the logs of 2026-12-05 and 12-06).** With the track empty it read 3.4 to 3.9 cm from 17:45 to 19:17, 4.1 to 4.2 cm from 19:39 to midnight, 3.9 cm at 00:13, 3.8 at 00:26, 3.4 at 00:38 and 3.2 at 00:53 and 01:00, against a stored 4.10 cm. Its colour (a shift of 0.003 to 0.006) and its brightness (1.0 to 1.2 times the stored value) did not move. At 3.2 to 3.3 cm the empty view sits on the 0.8 cm release threshold, so once an element had lit CS3 it stayed "occupied" with the empty track's colour and read OTHER: after 10 of the 11 salvos of the 01:00 TeleOp, for 1.4 to 6.7 s, and one salvo was launched on it at an empty track. Why the distance moves is not known (it rose early in the evening and fell after midnight). It is not the mount: the user checked on 2026-12-07 that CS3 is mounted rigidly. The cure in the code is to leave the distance out at CS3 (section 1.2), not a new stored number, which would hold only until the reading moves again.

To catch a stale baseline, while the track reads empty the coordinator logs the four live color shifts once a second, and logs the stored baselines once at the start of every run.

**What a stale baseline does (the Novi Qualifier, 2026-11-21).** CS3's stored empty reading (alpha 0.353, 3.92 cm) no longer matched the sensor: empty, it read alpha 0.575, which is 1.63 to 1.66 times the stored value and above the 1.6 release ratio of section 1.2. So once the first pollen of a run had passed, CS3 never went back to "empty". All day the track read `.-OO` after a salvo (CS3 held "occupied"; CS4 reads "other" while the arm is away from HOLD), the slot count read up to one too high, and the pusher check after a salvo was skipped every time because the track did not read empty in its 2.0 s ([mechanisms.md](mechanisms.md) section 6). The baseline was re-measured that evening (values in [robot_design/sensors.md](../robot_design/sensors.md); run since, from 2026-12-01).

**After any change to a sensor, its mount or the track, measure the empty reading of every slot sensor and compare each with its stored baseline, not only the sensor that was changed.** CS4 had been replaced and re-measured that morning with the Pusher Calibration Test; the same log held CS3's reading and it was not looked at. Pit Check's color sensor step makes the same comparison ([support-opmodes.md](support-opmodes.md) section 1).

### 1.7 Parameters

| Name | Value |
|---|---|
| Read period | 40 ms |
| In a sweep: read period / CS4's share of the reads / CS4's colour rate | every loop / one in 2 / 25 ms (`SWEEP_READING` on, `CS4_FAST_IN_SWEEP` on) |
| Stale after | 1000 ms |
| Presence debounce | 150 ms |
| Count steady: rise / full / fall | 150 / 1000 / 300 ms |
| Capacity | 4 |
| Software gain | 1.0 |
| CS3 presence uses the distance (`CS3_PRESENCE_BY_DISTANCE`) | false |
| An OTHER counts from this colour shift: CS1 (`CS1_OTHER_MIN_SHIFT`) / CS2 to CS4 (`OTHER_MIN_SHIFT`) | 0.08 / 0.05 |
| Pollen from green / blue at CS1 to CS3, for a reading that would be OTHER (`POLLEN_RELAXED_GREEN_OVER_BLUE`) | 1.40 (switch `POLLEN_RELAXED_CS1_TO_CS3` on) |
| Nectar edge rule (`NECTAR_EDGE_RULE`) | on |
| Lone OTHER at CS3 rule (`LONE_CS3_OTHER_RULE`) | on |
| Full rule (`Mechanisms.FULL_BY_FIT`) / confirm / release | on / 1.0 s / 0.3 s (`FULL_CONFIRM_SEC`, `FULL_RELEASE_SEC`: the confirmed answer lets go only after the rule has not held for 0.3 s) |

### 1.8 CS2 is no longer in the track (2026-11-18)

**REVERTED 2026-12-05 (user): CS2 is back in its original place between CS1 and CS3, as a REV Color Sensor V3 again (it was a V2 for a while), and the launch sensor (`LaunchSensor`) is deleted. The counter reads it again and the slot count is four sensors, built 2026-12-05 and run since that day; its stored empty baseline is PROVISIONAL (2026-12-05, from the empty-track rows of the 12:10 Intake Count Study run: alpha 0.126, 5.80 cm; the values from before the move read as "other" with the track empty) and NEEDS A PROPER RE-MEASURE (Color Sensors Test was deleted 2026-12-07 and is in git history; Pit Check reads and compares the track sensors' baselines) ([robot_design/sensors.md](../robot_design/sensors.md)). What follows in this section describes 2026-11-18 to 2026-12-05.**

**CS2 was moved to the top of the feed ramp, past the HOLD position** (team, 2026-11-18), to count launches. Its hub, bus and name are unchanged. The runs of 2026-11-17 still had it in its old place.

**Built 2026-11-18 and run until 2026-12-05, the Novi Qualifier included:** the slot count works with the three sensors left in the track.

- CS2 is not read by the slot count, is never an element, has no empty reading, and is not needed for the counter to exist or to be valid. Its numbers in the log's `COUNTER EMPTY` lines are 0.
- The read rotation is CS1, CS3, CS4.
- The gap flag takes CS1 and CS3 as neighbours.
- The Pit Check asks only that CS2 answers. The Color Sensor Study (deleted 2026-12-07) measured no baseline for it.
- CS2 is read by its own reader instead (section 6.1).

**What follows from three sensors:**

| Effect | Consequence |
|---|---|
| The count is 3 at most | the slot count can never give full. The switch back to the slot count (the top of this page) therefore no longer gives a working "full": the jostle would end on its deadline and the non-always-on intake would never stop. The entry count is the only count that can say full |
| The autos' INIT screen shows the slot count of the preload | it reads 3 with 4 loaded |
| Section 2.7 takes "all four slots read pollen" as "at least 4 aboard" | true for the runs of 2026-11-17 only. From now on three slots reading pollen means at least 3 |
| `tools/logs/launch_stability.py` picks salvos that began with four full slots for its per-pollen figure | it finds none in new logs |

**Not checked on the robot:** that the three track sensors still read as before (the stored empty readings of CS1, CS3 and CS4 are unchanged), and whether the pusher arm, sweeping through the feed ramp, disturbs anything now that CS2 is not masked by the slot count's rules.

## 2. Entry count (CS5)

### 2.1 Sampling

- A **separate thread** reads CS5's raw proximity (one small read) every 25 ms and runs the counting rule on each sample. It starts with the first coordinator update, so nothing is read during INIT, and stops by itself when updates stop for 1.5 s.
- Some of those reads are a **longer read that also returns the color** (section 2.8). It replaces the small read, it is not added to it, and the count gets the same proximity value from either.
- The sensor is put into its fast proximity mode when the counter is built. If that fails the count is useless and the log says so.
- The thread never writes the log. The main loop collects finished entries and the raw samples from it.
- The counter is **healthy** while samples keep arriving; no sample for 0.5 s is reported as not answering.

The period is a trade against the main loop: at 25 ms the thread costs nothing measurable; at 20 ms the loop slowed by several milliseconds.

### 2.2 The empty level

- The empty level is the **90th percentile** of the first second of samples. The empty reading flickers between two neighbouring counts and the percentile makes the level land on the upper one consistently. **The intake must be clear for the first second of a run.**
- Afterwards the level can only be **lowered**: when the last 2 s were quiet (a range of at most 4 counts) and their median is more than 1 count below it. An object parked in front of the sensor can therefore never raise it.

### 2.3 Edge counting (the rule in use)

An entry is the **rise** of the signal:

1. The signal reaches 7 counts above the empty level on one sample: **one entry**, counted at that moment (6 counts held for 2 samples until 2026-11-19).
2. No further entry is possible until the signal has come back to 5 counts above the empty level or lower (2 counts until 2026-11-18, 4 until 2026-11-19; the present levels ran on the evening of 2026-11-19, until CS5 was switched off).

Consequences, both accepted:

- An element that stays under the sensor is one entry for as long as it stays.
- A clump whose elements touch, so the signal never dips to the re-arm level, counts once.

**Why these levels.** A load picked up while driving comes in as one burst of about a second, and between its elements the signal only falls to 3 to 5 counts above the empty level. With the re-arm at 2 the robot counted 1 to 3 for a load of 4, and at 4 it was still low at 8 of 208 loads whose true number is known (section 2.7). At 5 it is low at 2. The rise is 7 on one sample for two reasons from older recordings: a rise of 6 against a re-arm of 5 leaves a single count between them, and an element lying at that height is then counted over and over; and a rise of 7 that must hold for two samples misses weak single elements at the 25 ms sample period.

If the signal stays above the re-arm level for 10 s, a note is logged (an element is parked there, or the empty level has moved) and no entries come until it drops.

### 2.4 Peak counting (the earlier rule, kept behind a switch)

With edge counting switched off, an entry is a local peak of the signal:

- a peak counts when it stands at least 6 counts above its surroundings (prominence), at least 0.06 s after the previous peak;
- **merge rule:** peaks less than 0.4 s apart form a group; a group containing a peak of 45 counts or more counts once (one hard arrival that rings), while a group of small peaks counts peak by peak;
- **valley rule (off by default):** a peak whose preceding valley is more than a set amount above the empty level is rejected, which removes the wiggles of a parked element.

It overcounted in real driving (a parked or rolling element makes several peaks), which is why edge counting replaced it. The recorded test runs still replay through it.

### 2.5 What the coordinator does with entries

- Each entry is logged with its number, its height, the proximity value, and its time. The number is 1 for the first entry of the run and counts every entry, added to the held count or not. Its kind is logged when it arrives, under the same number (section 2.8).
- An entry whose moment fell while the intake was running OUT, or within 0.4 s after, is **not** added to the held count: elements leaving pass the same sensor.
- The **held count** restarts at 0 when a salvo starts or a reject finishes.
- The held count reaching 4 declares **FULL**.
- The driver screen shows the held count, or a question mark when CS5 is missing or not answering.

**The starting load (built 2026-11-17; ran while CS5 was on: eight auto runs of 2026-11-19 and 2026-11-20 started at 4, and 13 TeleOp starts from 2026-11-17 to 2026-11-19 took over the last opmode's saved count).** CS5 only sees elements come in, so the held count does not start at 0 when the load is known:

| Opmode | Held at the first loop |
|---|---|
| An auto | 4, the preload the rules require (a tunable value; 0 for practice without a preload) |
| A TeleOp that follows an auto | the auto's last saved count |
| A TeleOp restarted in a match | its own last saved count |
| A TeleOp with nothing fresh saved | 0 |
| Any other opmode | 0 |

- The autos and the competition TeleOp **save the held count on every loop**, beside the pose ([drive.md](drive.md) section 5). The TeleOp keeps saving it in backup mode.
- A saved count is used only while it is as fresh as a saved pose must be (30 s since 2026-12-10; 300 s before), and it is lost when the robot app restarts.
- FULL is not saved. It follows from the count: an opmode that starts with 4 held declares FULL on its first update. Only the TeleOp in FULL AUTO acts on it.
- Nothing can be counted while no opmode runs. An element that rolls in or out during the transition or a restart is missed, and the next salvo or reject puts the count right.
- The TeleOp's INIT screen shows the count it will start with and how old the save is. D-pad up in INIT discards it, together with the saved pose ([teleop.md](teleop.md)).
- With no CS5 in the configuration nothing is saved or restored.

Two further guards exist and are switched off: requiring the slot count to agree before FULL is declared, and resetting the held count when the slot count has read 0 for a set time.

### 2.6 Parameters

| Name | Value |
|---|---|
| Sample period | 25 ms |
| Empty level measured over | first 1.0 s |
| Edge: rise threshold / re-arm threshold / samples to confirm | +7 / +5 counts / 1 (on the proximity; used only with `COUNT_BY_COLOR` false) |
| Color edge (`COUNT_BY_COLOR` true since 2026-12-03): rise / re-arm | +60 / +30 counts of the summed green, blue and red (`COLOR_EDGE_HI`, `COLOR_EDGE_LO`); the empty level is the median of the first second (the proximity's is the 90th percentile) |
| Edge counting in use | yes |
| Peak rule: prominence / minimum separation | 6 counts / 0.06 s |
| Peak rule: merge height / merge gap | 45 counts / 0.4 s |
| Peak rule: valley limit | off |
| Thread stops after no update for | 1.5 s |
| Thread statistics logged every | 15 s |
| Kinds: in use | yes |
| Kinds: a pass begins at / ends after | +2 counts / more than 2 samples below that |
| Kinds: a pass is closed after its entry (with no entry: after its start) by | 0.5 s |
| Kinds: color read with nothing in front | one read in 8 (every 200 ms) |
| Kinds: empty color level | the median of the last 3 empty color samples |
| Kinds: least rise that can be named | 60 counts (green + blue + red, summed over the pass) |
| Kinds: red nectar / blue nectar | red share 0.55 or more / blue share 0.40 or more (**first guesses**) |
| Kinds: pollen | green share 0.45 or more and blue share 0.20 or less |

### 2.7 Known limits

- The count was characterized with pollen only.
- **It undercounted in its first robot runs** (ten practice TeleOps of 2026-11-17, re-arm at 2). The sensor and its thread were sound throughout: no read errors, the empty level 65 or 66 in every run. But at the 37 salvos where all four slots read pollen, so at least 4 were aboard (count-only mode, loads begun on an emptied track), the entry count read under 4 at 19, 4 at 14 and 5 at 4.
- **With the re-arm at 4 it was still low** (thirteen logs of 2026-11-18, the first with a true number for each load: CS2 at the top of the feed ramp sees every element a salvo launches, section 6). 208 loads, 186 of them 4, the count capped at 4 as the robot uses it: right at 198, low at 8, high at 2.
- **The present levels (rise 7 on one sample, re-arm 5; 2026-11-19) are judged by replay only.** On the same 208 loads: right at 204, low at 2, high at 2, and all 140 loads of the Launch Grid Tuner runs right. The same result comes from tuning on the TeleOps and testing on the tuner runs, or the other way round. Four loads stay wrong under every setting of the rule: their signals look like those of loads with another true number.
- **The price is more overcounting where elements pile up.** Uncapped, the count reads 5 for about one load of 4 in twelve. That does no harm once 4 are aboard, but an extra count that comes before the fourth element shows FULL one early. On the older recordings: the hand-fed study gives 33 to 34 for 31 fed, and the 15:22 TeleOp of 2026-11-14, a run of pile-ups, 40 where the re-arm at 4 gave 29.
- Tried on the same loads and worse: a re-arm on a dip measured against the peak (high at 67 at best), and taking an element that rests under the sensor as a sign of a full track (it rests there in about a quarter of the loads of 4 and of the loads of 3 alike).
- An entry whose moment falls while the intake runs OUT, or within 0.4 s after, is not counted (section 2.5). After a short OUT by the operator this dropped real entries: 11 in the ten runs.
- Elements that touch closely enough that the signal stays above the re-arm level still count once.
- The signal level depends on how the sensor is mounted.
- Whether the entry count alone is good enough to act on has not been proven in matches.
- **The two nectar limits are still the first guesses of 2026-11-17** (red share 0.55, blue share 0.40; unchanged in the code). Nectar was passed by CS5 in its new place on 2026-12-03 and 12-05 (section 2.10), and the limits were not refitted from it, so the load order cannot be trusted for nectar.
- Touching elements that count once get one kind, from the colors of both.
- An element the robot did not see come in (a preload, or one carried from an opmode that had no kind for it) has no kind.

### 2.8 The kind of each entry, and the load order

**Built 2026-11-17; logged on the robot from 2026-11-18 (`CS5 KIND` lines in 54 logs: 2026-11-18 to 11-20, 2026-12-05 and 12-06; how often the kinds were right has not been worked out). Nothing acts on it: it is logged and shown on the verbose screen. It does not run while CS5 is off (since 2026-12-06).**

**Purpose.** The slot sensors name what sits at four places, and miss elements between them. To launch a mixed load of pollen and nectar the robot has to know what it holds **in order**. CS5 sees every element once, as it comes in, so the kinds it gives, in the order of the entries, are the load order.

**Reading the color.**

- The thread's read is the longer read (status, proximity and the infrared, green, blue and red channels in one transaction) in three cases: through the first second of a run, while the empty proximity level is being measured (section 2.2); on every read of a pass, from its beginning until it is closed; and otherwise on one read in 8: seven small reads follow each longer read.
- Every other read is the small proximity read, as before. In the recorded run about a fifth of the reads carried the color.
- The sensor's color is set to produce a new 16-bit value every 25 ms when the counter is built.
- A color value is used only when the sensor reports it as new since the last color read.
- A longer read that fails is followed in the same sample by the small read, so the count misses no sample. The next read is a longer read again.
- If the color setting fails, or three color reads in a row fail, the color is off for the rest of the run: the thread reads the proximity alone, the count is not affected, and every kind is unknown. The log says so.
- The kinds need edge counting (section 2.3). With peak counting there are none.
- One switch turns the kinds off and returns the thread to the small read alone.

**An empty color sample** is a new color value read while no pass is open and nothing is parked (below):

- every one of the first second. The empty proximity level is not known yet, and the intake must be clear for that second anyway (section 2.2);
- afterwards, every one read with the proximity under 2 counts above empty.

**The empty color level** is the median of the last 3 empty color samples, each channel on its own. With two samples so far it is their mean, with one it is that sample. It is fixed at the start of a pass. A pass that begins before there is any empty color sample adds nothing to its sums, and its entry's kind is unknown.

**A pass.**

1. It begins when the proximity is 2 counts or more above the empty level. That is below the count's own threshold of 6, so the color is already being read when the entry is counted.
2. On every new color value of the pass, the rise of each channel over the empty color level is added to that channel's sum. A value read on the sample that ends or closes the pass is added before it ends.
3. It ends when the proximity has been below 2 counts for more than 2 samples in a row. The color is an average over 25 ms and lags the proximity, so the samples just after the element has gone still carry it.
4. A pass in which no entry was counted gives nothing.
5. If the element is still in front 0.5 s after its entry, the pass is closed with what it has, and the element is **parked** (below).
6. A pass that has no entry 0.5 s after it began is dropped, and what is in front is parked the same way.
7. If a second entry is counted before the first one's pass has ended, the first is closed at that moment and a new pass begins for the second, from the same empty color level. A color value read on that very sample belongs to the second.

**Parked.** No pass is open and no empty color sample is taken. It lasts until the proximity has been below 2 counts for more than 2 samples in a row, or until an entry is counted, which begins a new pass on that sample. While it lasts the thread reads as it does with nothing in front: one read in 8 is the longer read, and its color is not used.

**The kind rule.** A channel whose sum is negative counts as 0. The three sums' shares of their total are tested in this order:

| Order | Test | Kind |
|---|---|---|
| 1 | no color value in the pass, or the total rise is under 60 counts | unknown |
| 2 | red share 0.55 or more | red nectar |
| 3 | blue share 0.40 or more | blue nectar |
| 4 | green share 0.45 or more and blue share 0.20 or less | pollen |
| 5 | anything else | unknown |

- Pollen, measured (31 pollen, 2026-11-14): green 0.52 to 0.65, blue 0.00 to 0.13, red 0.31 to 0.46.
- **The nectar limits are first guesses**, from the colors themselves. Every result is logged with its three shares, its total rise and its number of color values, so the limits can be set from the first run with nectar.

**The load order** is a text of one letter per held element, in the order they came in: `P` pollen, `R` red nectar, `B` blue nectar, `?` unknown. The first letter is the element nearest the flywheel, the one a salvo launches first. Empty when nothing is held.

- An entry that is added to the held count (section 2.5) is added to the load order as `?`. Its kind arrives when its pass closes, usually within about 0.25 s and at most 0.5 s after the entry, and replaces the `?`.
- A kind whose entry is no longer in the load (it was not counted as held, or the track has been emptied since) is logged and dropped.
- The load order is emptied whenever the held count restarts at 0.
- A salvo that did not complete puts its elements back in front of whatever has entered since, as it puts the count back.
- A count that starts from a known load (section 2.5) starts with the load order saved with it. The count decides the length: letters beyond the count are dropped, and missing letters are `?`. A letter other than `P`, `R` or `B` is `?`. A preload starts as `????`.
- The autos and the competition TeleOp save the load order with the held count on every loop.

**Where it shows.** The log: one line per kind, the load order on the line of a salvo's start and on the line of the count's start value, and a column in every sample row ([logging.md](logging.md), [mechanisms.md](mechanisms.md) section 14). The verbose screen and the TeleOp's INIT screen. Not the match screen.

**The log lines.** No tool reads them yet. Their form is given here so that the limits can be read off the log of any build in the same way.

- The kind of an entry: `CS5 KIND <n>: <KIND> (shares green 0.58, blue 0.05, red 0.37; rise 412 counts over 9 color samples, 0.21 s) | load order PP?`
  - `<n>` is the entry's number, the one on its `CS5 ENTRY <n>` line (section 2.5).
  - `<KIND>` is `POLLEN`, `RED_NECTAR`, `BLUE_NECTAR` or `UNKNOWN`.
  - The shares have two decimals and the rise none. The time has two decimals and runs from the beginning of the pass to the result.
  - An unknown kind says why, after `; ` and before the closing bracket: `no color sample in the pass`, `no empty color level yet`, `the rise is under 60 counts` or `the shares fit no kind`.
  - When the entry is no longer in the load, the line ends `| not in the load (it was not counted as held, or the track has been emptied since)` in place of the load order.
- An empty load order is written `-` in these lines. In the sample column it is empty.
- The count's start value: `ENTRY COUNT starts at <n> (was <m>), load order <text>: <why>`.
- A salvo's start: the `SALVO started` line ends ` | load order <text> (the first letter leaves first)`.
- Three failed color reads in a row: `CS5 KIND OFF: three color reads in a row failed (<error>): the color is off for this run, every kind is UNKNOWN`.
- A failed color setting gives no `CS5 KIND OFF` line. The `CS5 ENTRY COUNTER started` line ends with whether the kinds are on and with the result of the setting: `color preset applied (16-bit, a new value every 25 ms)` or `COLOR PRESET FAILED (<error>): the kind of an entry will be UNKNOWN`.
- The thread's statistics line (every 15 s) ends `color: <n> reads in all, <n> failed, empty level <green>/<blue>/<red>` (the empty color level, in whole counts), followed by `, OFF` once the color reads were given up, or by `, switched off` with the switch off. The empty level is `-` before the first empty color sample. With the kinds never on (peak counting, or a failed setting) it ends `color: not read`.

**What is left.**

- A run with red and blue nectar fed through the intake, to set the two nectar limits.
- A check of the main loop's time with the color reads on, against a run with them off.
- Whatever is to act on the load order: where the pusher stops between elements, the flywheel position per element, the opponent-nectar warning from CS5 in place of the slot sensors. None of it is designed here.

### 2.9 The beam break (shadow count, 2026-12-03)

- **What it is:** a digital beam break in the singulated second stage. A block is the beam going from clear to blocked; each block is one count (`BeamBreak.count()`). The first reading after the opmode starts is the baseline, not a count.
- **Not used for anything yet.** It does not change the held count, FULL, the jostles or any launch. It is the second opinion that the logs will compare with CS5's entry count.
- **Switch:** `BeamBreak.BEAM_BREAK_PRESENT`, true. A name that is not in the hub configuration also means "not there" (one log line), so the robot runs without it.
- **In the log:** sample columns `beam_blocked` (0 or 1) and `beam_count` (blocks since the opmode started); event lines `BEAM BREAK first reading`, `BEAM BREAK blocked #n`, `BEAM BREAK clear after X ms (shortest so far Y ms)`; and the `SALVO started` line ends with `BEAM BREAK count: n since the last salvo started (m in all, shortest block s ms)`.
- **Limits:** read once per loop, so a very short block can be missed (the shortest block logged shows whether that happens); two elements that touch count as one block; the polarity (`BLOCKED_IS_HIGH` false, a broken beam reads LOW) is marked not verified in the code, though the logs agree with it (see the top of this page); the placement in the stage is NOT RECORDED.
- **Checked by:** the Pit Check ([support-opmodes.md](support-opmodes.md) section 1): configured, reads clear with the intake empty, and a hand-break count.
- **Status:** built 2026-12-03; first read on the robot 2026-12-05 (the once-per-loop count was right in 4 of 32 labelled loads of the Mixed Salvo Tests: a pass blocks the beam for 30 to 45 ms and a loop is 35 to 45 ms).

**The beam thread (`subsystems/BeamThread`; in the competition TeleOp from 2026-12-06; ran there from 2026-12-07 22:16, hub clock, `BEAM THREAD` lines in the TeleOp logs since; LOGGED ONLY).**

- The beam break's input is read on its own thread with the hub's single digital-input command, every `Mechanisms.BEAM_THREAD_POLL_MS` 15 ms in the TeleOp (the user, 2026-12-06; 3 ms in the Mixed Salvo Test and the Intake Count Study). Each read is a hub command of about 3.4 ms and costs the opmode's loop about 2 ms: in the Mixed Salvo Tests of 2026-12-05 the loop was 24 ms (median) with the thread paused and 56 ms with it reading every 3 ms (the 8 loops either side of each start and stop, about 300 loops each). By that figure 15 ms costs the loop about 16 %, 8 ms about 36 %; neither is measured in the TeleOp.
- **The count:** a block that starts less than `BeamBreak.THREAD_MERGE_GAP_MS` 60 ms after the last one ended is the same element (`mergedCount`); `count` is every block. Source: the 29 labelled loads of the Mixed Salvo Tests of 2026-12-05 17:45 to 19:17 (109 elements, hand fed, robot standing): every block counted gave 16 loads right, 11 high, 2 low; a clean pass blocks 30 to 45 ms and most extra blocks are 3 to 7 ms beside a real one; merged at 60 ms: 21 right, 6 high, 2 low. **The period** (the recorded blocks replayed at slower reads, a read up to 7 ms late now and then, 60 ms merge): a real pass blocks the beam 18 ms at the shortest and 30 to 45 ms mostly, so no real pass goes unseen up to 15 ms and 72 to 73 % of the loads are right from 4 to 15 ms; 20 ms 70 % (0.3 % of the passes unseen), 25 ms 67 % (1.2 %), 30 ms 64 % (2.8 %), 35 ms 56 % (6.6 %), 45 ms 38 % (19 %). The 8 loads wrong at the fastest rate are not read-speed errors: five clean passes for four labels (3 loads), a block of 245 to 305 ms (2), a 4 ms block 149 ms from a pass (1), three passes for four labels (1), one load of 90 s with eight blocks.
- **In the TeleOp** (`Mechanisms.setBeamThreadAllowed`, asked by TeleOp - Competition only; master switch `Mechanisms.BEAM_THREAD_ENABLED`): the thread starts at the first loop after Start and ends by itself 1.5 s after the opmode's last loop. `BEAM_THREAD_PAUSE_IN_SALVO` (true) stops the reads while a salvo runs, so an element that enters during a salvo is not counted.
- **In the log:** columns `beam_thr` (elements, merged) and `beam_thr_raw` (blocks); `BEAM THREAD on ...`, `BEAM THREAD blocked #n at clock ...`, `BEAM THREAD clear after X ms ...`, a statistics line every 30 s, and at every salvo `BEAM THREAD COUNT since the last salvo started: n element(s) (m blocks ...) | the once-per-loop beam break saw k | launched load <letters>, the counter c`.
- **Open:** how it counts while the robot drives (no data), what it costs in loop time at 15 ms (read `LOOP PROFILE` in the first run), whether a pass is shorter when the robot takes elements in while driving (the block lengths are in the log), and elements that roll back through the beam.

### 2.9a The CS1 full flag (logged in the competition TeleOp from 2026-12-06)

- **What it is** (`subsystems/Cs1FullFlag`, the Intake Count Study's method, 2026-12-04): with the feed wheel running, CS1 reading an element for `DWELL_SEC` 1.0 s without one clear reading means the track is full. Three flags side by side: raw (CS1 alone), gated (CS1 and the sensors of `GATE_MASK` 12, CS3 and CS4) and conf (the dwell starts at the first pollen or nectar reading).
- **Result so far** (Mixed Salvo Tests of 2026-12-05, labelled loads, hand fed, robot standing): the flag was up in all 24 loads of four that were fed (two more "full" lines are loads labelled again with nothing fed). It was also up in 2 of 6 loads of fewer than four: NPN and NNN, which fill the track by width. The three flags gave the same answer in every load, so the gate changed nothing.
- **In the competition TeleOp** (`Mechanisms.setFullFlagLogAllowed`; ran from 2026-12-07 22:16, hub clock, `CS1 FULL` lines in the TeleOp logs since; LOGGED ONLY): CS1 is not judged while a launch is queued or runs, during a reject, a clear or an outtake, while the arm moves or is more than `CS1_FLAG_MAX_ARM_DEG` 45 deg past the HOLD, nor for `CS1_FLAG_IGNORE_AFTER_SEC` 1.5 s after any of those. Columns `cs1_occ`, `cs1_raw`, `cs1_full` (the gated flag), `cs1_conf`; lines `CS1 OCCUPIED`, `CS1 CLEAR`, `CS1 FULL RAW on`, `CS1 FULL on / off`, `CS1 FULL CONF on`, `CS1 FULL REJECTED by the gate`.
- **Judged at every salvo** against the launched load's width (`CS1 FULL CHECK ...: launched load <letters> by the track sensors, w deg of 270 (FULL / not full) ... -> FULL SEEN / FULL MISSED / FALSE FULL / correctly not full`). Full = one more pollen does not fit (`LoadKeeper.TRACK_CAPACITY_DEG`). This is the track sensors' own reading, not a truth: a video or a count by eye is needed to judge both.
- **Note:** the load keeper stops the intake, and with it the feed wheel, when the track is full by width, so in a full track CS1 is then read with the wheel stopped.

### 2.10 Counting by color (2026-12-03, the user)

**The rule.** The edge rule of section 2.3 runs on the SUM of CS5's green, blue and red counts (raw, from the 15-byte burst read, which is now on every read) instead of the proximity: an entry when the sum is `COLOR_EDGE_HI` (60) over its empty level, the next one after it is back at `COLOR_EDGE_LO` (30) or lower. The empty level is the MEDIAN of the first second (the track must be empty then, as before). Switch: `EntryCounter.COUNT_BY_COLOR` (true); false goes back to the proximity rule. The proximity is still read and logged (`cs5_prox`, `cs5f`), and the summed color is logged as the `cs5s` column in the form of `cs5f` (`sum@-ms`).

**Why.** In CS5's new place (the singulated second stage) its proximity rose only +4 to +9 over its empty level of 95 when elements passed at the intake's speed, and +5 to +31 for elements held in front by hand, so the rise of 7 missed most of them. The summed color rose +63 to +300 on real passes against a quiet noise of at most +25. Intake Count Study runs of 2026-12-03: four elements fed and marked at intake speed (22:06): color counted 4, proximity 1; a hand test with pollen, red and blue nectar: all three kinds gave a color rise, with different mixes of the three channels (pollen about 0.65 / 0.09 / 0.26 of green / blue / red, red nectar about 0.38 / 0.09 / 0.52, blue nectar about 0.29 / 0.67 / 0.04).

**What follows from it.** The kind of each entry (section 2.8) uses the color sum's rise for the start and end of a pass (`COLOR_EDGE_LO` in place of `CLASS_NEAR`). The fifth-element watch (a fifth element under CS5 while FULL) uses the same signal with `Mechanisms.FIFTH_DWELL_COLOR` (60) and `FIFTH_CLEAR_COLOR` (30) in place of its proximity levels. If the color burst fails, the counter cannot fall back to the proximity: it keeps trying and reads as not answering.

**Limits.** The numbers are first ones: four elements at intake speed (all pollen as far as is known), the weakest real passes only just over 60 (63, 72, 80), and nectar only held by hand. Not run in a match. Two elements close together can read as two entries or one (a pair 0.14 s apart counted twice, probably correctly). The color sensor's daylight and ambient sensitivity at an event is not measured. CS5 sits where the elements are weak in proximity, so a closer mounting would help more than any threshold.

**Status:** built 2026-12-03; replay of the Intake Count Study runs through the same code (`EntryPipeline.edgeColor`) gives 9 entries for the 22:06 run, as the study counted. It ran in the TeleOps of 2026-12-05 and 12-06 (six logs, `color edge counting` in the `CS5 ENTRY COUNTER started` line) and in the studies, where it missed elements (the table at the top of this page); not run in a match. CS5 is switched off since 2026-12-06.

## 3. Status

- Slot count: used at Hartland with four sensors. With three (CS2 moved to the feed ramp after the runs of 2026-11-17, section 1.8): built 2026-11-18, used since then and at the Novi Qualifier of 2026-11-21, where a stale CS3 baseline held one sensor "occupied" all day (section 1.6). Four sensors again since 2026-12-05 (CS2 back in the track), run since that day. It is the count again since 2026-12-06 (`COUNT_BY_ENTRIES` false), with full by `FULL_BY_FIT` since 2026-12-07; both in the TeleOp builds from 2026-12-07 22:16, hub clock.
- CS2 at the top of the feed ramp: recorded through every salvo in the runs of 2026-11-18 and 19 (section 6.1). Switched off since 2026-11-20 (the top of this page). Nothing counts launches yet. **Ended 2026-12-05: CS2 went back into the track and `LaunchSensor` was deleted.**
- Entry count: added after Hartland. Peak counting and a first version of the FULL actions ran in practice on 2026-11-14. Edge counting, the count as the robot's only count, the count carried between opmodes and the FULL sequence ran in ten practice TeleOps on 2026-11-17 (six in count-only mode, four acting on FULL), with the re-arm at 2. The re-arm at 4 ran in thirteen logs on 2026-11-18. Rise 7 on one sample with the re-arm at 5 (2026-11-19) ran in four Solo autos that night and has not been examined. **Switched off from 2026-11-20 to 2026-12-03** (not used at the Novi Qualifier), on again from 2026-12-03 to 2026-12-06 (color counting, section 2.10; `ENTRY FULL` lines in 12 logs of 2026-12-05 and 12-06), and **dropped as a count and switched off since 2026-12-06** (the top of this page). What the FULL sequence did in those runs has not been examined beyond the count.
- Counting by color: built 2026-12-03 (section 2.10); ran in the TeleOps of 2026-12-05 and 12-06 and in the studies; not run in a match; CS5 off since 2026-12-06.
- Beam break: built 2026-12-03 with the reworked intake (section 2.9); read, counted and logged only; ran in the Intake Count Study from 2026-12-03.
- Kinds and the load order: built 2026-11-17 from the one recorded run that holds CS5's color (31 pollen). The kinds were logged on the robot from 2026-11-18 while CS5 was on (`CS5 KIND` lines in 54 logs, the last 2026-12-06 01:00); how often they were right has not been worked out, and CS5 is off since 2026-12-06.

## 4. Verification by replay

The counting rule is one pure piece of logic with no robot dependencies, so recorded proximity traces can be replayed through exactly the code the robot runs. A PC check does this against recorded runs with known answers (a hand-fed run of 31 elements, also thinned to the robot's 25 ms; TeleOp runs with known loads) against the driven loads of three of the 2026-11-17 runs, where the slots give the least each load can have held, and against the 208 loads of 2026-11-18 whose true number is known from CS2. Any change to the rule should be replayed before it goes on the robot.

The kind rule and the pass logic are a second pure piece, checked the same way: the recorded pollen run is replayed with the color taken only on the reads where the robot would take it, at 20 ms and thinned to 25 ms (30 of its 31 entries are named pollen, the other is unknown, none is named nectar), and made-up signals cover the nectar kinds, a parked element, touching elements and a pass with no entry. The nectar cases are made up, so they check the logic and not the limits.

## 5. Target T3: the entry count is the count (REVERSED 2026-12-06)

**REVERSED 2026-12-06 (the user): the entry count is no longer the count.** CS5 misses elements since the intake rework (the table at the top of this page), so `Mechanisms.COUNT_BY_ENTRIES` is false and the slot count on CS1 to CS4 is the count again; CS5 is switched off (`EntryCounter.CS5_PRESENT` false). Full is the one rule of `FULL_BY_FIT` since 2026-12-07 ([load.md](load.md) section 5.4). Both are in the TeleOp builds from 2026-12-07 22:16, hub clock. The rest of this section is the record of the target as it stood from 2026-11-17 to 2026-12-06; its "What is left" items are closed or moot.

**Built 2026-11-17, first run on the robot the same day.** This section records what the target was and what was left of it.

**The weakness was** two counts with each consumer choosing its own: FULL and the screen used the entry count; the end of a flower jostle in the autos, the "Full" warning and the non-always-on intake stop used the slot count; the launched tally took the higher of the two. The robot could be full for one purpose and not for another in the same loop. And the entry count started at 0 in every opmode.

**Decision (team, 2026-11-17; reversed 2026-12-06).** The CS5 entry count is the count the robot relies on. The count is remembered from the auto to the TeleOp and through an unexpected TeleOp restart. With CS5 missing or not answering there is no fall-back to the slot count: the Hartland Qualifier was played with practically no count. **From 2026-12-06 the decision is the opposite: the slot count is the count, nothing is remembered from the auto to the TeleOp (there is no entry count to save), and a robot without CS5 has a count.**

**What was built (the pieces that depended on the entry count do not run while it is off).**

| Item | Where |
|---|---|
| Full, for every consumer, is the entry count reaching 4 | the top of this page; [mechanisms.md](mechanisms.md) |
| The launched tally takes the entry count | [mechanisms.md](mechanisms.md) section 3 |
| The count starts from the known load and is saved every loop | section 2.5 |
| One switch back to the slot count for the four consumers that used it | the top of this page |

**What was left on 2026-12-06** (kept as the record):

- The two guards that sit switched off beside the count (slot agreement before FULL; a reset when the slots read 0) are still in the code. They go when the entry count has run in a match.
- The slot count's own windows for "full" (section 1.3) are still computed. They are only used with the switch off.
- **The count ran low in its first runs** (section 2.7), so a load could reach five. The re-arm level was raised for that on 2026-11-18 and again on 2026-11-19; elements that touch closely still count once. The answer to that is in the counting rule and in how the sensor is mounted, not in a second count.
- The counter was characterized with pollen only; it needs a check with nectar. The kinds (section 2.8) need the same run.

**Waits on:** nothing, for the entry count: the decision was reversed. The slot count as the count and `FULL_BY_FIT` as the rule for full (built 2026-12-06 and 12-07) are in the TeleOp builds from 2026-12-07 22:16, hub clock; how well they did has not been worked out from those logs. Two older remarks no longer hold: the true number of each load no longer comes from CS2 in every log (CS2 went back into the track on 2026-12-05, section 6), and the switch back to the slot count gives a working "full" again (four sensors, section 1.8).

## 6. Target T11: CS2 counts what a salvo launches (WITHDRAWN 2026-12-05)

**WITHDRAWN 2026-12-05 (user): CS2 is back in the track and the launch sensor is deleted, so nothing here is in the code or planned; the text below is kept for the record, and the recordings of 2026-11-18 and 19 stay in the logs.** **Decided by the team on 2026-11-18, when CS2 was moved to the top of the feed ramp. Its first two stages are built (the recording ran on 2026-11-18 and 19; CS2 is switched off in the code since 2026-11-20, the top of this page): CS2 has left the slot count and is recorded through every salvo. Nothing counts launches yet.**

**The weakness.** Nothing on the robot sees an element leave. The launched tally is the held count at the start of a salvo, so it is only as good as the entry count, and the entry count has no true number to be judged against (section 2.7). A salvo that leaves an element behind is not noticed.

**Target.** CS2 counts the elements that go up the feed ramp in each salvo: the **launch count**.

| Use | What it replaces |
|---|---|
| The true number of each load, in every log, to judge the entry count's rule | someone counting what each salvo launches |
| The launched tally | the held count at the start of the salvo |
| What is still held after a salvo: the held count less the launch count | the held count restarting at 0 at every salvo |
| A salvo that launched fewer than were held | nothing: it is not noticed today |

The launch count does not declare FULL. It arrives after the elements have gone.

**What has to be measured first.** None of this is known for CS2's new place:

- how high and how long the reading of one launched element is, for pollen and for nectar;
- whether the elements of one salvo are apart in the reading, or run together as the driven loads do at CS5;
- what the pusher arm reads as it follows the last element through, and at which angle;
- how often CS2 must be read to see every element, and what that costs the main loop **during a salvo**, when the loop time sets how exactly the pusher stops.

**Reading.** CS2's standard readings (a new value every 100 ms, read once in 160 ms) cannot follow a salvo, which launches four elements in about 1.2 s. The launch count needs CS2's fast proximity reading, as CS5 has (section 2.1), and only while a salvo runs. In that mode CS2 no longer gives a usable distance, so it could not stay in the slot count.

**Stages.** Each is run on the robot before the next is built.

| Stage | What | Changes behavior | State |
|---|---|---|---|
| 1 | **CS2 leaves the slot count** (section 1.8) | yes: the slot count reads at most 3 | built 2026-11-18; ran until 2026-12-05 |
| 2 | **Record.** CS2 is read fast through every salvo and every sample is logged (section 6.1). The team wanted the data from the competition TeleOp, so this is in the match opmodes and not in a study opmode | only the loop time during a salvo | built 2026-11-18; ran in 33 logs of 2026-11-18 and 19; 2026-11-19: read every 25 ms (was 12.5, 75 % of the hub) and 0.1 s past the salvo (was 0.6), from replaying 324 salvos: the launch peaks are 25 to 50 ms wide, the count holds at 25 ms with peak rule rise 5 / prominence 3, not at 37.5 ms; the last peak is 0.27 s or more before SALVO done |
| 3 | **Count in shadow.** A rule made from the recordings counts in the match opmodes and is logged beside the held count at every salvo. Nothing acts on it | no more than stage 2 | not built: needs recordings |
| 4 | **Use it:** the launched tally, what is still held after a salvo, and a warning for a salvo that launched fewer than were held | yes | not built |

### 6.1 The recording (built 2026-11-18; ran on 2026-11-18 and 19)

A reader of its own, on its own thread, reads CS2's raw proximity (one small read, as for CS5). It counts nothing and nothing acts on it.

- **Sensor setting:** fast proximity mode, set when the reader is built (INIT). If that fails the log says so and the samples are too slow to follow a salvo.
- **Fast stretch:** one read every 12.5 ms from the moment a launch is queued, through the salvo, until 0.6 s after it. **12.5 ms is a first value**: how long a launched element is in view is not known.
- **Otherwise:** one read every 250 ms. These give the empty level (the median of the last 9) and show anything that stays in front of the sensor between salvos.
- The thread starts with the first coordinator update, so nothing is read during INIT, and stops by itself when updates stop for 1.5 s. One switch turns the reader off.
- It runs in every opmode built on the coordinator (the competition TeleOp, the autos, the tuners), wherever a `CS2` is configured.

**In the log.**

- Sample column `cs2f`, the last column of the coordinator's part of every row: every raw sample since the previous row as `prox@-ms`, ms before that row's own time, the form of CS5's `cs5f`. During a salvo the rows are written every loop, so each sample can be set against the pusher's angle.
- `CS2 LAUNCH SENSOR started ...`: the settings, and whether the fast proximity setting applied.
- `CS2 LAUNCH SENSOR fast stretch: ...`, once after every salvo: the number of samples, the real interval (mean, longest, how many late), the read time and its share of the hub, the lowest and highest proximity, the empty level, read errors.

**The cost is not known.** The fast reads take hub time from the main loop while a salvo runs, and the loop time then sets how exactly the pusher stops. CS5's reader at 20 ms cost the loop about 6 ms (section 2.1); this one runs beside it. The first run has to compare the loop time and the pusher's rest position through salvos with the reader on and off, and settle the period.

**What the first recordings have to answer** is the list under "What has to be measured first" above. The held count and the slots at the start of each salvo, already in the log, say roughly how many elements each recording holds; a run with known loads says it exactly.

**Waits on** the first run on the robot.
