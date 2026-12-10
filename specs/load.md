# The load: what the robot holds

This page states what the robot must know about the elements it holds, why, and how it knows it today. The sensors themselves are in [element-counting.md](element-counting.md); what the coordinator does with the answers is in [mechanisms.md](mechanisms.md).

## 1. What this is for

**The goal (the user, 2026-12-06).** At any moment the robot knows its **load**: the elements in the track, in launch order, each one pollen, nectar or undecided. From the load it answers three questions:

1. **How many** elements does it hold?
2. **What kind** is each one, and in what order will they leave?
3. **Is it full?**

These answers exist for two things: to launch a **mixed salvo** correctly (each element at its own flywheel position and speed), and to let the robot **act by itself** (stop taking in, get ready to launch, clear an element that does not fit).

Counting elements as they arrive was a means to this, not the goal (the user, 2026-12-06: "that was just a means to an end"). A sensor or a method is judged by whether it gets full and the kinds right.

## 2. Definitions

| Word | Meaning |
|---|---|
| **Load** | the elements in the track, listed first out first (the element nearest the flywheel, at CS4, is first) |
| **Kind** | pollen, or nectar (red or blue, ours or the opponent's), or **undecided** while the sensors have not settled |
| **How many** | the number of elements in the load |
| **Full** | **one more pollen would not fit** (the user, 2026-12-06). It is not "four elements" |
| **Problem load** | a load of four that the arm cannot push round the track; the fourth element has to come out. It is three nectars with another element, or two nectars in the first three with a pollen last (an artifact of the pusher, see below) |
| **Firm** | an element whose kind has been read long enough to act on |
| **Anything aboard** | the load is not empty |
| **Over the limit** | the robot controls more elements than the track holds (one waits in the intake) |

**Full, in numbers.** The track holds arc length, not a number of elements. The code takes a pollen as 57.5 deg and a nectar as 85.1 deg of the arm's circle (`MixedSalvo.W_POLLEN_DEG`, `W_NECTAR_DEG`) and the track as 270 deg (`LoadKeeper.TRACK_CAPACITY_DEG`, a first guess).

| Load | Width | One more pollen | Full |
|---|---|---|---|
| PPP | 173 deg | 230, fits | no |
| PPPP | 230 deg | 288, does not fit | **yes** |
| NPP (any order) | 200 deg | 258, fits | no |
| NPPP (any order) | 258 deg | 315, does not fit | **yes** |
| NN | 170 deg | 228, fits | no |
| NPN, NNP, PNN | 228 deg | 285, does not fit as built | **yes** as built, with three elements (by intent a fourth pollen would be taken, see below) |
| NNN | 255 deg | 313, does not fit | **yes**, with three elements |

**Two nectar and two pollen is the borderline (the user, 2026-12-06).** **The intent is that the robot works with ANY order of two nectar and two pollen.** It is 285 deg by these widths: over the 270 deg the code uses for the track, but it does fit in practice for the orders with a nectar last (below). As built, what happens to it depends on the LAST element. **This is an artifact of how the pusher happens to be built, not something that was wanted or designed for:**

- **a nectar last** is pushed round the track correctly (NPPN and PNPN loads were held and launched in the Mixed Salvo Tests of 2026-12-05);
- **a pollen last** (NNPP, NPNP, PNNP) is pushed out into the intake instead of round the track. These three orders do not work, against the intent.

The automatic clear (section 5.3) is the workaround for that artifact, not a goal in itself.

**Temporary test, a pollen last allowed (2026-12-08, user; in the TeleOp builds from 2026-12-08 19:15, hub clock; without effect while manual load control is on, section 6): `LoadKeeper.ALLOW_TWO_NECTARS_LAST_POLLEN` true.** To check on the robot whether NNPP, NPNP and PNNP launch in the competition TeleOp: two nectars and one pollen (any order) are not full, so the intake keeps running for a fourth, and two nectars with a pollen fourth is not a problem load, so the automatic clear leaves that pollen in. A fourth nectar after two nectars and a pollen is still a problem load and is cleared; two and two is full once the fourth is in. False restores the as-built answer above. Watch the first loads of these three orders for the pollen pushed out into the intake or a jam.

**What this does to full.** As built, three elements with two nectars are full: a fourth pollen would be pushed out, and a fourth nectar would make three nectars. The 270 deg is the number that gives that answer. If a pollen last were made to work, as intended, those loads would no longer be full for a pollen, the limit would be about 285 deg, and the only loads full with three elements would be NNN.

## 3. Which mistake is worse

| Choice | Ruling |
|---|---|
| Full called too early, or a full missed | **calling full too early is worse** (the user, 2026-12-06). A full signal has to be sure before anything acts on it |
| A nectar taken for pollen, or a pollen taken for nectar | **nectar taken for pollen is worse** (2026-12-05): a nectar launched at the pollen position jams the flywheel, a pollen launched at the nectar position only misses. So an undecided element is treated as nectar |

The ruling of 2026-11-17 that an undercount is the worse error was made for the count, on the intake as it was before the rework of 2026-12-03.

## 4. Who needs each answer

| Answer | Needed by | Answered today by |
|---|---|---|
| The kind and place of every element | the mixed salvo: the arm stops where the kind changes, the position servo and the speed follow each element | the load tracker (section 5.2) |
| The kind of the first element; any nectar at all | the position servo and the speed of a one-sweep salvo; the safe choice when the load is not settled | the load tracker and the track sensors |
| Are the kinds firm | the launch gate: a launch waits for a settled load ([mechanisms.md](mechanisms.md) section 3.2) | the load tracker |
| Full | stopping the intake; the launch-ready move by itself; `FULL` on the screen; the end of a gather in an auto; auto-launch when full | one rule, with a confirmed answer for what cannot be undone (section 5.4) |
| A nectar is aboard | the nectar wait position of the arm | the load keeper (section 5.3) |
| A problem load | the automatic clear | the load keeper |
| The opponent's nectar is aboard | the warning; the operator rejects (rule G408, [field.md](field.md)) | the track sensors |
| Anything aboard | the dashes and the auto-launch do not start with an empty robot | the track sensors' count |
| How many | `N HELD` on the screen (the tracker's load length since 2026-12-07, `~` when not firm), the launched tally, the log | the track sensors' count |
| Over the limit | nothing yet ([idea-queue.md](idea-queue.md) item 1) | nothing |

## 5. How it is answered today

Everything the robot acts on comes from the four track sensors CS1 to CS4. Nothing counts elements as they arrive (section 5.5).

### 5.1 The track sensors

Each loop, each sensor says what is under it: pollen, red nectar, blue nectar, other, the pusher arm, or nothing ([element-counting.md](element-counting.md) section 1). Written first out first, that is the **load string**, for example `NPPP`.

- **The count** is the number of sensors that see an element, steady for a moment.
- **A nectar is wider than the sensor spacing:** three nectar light all four sensors. Four nectar letters are read as three nectars (`ElementCounter.normalizeLetters`).
- **An "other" reading beside a nectar is that nectar's edge** and not an element, unless all four sensors hold something (`ElementCounter.NECTAR_EDGE_RULE`, 2026-12-07; in the TeleOp builds from 2026-12-07 22:16, hub clock). Before, such an edge was held as an undecided element for seconds: a pollen and a nectar were launched as PNN, which reads full with room for two more pollen.
- **An "other" reading with the empty track's colour is nothing,** at every sensor (`ElementCounter.OTHER_MIN_SHIFT` 0.05, 2026-12-07; in the TeleOp builds from 2026-12-07 22:16, hub clock): two thirds of the "other" readings in the test logs were of this kind.
- **A pollen just under the pollen limit is read as a pollen** at CS1 to CS3 (`POLLEN_RELAXED_CS1_TO_CS3`, green from 1.40 times blue, 2026-12-07; in the TeleOp builds from 2026-12-07 22:16, hub clock): a pollen squeezed beside a blue nectar read "other".
- **An "other" reading at CS3 alone is nothing** (`LONE_CS3_OTHER_RULE`, 2026-12-07; in the TeleOp builds from 2026-12-07 22:16, hub clock). CS3 also no longer uses its distance reading, whose empty value wanders ([element-counting.md](element-counting.md) sections 1.2, 1.4 and 1.6).
- **This is a snapshot.** It cannot see an element that has not reached CS1, and a sensor that misses its element makes the load one short.

### 5.2 The load tracker (`subsystems/LoadTracker`)

The sensors flicker: CS2 and CS3 read a nectar as "other" for a moment while the robot drives. The **order** of the elements cannot change, so the tracker keeps one record per element and builds confidence in it.

- **Kind.** A pollen reading adds time to the element's score, a nectar reading subtracts it, an "other" reading changes nothing; the score is held within plus and minus `CAP_SEC` 1.0 s. Pollen at `DECIDE_SEC` 0.15 s or more, nectar at minus that or less, undecided between. Undecided counts as nectar.
- **Turned round.** An element whose sensor has read the opposite kind for `FLIP_SEC` 0.30 s without a break is set to that kind.
- **How many.** The number of occupied sensors, changed only after it has read the same for `COUNT_STEADY_SEC` 0.25 s. Elements are added at the back. When the count drops, one element is removed from the front or the back: the end whose removal leaves the better match with what the sensors read now.
- **Firm.** An element is firm with `FIRM_SEC` 0.30 s of one-sided evidence, or after `FIRM_AGE_SEC` 0.70 s in the tracker. The launch gate also needs the tracker to have been running for `GATE_ACTIVE_SEC` 0.30 s and the sensors not to contradict it.
- **Frozen** while the arm moves, a launch is queued or a salvo runs: the arm itself reads as an element near CS4.
- **Cleared** when a salvo starts.
- `LoadTracker.ENABLED` false returns to the instant reading.

Source: replayed on the 20:13 TeleOp log and the labelled Mixed Salvo Test logs of 2026-12-05, 27 of 32 hand-labelled loads were right, against 21 for the instant reading.

### 5.3 The load keeper (`subsystems/LoadKeeper`, competition TeleOp only)

| Job | Rule |
|---|---|
| **Nectar wait position** | a sensor reads nectar for `NECTAR_WAIT_CONFIRM_SEC` 0.2 s: the arm goes `NECTAR_WAIT_DEG` 30 deg forward of the HOLD, so the last element is not forced out into the intake. It goes back when the track reads empty |
| **Track full by width** | the load's width plus one more pollen passes `TRACK_CAPACITY_DEG`: the intake stops (`TRACK FULL BY WIDTH` in the log). The operator's intake controls override it |
| **Automatic clear** | a problem load (four read, with three nectars, or with two nectars in the first three and a pollen last: the arm would push that pollen out into the intake, section 2) that has stood `AUTO_CLEAR_HOLD_SEC` 0.5 s with the arm at rest: the feed wheel runs backward 2.0 s with the intake stopped, the intake runs out 0.10 s, the wheel runs forward again. One try per load; the other elements stay for the launch |

### 5.4 Full, as built: one rule (2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock)

**The rule** (`LoadKeeper.fitsNoMore`, switch `Mechanisms.FULL_BY_FIT`): the width of the load plus one pollen passes `TRACK_CAPACITY_DEG`. Anything not known to be nectar counts as a pollen, the narrower element, so doubt delays full. (For launching, the same doubt counts as nectar: section 3.)

**The load it reads:** the load tracker's where it runs (the competition TeleOp), the track sensors' steady reading elsewhere (the autos, the tuners).

**Two answers from the one rule,** because calling full too early is the worse mistake (section 3):

| Answer | When it is true | Who asks |
|---|---|---|
| **Full now** (`isFullNow`) | the rule holds on the steady load | what can be undone: the intake stop in the TeleOp, the pre-ready move and the load type, `N HELD` in green on the screen |
| **Full, confirmed** (`isFull`) | the rule has held without a break for `FULL_CONFIRM_SEC` 1.0 s; it lets go after `FULL_RELEASE_SEC` 0.3 s without it | what cannot be undone: the end of a gather in an auto, the "Full" warning, the intake stop of the modes without "intake always on", the lock when full (off) |

- The 1.0 s is the time the four-sensor rule waited since 2026-11-04: a pack of elements sliding along the track lit all four sensors for 0.5 to 1 s at a time.
- Without the load tracker the confirmed answer reads the sensors as they are on each loop, so in an auto with pollen it is what it was before: all four sensors lit for 1.0 s. A salvo ends it as the elements leave.
- With the load tracker both answers keep their value while a launch is queued or a salvo runs, and drop when the track reads empty after it.
- **An arm move restarts the confirmation** (`Mechanisms.FULL_RECONFIRM_AFTER_ARM_MOVE`, 2026-12-07, the user; in the TeleOp builds from 2026-12-07 22:16, hub clock; with the load tracker only, so the autos are as before): while the arm moves, and until the rule has held for `FULL_CONFIRM_SEC` with the arm still afterwards, "full, confirmed" is false. "Full now" is not touched. In the log: `FULL confirmation restarted: the arm moves ...`. The reason is section 5.6.
- In the log: `FULL by fit: the load ... takes w deg ...`, `FULL by fit over`, `FULL CONFIRMED ...`, `FULL no longer confirmed`; columns `full_now` and `full`.

**Replayed on the TeleOp logs of 2026-12-05 22:00 and 2026-12-06 01:00** (the tracker's kinds on every loop): the rule is never true where the earlier pre-ready rule was false. It is later in 94 of 648 loops and 6 of 171 loops, all with an undecided element; 87 of them are one load read as nectar, pollen and one undecided for about 3 s.

**What changed for the robot:**

- the screen shows full for a load that is full with three elements (NPN, NNN), when the intake stops for it;
- three elements that light four sensors (a wide nectar over two) are no longer called full by that alone;
- a load with an undecided element is taken as narrower, so the intake may take one more element before it stops; the automatic clear is the backstop;
- the autos' gather end is unchanged for pollen.

**Before 2026-12-07 there were three rules:** all four track sensors lit (the screen, the autos), the width (the intake stop) and either of the two (the pre-ready move). `FULL_BY_FIT` false brings them back.

### 5.5 What is not used: arrivals

- **CS5** (the entry count) is switched off from 2026-12-06: it misses elements since the intake rework ([element-counting.md](element-counting.md)).
- **The beam break thread** counts passes at the second stage. Logged only.
- **The CS1 full flag** (CS1 covered for 1.0 s with the feed wheel running) is a full signal that does not depend on kinds or widths. Logged only.

### 5.6 How long an answer must stand (analysis of 2026-12-07)

From the four TeleOp runs that log the load tracker (2026-12-05 21:29, 21:57, 22:00 and 2026-12-06 01:00; 53 launches, 113 fully decided answers before a launch was asked for). "Taken back" means the answer later changed in a way an arrival cannot explain (a kind changed, or the count went down, with no salvo or eject between). The check on a launched load is the salvo sweep: the order of kinds that passed CS4 during the salvo. It gives no reliable count (one sensor is read per loop, about one read per 50 deg of arm travel), it cannot see an element already past CS4, and it is not video.

| The answer had stood at least | Answers | Taken back later, any cause | Taken back with the arm still |
|---|---|---|---|
| 0 s | 113 | 26 % | 11 % |
| 0.25 s | 102 | 24 % | 9 % |
| 0.5 s | 85 | 21 % | 5 % |
| 1.0 s | 70 | 21 % | 1 answer |
| 1.5 s | 51 | 24 % | 0 |
| 3.0 s | 28 | 18 % | 0 |

- **Sensor flicker settles within about a second with the arm still.** The 0.25 s steady answer is wrong about 1 time in 11, an answer that has stood 1.0 s about 1 in 70. This supports `FULL_CONFIRM_SEC` 1.0 s.
- **An arm move takes answers back whatever their age.** 17 of the 29 came with an arm move (the pre-ready move, the nectar wait, the firm hold), on answers that had stood 1 to 11 s. Of 56 arm moves under a decided answer 10 changed it: 0 of 14 with one element, 3 of 13 with two, 3 of 17 with three, 4 of 12 with four. Hence the restart of section 5.4.
- **Larger answers are weaker.** Stood 0.5 s or more: one element 0 of 30 taken back, two 4 of 18, three 7 of 22, four 7 of 15.
- **An undecided element either resolves fast or not by waiting.** 112 of 148 were over within 0.5 s; 26 lasted 1 s or more (one 16 s). Those were: an "other" beside a nectar that was the nectar's edge (the rule of section 5.1); a lone "other" at CS3 with an empty track (CS3's distance, section 5.1); and a real nectar at the back that did not go with the salvo and was launched alone next (2026-12-05 22:00, launches 4 and 11). The last kind is not solved.
- By the sweep, about 12 of the 53 launched loads were not what passed CS4; most were of these three kinds and had stood for seconds.

## 6. Automatic actions

**Since 2026-12-09 late the competition TeleOp switches these off** (`TeleOpCompetition.MANUAL_LOAD_CONTROL`, user; ran 2026-12-10 00:19 and 01:47, hub clock; the Solo, Solo Hat Trick and Daryl autos call the same `Mechanisms.setManualLoadControl` since 2026-12-10, where the load keeper never acted anyway and the call governs the feed wheel): the load keeper, the fifth-element outtake, and the feed wheel's full-track stop do not act there (the pusher checks stay); the intake is IN unless the operator outtakes and the feed wheel follows it forward only. See [teleop.md](teleop.md) section 7.1. The autos keep what this section describes.

The user, 2026-12-06: the actions that do not act yet "do not need to be actioned yet". They stay on the list as what the answers are for.

| Action | Needs | State |
|---|---|---|
| Stop the intake when full | full | **on** in the TeleOp |
| Nectar wait position | a nectar aboard | **on** in the TeleOp |
| Automatic clear of an element that does not fit | a problem load | **on** in the TeleOp |
| Hold the load type until the load is confident | firm, and full or an aim lock | **on** in the TeleOp |
| Launch-ready move by itself (pre-ready) | firm and full (not an aim lock alone, from 2026-12-07: an arrival would end up behind the arm) | **on** in the TeleOp |
| Launch gate | firm | **on** in the TeleOp |
| Mixed salvo | kind and order | **on** in the TeleOp |
| End a gather in an auto when full | full, confirmed | **on** |
| Opponent-nectar warning | kinds | **on**; the reject is the operator's |
| Auto-launch when full | full, confirmed | **not connected** (it was tied to the CS5 full; the confirmed answer of section 5.4 is its source when wanted); not to be actioned yet |
| Lock the pusher when full | full | **off** (`FULL_LOCKS_PUSHER` false) |
| Outtake when over the limit | over the limit | **not built** ([idea-queue.md](idea-queue.md) item 1); not to be actioned yet |

What is marked on in the TeleOp ran in the practice TeleOps of 2026-12-05 20:13 to 2026-12-06 01:00 in the form it had then (the load keeper, the nectar wait, the width stop, the automatic clear, the load type hold, the launch gate, pre-ready and the mixed salvo all have lines in four to six of those logs). What was changed on 2026-12-06 and 2026-12-07 has been in the TeleOp builds since 2026-12-07 22:16 (hub clock; 31 TeleOp logs from then to 2026-12-10), and its evidence has not been gathered from those logs on this page: full by the one rule (`FULL_BY_FIT`), the confirmation restart on an arm move, the exclusion of an aim lock from pre-ready, and the slot count as the count (CS5 off). The end of a gather in an auto by the confirmed full was in the autos run on 2026-12-08 and 2026-12-10 (Solo, Solo Hat Trick, Daryl); whether a jostle ended by it has not been read from those logs. None of it has run in a match.

## 7. Evidence being gathered

There is no truth yet for what the robot really held: 29 hand-typed loads, hand fed with the robot standing, some of them doubtful. Sources being collected to compare the methods:

| Source | State |
|---|---|
| **Video of matches** (the user, 2026-12-06) | to be taken; a view of the intake lets arrivals be counted |
| **The beam break thread** | in the competition TeleOp's log from 2026-12-06 (15 ms; [element-counting.md](element-counting.md) section 2.9) |
| **The CS1 full flag** | in the competition TeleOp's log from 2026-12-06 (section 2.9a there) |
| **The salvo sweep** | an idea: the arm pushes the whole load past CS4 during a salvo, so the log already holds a scan of every launched load ([idea-queue.md](idea-queue.md) item 11). From 2026-12-07 CS4 is read more often during the sweep and every read is logged raw ([element-counting.md](element-counting.md) section 1.1; in the TeleOp logs from 2026-12-07 22:16, hub clock, and from 2026-12-08 18:46 as the CS4 burst read on every sweep loop), and `tools/logs/load_fit.py sweep` reads the load from it ([tools.md](tools.md) section 4.1): the kinds in order and the counts behind the first change of kind; the count of the first run is not in the sweep. Waits for the video |

### 7.1 The load fit: a PC replay, not on the robot (2026-12-07)

The letters are read one sensor at a time. The fit asks instead which loads can explain all four readings at once, given where the sensors are, where the arm is, and how wide a pollen and a nectar are. It answers with every load that fits, so it also says when it cannot tell.

- **Packed and loose (the user, 2026-12-07).** Three or four elements are pressed against the arm's back by the feed wheel, so their places are known. One or two roll freely, so one can sit between two sensors.
- **A second look by moving the arm** is valid only with three elements aboard (the user): the move to the 30 deg wait then also makes room for a fourth, except with three of a kind.
- **State.** `tools/logs/load_fit.py` replays logs ([tools.md](tools.md) section 4.1). On the 20 typed-label launches it is wrong in none, right and sure in 14; today's letter rules are right in 18. Its doubt is between three and four elements at the 30 deg wait.
- **It waits on the sensor angles.** Only CS4's is known (326.7). The labelled logs leave CS2, CS3 and the arm's back each 30 to 70 deg of room, and the fit's answers move with them (27 to 56 % right and sure). Nothing of the fit is built on the robot until the angles are measured. For that: the CAD (asked for), and the Track Sensor Position Study, a bench opmode built 2026-12-07, rebuilt twice the same evening, the arm pushing the pollen forward from under CS1, and not yet run ([support-opmodes.md](support-opmodes.md) section 3.2).

## 8. Open

- **The sensor angles of CS1 to CS3 are not measured** (section 7.1); the arm alone cannot measure them, since those sensors do not see it. The Track Sensor Position Study is built for it (rebuilt twice on 2026-12-07 after its first backward run failed: the arm now pushes the pollen forward from under CS1, as in a salvo) and waits to be run; the CAD gives CS1 106, CS2 165, CS3 250, CS4 323 to compare with.
- **Any order of two nectar and two pollen should work (the intent); three of the six orders do not** (a pollen last, section 2). Not being worked on; whether the cure is in the pusher or in how the arm moves is not known.
- The capacity number (270 deg) and the two widths are first guesses. They give the as-built answer to "would one more pollen fit" for every load of three.
- How often the snapshot misses an element in a crowded track since the rework: no truth yet.
- Whether a count of arrivals (the beam break) or the CS1 full flag should take over full: waits for the match video.
- A fifth element in the intake is invisible.
- A nectar at the back that is read but does not go with the salvo (section 5.6). Explained 2026-12-07 (the user): it arrived while the arm stood forward at a ready position and ended up behind the arm. The early move no longer happens for an aim lock alone ([mechanisms.md](mechanisms.md) section 3.3); not yet seen on the robot. Counted as a pollen for full, such an element lets the intake run on with N, P, N aboard.
- With all four sensors holding something and an "other" between a pollen and a nectar, the sensors cannot tell three elements (P, a nectar over two sensors, P) from four (N, P, P, N with a pollen read as "other"): it is kept as an element.
- An arm move can hide the front element from CS4 (the tracker then drops one): three launches went one pollen short on the tracker's word after the pre-ready move; whether the element was there is not known without video.
