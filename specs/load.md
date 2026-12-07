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

**Two nectar and two pollen is the borderline (the user, 2026-12-06).** **The intent is that the robot works with ANY order of two nectar and two pollen.** It is 285 deg by these widths and it just fits. As built, what happens to it depends on the LAST element. **This is an artifact of how the pusher happens to be built, not something that was wanted or designed for:**

- **a nectar last** is pushed round the track correctly (NPPN and PNPN loads were held and launched in the Mixed Salvo Tests of 2026-12-05);
- **a pollen last** (NNPP, NPNP, PNNP) is pushed out into the intake instead of round the track. These three orders do not work, against the intent.

The automatic clear (section 5.3) is the workaround for that artifact, not a goal in itself.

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
| Full | stopping the intake; the launch-ready move by itself; `FULL` on the screen; the end of a gather in an auto; auto-launch when full | three different rules (section 5.4) |
| A nectar is aboard | the nectar wait position of the arm | the load keeper (section 5.3) |
| A problem load | the automatic clear | the load keeper |
| The opponent's nectar is aboard | the warning; the operator rejects (rule G408, [field.md](field.md)) | the track sensors |
| Anything aboard | the dashes and the auto-launch do not start with an empty robot | the track sensors' count |
| How many | `N HELD` on the screen, the launched tally, the log | the track sensors' count |
| Over the limit | nothing yet ([idea-queue.md](idea-queue.md) item 1) | nothing |

## 5. How it is answered today

Everything the robot acts on comes from the four track sensors CS1 to CS4. Nothing counts elements as they arrive (section 5.5).

### 5.1 The track sensors

Each loop, each sensor says what is under it: pollen, red nectar, blue nectar, other, the pusher arm, or nothing ([element-counting.md](element-counting.md) section 1). Written first out first, that is the **load string**, for example `NPPP`.

- **The count** is the number of sensors that see an element, steady for a moment.
- **A nectar is wider than the sensor spacing:** three nectar light all four sensors. Four nectar letters are read as three nectars (`ElementCounter.normalizeLetters`).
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

### 5.4 Full, as built: three rules (a known gap)

| Rule | In the code | Decides |
|---|---|---|
| All four track sensors see an element | `Mechanisms.isFull()` | `FULL` on the screen, the "Full" warning, the end of a gather in an auto |
| One more pollen would not fit | `LoadKeeper.isWidthFull()` | the intake stop in the TeleOp; what the CS1 full flag is judged against in the log |
| Either of the two | `fullTrack` in `Mechanisms` | the launch-ready move by itself; whether the load type may change |

Only the second is the definition of section 2. Until they are one:

- the intake can stop for an NPN load while the screen does not say `FULL`;
- an auto does not end a gather on a load that is full with three elements (the autos gather pollen, so this has not mattered);
- four sensors lit by three nectars reads as full by the first rule, which happens to be right.

**Target:** one full, the definition of section 2, for every user. Not built; the user has not asked for it yet.

### 5.5 What is not used: arrivals

- **CS5** (the entry count) is switched off from 2026-12-06: it misses elements since the intake rework ([element-counting.md](element-counting.md)).
- **The beam break thread** counts passes at the second stage. Logged only.
- **The CS1 full flag** (CS1 covered for 1.0 s with the feed wheel running) is a full signal that does not depend on kinds or widths. Logged only.

## 6. Automatic actions

The user, 2026-12-06: the actions that do not act yet "do not need to be actioned yet". They stay on the list as what the answers are for.

| Action | Needs | State |
|---|---|---|
| Stop the intake when full | full | **on** in the TeleOp, by width |
| Nectar wait position | a nectar aboard | **on** in the TeleOp |
| Automatic clear of an element that does not fit | a problem load | **on** in the TeleOp |
| Hold the load type until the load is confident | firm, and full or an aim lock | **on** in the TeleOp |
| Launch-ready move by itself (pre-ready) | firm, and full or an aim lock | **on** in the TeleOp |
| Launch gate | firm | **on** in the TeleOp |
| Mixed salvo | kind and order | **on** in the TeleOp |
| End a gather in an auto when full | full | **on**, by four sensors lit |
| Opponent-nectar warning | kinds | **on**; the reject is the operator's |
| Auto-launch when full | full | **no source** (it was tied to the CS5 full); not to be actioned yet |
| Lock the pusher when full | full | **off** (`FULL_LOCKS_PUSHER` false) |
| Outtake when over the limit | over the limit | **not built** ([idea-queue.md](idea-queue.md) item 1); not to be actioned yet |

Everything marked on in the TeleOp ran in the practice TeleOps of 2026-12-05 20:13 to 2026-12-06 01:00. None has run in a match.

## 7. Evidence being gathered

There is no truth yet for what the robot really held: 29 hand-typed loads, hand fed with the robot standing, some of them doubtful. Sources being collected to compare the methods:

| Source | State |
|---|---|
| **Video of matches** (the user, 2026-12-06) | to be taken; a view of the intake lets arrivals be counted |
| **The beam break thread** | in the competition TeleOp's log from 2026-12-06 (15 ms; [element-counting.md](element-counting.md) section 2.9) |
| **The CS1 full flag** | in the competition TeleOp's log from 2026-12-06 (section 2.9a there) |
| **The salvo sweep** | an idea: the arm pushes the whole load past CS4 during a salvo, so the log already holds a scan of every launched load ([idea-queue.md](idea-queue.md) item 11). Waits for the video |

## 8. Open

- **Any order of two nectar and two pollen should work (the intent); three of the six orders do not** (a pollen last, section 2). Not being worked on; whether the cure is in the pusher or in how the arm moves is not known.
- The capacity number (270 deg) and the two widths are first guesses. They give the as-built answer to "would one more pollen fit" for every load of three.
- One full for every user (section 5.4).
- How often the snapshot misses an element in a crowded track since the rework: no truth yet.
- Whether a count of arrivals (the beam break) or the CS1 full flag should take over full: waits for the match video.
- A fifth element in the intake is invisible.
