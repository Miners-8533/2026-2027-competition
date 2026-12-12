package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * A salvo for a load of mixed pollen and nectar (written 2026-12-05; in the Mixed Salvo Test from 17:00 and in the TeleOp from 20:13 that day, hub clock): the arm goes forward in one piece per run of one type and stops ONLY where the type changes, where the flywheel position servo and the
 * flywheel speed are changed before the arm goes on. A pollen launched from the nectar position is no good and a nectar at the pollen position jams (user, 2026-12-05), so every element is launched with the servo and the speed of its own type.
 *
 * The plan: the load (first out first) is cut into groups of one type. Group g is a move of the arm, with the servo and the speed set for its type and the flywheel inside its band, to (the predicted exit of its LAST element + MARGIN_DEG),
 * or, for the last group, to FINISH_DEG (380 as set; 400 = what a pollen salvo does: the HOLD behind the arm plus 400, so the arm rests about 40 deg past a HOLD). Everything is measured from the HOLD nearest the arm when the salvo starts.
 *
 * The predicted exits are the arc-length model of the Mixed Launch Study (tools/logs/arc_length_fit.py, model B) plus OFFSET_DEG. The 2026-12-05 study logs (16:40, 750 ticks/s) put the exits within 0 to 4 deg of it for most elements and up to 12 deg early for an
 * element that sat close behind the one in front of it (the exits then came only 45 to 49 deg apart, against 56 to 65 predicted); the closest next exit seen was 40 deg after the previous one. MARGIN_DEG 15 puts a stop past the last exit of a group (late by up to 8)
 * and well short of the next group's first exit.
 *
 * The owner calls pusher.update() and flywheel.update() every loop and {@link #update} after them; while the salvo runs, this class sets the flywheel's target (the pollen speed, or the nectar speed while the servo is at NECTAR) and the servo.
 * The load order is given by the caller: typed in, in the Mixed Salvo Test's first runs; read from the track sensors CS1 to CS4 since 2026-12-05, in that test (SENSED_ONLY) and in the TeleOp (Mechanisms).
 */
@Config
public class MixedSalvo {

    /** The arc-length model (arm degrees; tools/logs/arc_length_fit.py, model B, 2026-11-16): the angle past the HOLD at which an element resting on the arm leaves, each type's width, and how much shorter the element on the arm counts. */
    public static double C_POLLEN_DEG = 358.1, C_NECTAR_DEG = 340.2, W_POLLEN_DEG = 57.5, W_NECTAR_DEG = 85.1, ON_ARM_SHORTER_DEG = 10.6;
    /** Added to every predicted exit (2026-12-05: -20 puts pollen within about 3 deg at 750 ticks/s). */
    public static double OFFSET_DEG = -20.0;
    /** A stop at a type change is this far past the predicted exit of the last element before it. */
    public static double MARGIN_DEG = 15.0;
    /** The last group's move ends this far past the HOLD the salvo started from (400 = a pollen salvo). */
    public static double FINISH_DEG = 380.0;
    /**
     * FAST MOVES (2026-12-05; in the runs from 21:57 that evening, hub clock): the 21:29 TeleOp run's group moves took 0.9 to 1.6 s for 45 to 208 deg because the arm's profile was limited by its ACCELERATION (400 deg/s2: a 160 deg move is a triangle
     * that peaks at about 250 deg/s, under the 400 cap), with only 0.3 to 0.5 A drawn. These replace PID_MAX_SPEED_DEG_S, PID_MAX_ACCEL_DEG_S2 and PID_MAX_POWER for the salvo's moves only (the feed-forward at 500 deg/s is
     * about 0.43 of power at 11 V, so the cap of 0.45 left no room for the feedback). FAST_MOVES false returns to the plain profile. The one-sweep salvos already ran 316 to 580 deg/s.
     */
    public static boolean FAST_MOVES = true;
    public static double MOVE_SPEED_DEG_S = 500.0, MOVE_ACCEL_DEG_S2 = 1000.0, MOVE_MAX_POWER = 0.65;
    /** The LAST move ends loosely (the arm only has to be clear of the last element; the return to the HOLD follows): arrived within this many degrees and slower than this, no waiting to settle at 1 deg. */
    public static double TAIL_TOL_DEG = 6.0, TAIL_DONE_SPEED_DEG_S = 120.0;
    /**
     * LOOSE STOPS (2026-12-05; in the runs from 2026-12-06 00:38, hub clock): the stop between two groups also ends loosely. The stop is the last exit + MARGIN 15 and the next element's exit is 50 deg or more beyond it, so the arm does not have to
     * settle at 1 deg: in the 22:00 log group 1 took 0.97 s for 44 deg (the profile needs about 0.45 s) because the arm overshot 5.7 deg and came back to the 1 deg band. The move ends within STOP_TOL_DEG and slower than
     * STOP_DONE_SPEED_DEG_S (the next move starts with the arm's own speed). The next group still waits for the servo and the flywheel's band, so the gain is the part of the settle they do not already cover. LOOSE_STOPS false: 1 deg.
     */
    public static boolean LOOSE_STOPS = true;
    public static double STOP_TOL_DEG = 5.0, STOP_DONE_SPEED_DEG_S = 100.0;
    /**
     * EARLY FLIP (2026-12-05; in the runs from 2026-12-06 00:38, hub clock): at a type change the servo and the flywheel's new speed used to be commanded only after the arm had stopped and settled (0.2 to 0.3 s in the 21:29 log), and then the salvo
     * waited 0.3 to 0.7 s for the servo's travel and for the flywheel to reach its band (nectar to pollen: the wheel has to coast down 100 ticks/s). Now both are commanded together when the arm comes within
     * EARLY_FLIP_DEG of the group's stop (the last exit + MARGIN, so at least 11 deg past the predicted exit with the default), while it is still decelerating; the next group starts as soon as the move has settled and
     * the servo and the band are ready. EARLY_FLIP false returns to commanding both after the settle.
     */
    public static boolean EARLY_FLIP = true;
    public static double EARLY_FLIP_DEG = 4.0;
    /**
     * THE CS4 GATE (2026-12-07, user; built, NOT run): at a type change the early flip (and the next group) used to wait only for the arm's ANGLE, the predicted last exit + MARGIN_DEG. In the TeleOp of 2026-12-07 23:15 the elements left
     * later than the model says (CS4 still read the nectar at arm 158 to 174 deg, exit predicted 131, in the NPPN; up to 289 deg, exit predicted 273, in the PPNP), the servo and the speed flipped under it, and the nectar entered the wheel at
     * the pollen position and stalled it: both jams of that run. Now the flip waits until CS4's last reads (ElementCounter.readSlot, without the 150 ms presence debounce) show something other than the group's type, CS4_GONE_READS fresh
     * reads in a row (EMPTY or the other type; OTHER, an element's edge, counts as still there). If the arm has come to the stop and CS4 still shows the element, the arm creeps on at CS4_CREEP_SPEED_DEG_S for at most
     * CS4_CREEP_MAX_DEG past the stop (the next element exits 40 deg or more after this one) and stops where CS4 shows it gone; after the creep the salvo goes on as before, and the log says so. Without a counter, or with CS4_GATE
     * false, nothing changes. The gate applies at every type change; the last group has none.
     */
    public static boolean CS4_GATE = true;
    public static int CS4_GONE_READS = 1;
    public static double CS4_CREEP_MAX_DEG = 28.0, CS4_CREEP_SPEED_DEG_S = 100.0;
    /**
     * CREEP FAIL STOPS (2026-12-08, user; built, NOT run): when the creep has reached CS4_CREEP_MAX_DEG past the stop and CS4 still reads the group's type, the salvo STOPS there (FAILED, the arm holds where it is, the servo
     * and the speed stay those of the group) instead of going on with the next group's position and speed under the element. TeleOp 2026-12-08 19:25 (hub clock) salvo 15 (PNNN): the pollen still read at CS4 after the creep to
     * 135 deg, the salvo went on, and the pollen most likely left at the nectar position and speed (a miss); the other way round a nectar would meet the pollen gap (a jam). The next launch press reads the load again. false: go on as before.
     * OFF since 2026-12-08 late (user): on the robot from the 18:42 build (TeleOps 19:46 to 21:12, hub clock) it failed 4 mixed salvos (19:46, 19:53, 20:14, 20:57), each leaving the arm 221 to 258 deg past the HOLD with
     * elements on the track; the next launch-ready move then went forward the long way through them at pollen settings: flywheel jams at 19:53 and 20:14 and two at 20:57, an empty mixed salvo at 19:46.
     */
    public static boolean CS4_CREEP_FAIL_STOPS = false;
    /**
     * FLIP WAITS FOR THE NECTAR'S DIP (2026-12-08, user; built, NOT run): after a NECTAR group CS4 reading the nectar gone is not enough, because the nectar still has to travel from CS4 into the wheel. TeleOp 2026-12-08 19:25 (hub clock) salvo 8
     * (NPNN): CS4 read the nectar gone at 111 deg (75.36 s), the servo flipped to POLLEN at 122.8 deg (75.40 s), and the wheel only fell (1480 to 1260 and 1140, DIP 336) at 75.67 s: the nectar met the closing pollen gap.
     * Now, after a nectar group, the flip (early or at the next group's start) also waits until the wheel has fallen FLIP_DIP_TICKS below the highest speed since CS4 read the nectar gone (the nectar is in the wheel), then
     * FLIP_AFTER_DIP_SEC more; if no such dip comes within FLIP_DIP_MAX_SEC the flip goes ahead and the log says so (WARNING). Pollen groups are not held (a pollen at the nectar position is a miss, not a jam, and pollen dips are
     * often too small to see). Without a speed reading (the encoder lost, open loop) nothing waits. FLIP_WAIT_DIP false: as before.
     */
    public static boolean FLIP_WAIT_DIP = true;
    public static double FLIP_DIP_TICKS = 40.0, FLIP_AFTER_DIP_SEC = 0.10, FLIP_DIP_MAX_SEC = 0.50;
    /**
     * The LAUNCH-READY angle depends on the load (2026-12-05, user): the arm parks this far short of the FIRST element's predicted exit. The old constant (Pusher.LAUNCH_READY_DEG 141) came from pollen salvos only; for a load with nectar the first element
     * leaves much earlier (NNNN about 75 deg, PNPN 121, PPPP 176; a single element 320 to 338), so 141 would park the arm at or past it. 30 = the worst early exit measured (12 deg, the 2026-12-05 study) + the overshoot of a forward seek (up to 12) + 6.
     * 70 since 2026-12-07 (user, after the TeleOp of 22:16): at 30 the arm parked ON the point where it first touches the rear element. In that TeleOp the stack read one element less in every ready move with a full track (all five of the four-element loads, and one three-element NNP), at an arm angle 30 to 51 deg before the first exit
     * (four pollen 125 to 138 at exit 176, PNPP 116 at 149, NPPP 127 at 158, NNNP 73 at 103, NNN 127 at 161, NNP 140 at 188): the arm pushed the stack and a ball went up the feed ramp into the flywheel. 70 leaves at least 19 deg behind the worst contact (51); the cost is about 0.1 s of arm travel. Not run.
     */
    public static double READY_MARGIN_DEG = 70.0;
    /**
     * The highest launch-ready angle (2026-12-07, built, NOT run; 0 = no cap). TeleOp 2026-12-07 22:52: every pre-ready move to 77 to 88 deg (three and four-element loads with an early exit) left the stack unchanged, but the
     * move of the four-pollen load to 106 deg (176 less 70) made the stack read 3 as soon as the arm got there (CS1 went empty at 100 deg, CS1 is at about 106): the arm covers or pushes the CS1 element. So the arm
     * parks no further than this; the salvo then covers the rest of the way as every salvo does from the HOLD.
     */
    public static double READY_MAX_DEG = 85.0;
    /** The salvo is refused when the arm already rests this close to (or beyond) the first element's predicted exit: it would push that element out as it starts. */
    public static double START_MARGIN_DEG = 15.0;
    /** The wait after the servo's travel time before the arm moves. */
    public static double SERVO_WAIT_SEC = 0.05;
    /**
     * RAW SPEED GATE (2026-12-06; ran in the Mixed Salvo Test run of 00:53 and in the TeleOp of 01:00 that night, hub clock; the log has no line of its own for the gate, but all 24 group starts of those two runs (9 and 15) had the raw speed within 0.98 to 1.02 of the group's speed, where the 00:38 run, built without the gate, started 5 of 19 outside that, two of them at 1300 of 1450): a group starts only when the flywheel's latest RAW speed reading is at least RAW_START_FRACTION of the group's speed, as well as the filtered speed being in the launch band. The band test
     * uses the mean of the last 5 readings, which still reads in-band while the wheel is falling after an element: in the 00:38 run (NPNN) the arm moved on with the wheel at 1300 of 1450, and the pollen met the wheel at 1392 and 1372
     * (-58 and -78 ticks/s). Not used while the speed sensor is overridden or lost. The BAND_TIMEOUT_SEC below still ends the wait. RAW_GATE_ENABLED false: the band alone.
     */
    public static boolean RAW_GATE_ENABLED = true;
    public static double RAW_START_FRACTION = 0.98;
    /**
     * The same gate from above (2026-12-06, user: "check for too high as well"): the raw speed must also be at most RAW_START_HIGH_FRACTION of the group's speed. After a nectar group the wheel is above the pollen speed and can only coast
     * down (the 00:38 NPPN pollen met +30 and +42 ticks/s, the band allowing +4 percent); the wait is ended by BAND_TIMEOUT_SEC if it never gets there. 0 turns the upper check off.
     */
    public static double RAW_START_HIGH_FRACTION = 1.02;
    /**
     * COAST WHEN HIGH (2026-12-12 at States, user; built, not run): while a group waits (WAIT) and the raw speed is above RAW_START_HIGH_FRACTION of the group's speed, the flywheel coasts (power 0,
     * FLOAT, Flywheel.requestCoastAbove; SEEDED_V2 only), both ways (pollen after nectar, and a nectar after the boost overshot). Q31 auto: the nectar waited 0.89 s, about 0.5 s of it at
     * 1520-1560 over the 1511 limit with the law holding about 1520; pollen after nectar waits a median 0.62 s (35 since 12-10). A free coast (165-175 ticks/s per s) overruns about 5-15, never
     * under the target; a BRAKE overran 42-71 (not used). Log FLYWHEEL COAST ON/off. false: as before.
     */
    public static boolean COAST_WHEN_HIGH = true;
    /**
     * NO BOOST ON A NECTAR THAT IS FOLLOWED BY A POLLEN (2026-12-06, user: "specifically a boost on the nectar"): the flywheel target steps down after that nectar and the wheel only coasts down, so the boost on the nectar (the last of its group)
     * would only carry the wheel higher before the step (the 00:38 NPPN pollen met +30 and +42 ticks/s). The pollen elements keep their boost (after a nectar the wheel may be low: NPNN, -58 and -78). BOOST_BEFORE_DOWN_STEP true boosts that nectar too.
     */
    public static boolean BOOST_BEFORE_DOWN_STEP = false;
    /** The longest wait for the flywheel band after the servo (then the arm goes anyway, and the log says so). */
    public static double BAND_TIMEOUT_SEC = 1.5;
    /** A move of the arm may take this long (the Pusher gives a move up after MOVE_TIMEOUT_S, 3 s). */
    public static double MOVE_TIMEOUT_SEC = 6.0;
    /** A flywheel under STALL_FRACTION of its target for STALL_SEC while the arm moves has an element jammed in it: the move is cancelled. */
    public static double STALL_FRACTION = 0.5, STALL_SEC = 0.12;

    /**
     * ELEMENT BOOST (2026-12-06; ran in the Mixed Salvo Test runs of 00:38 and 00:53 and in the TeleOp of 01:00 that night, hub clock: "boost on" in their MIXED SALVO elements lines): while the arm moves, the flywheel's boost ({@link Flywheel#setBoost}, which only does anything in the SEEDED BAND control law) is on from BOOST_PRE_*_DEG (of the element's kind) before an element's
     * predicted exit to BOOST_POST_*_DEG after it, with that element's own margin (the values the 2026-12-06 pollen and nectar runs of the Shot Consistency Test settled on: the dip of an element bottoms out 20 to 45 deg AFTER its
     * exit). The windows follow the arm's angle, so the pauses between groups do not move them; in a WAIT the boost is off (the wheel is recovering to its band anyway). BOOST_ENABLED false: no boost.
     */
    public static boolean BOOST_ENABLED = true;
    public static double BOOST_MARGIN_POLLEN = 0.35, BOOST_PRE_POLLEN_DEG = 25.0, BOOST_POST_POLLEN_DEG = 40.0;
    public static double BOOST_MARGIN_NECTAR = 0.40, BOOST_PRE_NECTAR_DEG = 30.0, BOOST_POST_NECTAR_DEG = 40.0;
    /**
     * PER ELEMENT LOG: for each element the filtered wheel speed when the arm is MEAS_PRE_DEG before its predicted exit (the speed it meets) and the lowest speed from there to MEAS_POST_DEG after the exit (its dip), against
     * the target of its type; the line is written when the salvo ends. A pause between groups keeps the element's window open, so the whole dip and recovery are in it.
     */
    public static double MEAS_PRE_DEG = 25.0, MEAS_POST_DEG = 50.0;

    public enum State { IDLE, WAIT, MOVE, DONE, FAILED }

    /** One run of elements of one type: the index (first out = 0) of its last element and the angle its move ends at. */
    public static final class Group {
        public final FlywheelPosition.Element type;
        public final int last;
        public final double stopDeg;

        Group(FlywheelPosition.Element type, int last, double stopDeg) {
            this.type = type;
            this.last = last;
            this.stopDeg = stopDeg;
        }
    }

    private final Pusher pusher;
    private final Flywheel fly;
    private final FlywheelPosition position;

    private State state = State.IDLE;
    private List<FlywheelPosition.Element> order = new ArrayList<>();
    private List<Group> groups = new ArrayList<>();
    private int group = 0;
    private double holdTicks = 0.0;
    private boolean settledSeen = false, lastStopPassed = false;
    private final ElapsedTime waitClock = new ElapsedTime(), settledClock = new ElapsedTime(), runClock = new ElapsedTime(), moveClock = new ElapsedTime(), lowClock = new ElapsedTime();
    private double moveFromDeg = 0.0, flyBefore = 0.0, flyLowest = 0.0, seconds = Double.NaN;
    private boolean wasLow = false, earlyFlipped = false;
    private ElementCounter counter = null;
    private int cs4ReadSeq = -1, cs4GoneReads = 0, creepState = 0;   // creepState: 0 none, 1 creeping, 2 done
    private int dipState = 0;   // FLIP_WAIT_DIP: 0 not started, 1 waiting for the dip, 2 dip seen (FLIP_AFTER_DIP_SEC runs), 3 the flip may go
    private double dipRef = 0.0;
    private final ElapsedTime dipClock = new ElapsedTime();
    private double creepFromDeg = 0.0;
    private ElementCounter.Slot cs4Last = ElementCounter.Slot.EMPTY;
    private String result = "-";
    private final ElementTracker elements;

    /** The per-element record, for its EXIT lines' context (Mechanisms). */
    public ElementTracker elementTracker() {
        return elements;
    }

    public MixedSalvo(Pusher pusher, Flywheel fly, FlywheelPosition position) {
        this.pusher = pusher;
        this.fly = fly;
        this.position = position;
        this.elements = new ElementTracker(fly);
        this.elements.setLabel("MIXED SALVO");
    }

    /** The track sensors, for the CS4 gate (CS4_GATE); null = no gate. */
    public void setCounter(ElementCounter counter) {
        this.counter = counter;
    }

    /** True when what CS4 saw is an element of this type (OTHER is an element's edge: still there). */
    private static boolean sameKind(ElementCounter.Slot s, FlywheelPosition.Element type) {
        if (s == ElementCounter.Slot.OTHER) return true;
        if (type == FlywheelPosition.Element.NECTAR) return ElementCounter.isNectar(s);
        return s == ElementCounter.Slot.POLLEN;
    }

    /** The angle, degrees past the HOLD, at which the element k (0 = first out) of the load is predicted to leave. */
    public static double predictedExitDeg(List<FlywheelPosition.Element> order, int k) {
        double a = order.get(k) == FlywheelPosition.Element.NECTAR ? C_NECTAR_DEG : C_POLLEN_DEG;
        for (int j = k + 1; j < order.size(); j++) a -= order.get(j) == FlywheelPosition.Element.NECTAR ? W_NECTAR_DEG : W_POLLEN_DEG;
        if (k < order.size() - 1) a += ON_ARM_SHORTER_DEG;
        return a + OFFSET_DEG;
    }

    /**
     * The launch-ready angle for this load (first out first), degrees past the HOLD: the first element's predicted exit less READY_MARGIN_DEG, at most Pusher.LAUNCH_READY_DEG (the pollen value), at least 0. An empty load gives the cap.
     * For a load whose order is not known, pass the worst case (nectar in every place): the angle only gets smaller.
     */
    public static double launchReadyDeg(List<FlywheelPosition.Element> order) {
        if (order == null || order.isEmpty()) return Pusher.LAUNCH_READY_DEG;
        double cap = READY_MAX_DEG > 0.0 ? Math.min(Pusher.LAUNCH_READY_DEG, READY_MAX_DEG) : Pusher.LAUNCH_READY_DEG;
        return Math.max(0.0, Math.min(cap, predictedExitDeg(order, 0) - READY_MARGIN_DEG));
    }

    /** The groups of one type of this load, with the angle each move ends at. */
    public static List<Group> plan(List<FlywheelPosition.Element> order) {
        List<Group> g = new ArrayList<>();
        for (int k = 0; k < order.size(); k++) {
            if (k == order.size() - 1 || order.get(k + 1) != order.get(k)) {
                boolean lastGroup = k == order.size() - 1;
                g.add(new Group(order.get(k), k, lastGroup ? FINISH_DEG : predictedExitDeg(order, k) + MARGIN_DEG));
            }
        }
        return g;
    }

    /** A load string such as "NP?N" (first out first) as a load: P pollen, N and ? nectar; the pusher arm (A) is not an element. */
    public static List<FlywheelPosition.Element> fromLetters(String letters) {
        List<FlywheelPosition.Element> l = new ArrayList<>();
        for (char ch : letters.toCharArray()) {
            if (ch == 'P') l.add(FlywheelPosition.Element.POLLEN);
            else if (ch == 'N' || ch == '?') l.add(FlywheelPosition.Element.NECTAR);
        }
        return l;
    }

    public static String letters(List<FlywheelPosition.Element> order) {
        StringBuilder s = new StringBuilder();
        for (FlywheelPosition.Element e : order) s.append(e == FlywheelPosition.Element.NECTAR ? 'N' : 'P');
        return s.toString();
    }

    /**
     * Starts the salvo for this load (first out first). Returns null when it started, else why it did not (nothing moved). The flywheel must be spinning: the arm does not move before the flywheel is in its band at the speed of the first type.
     * An arm that rests off its HOLD is not a reason to refuse: the load's HOLD is the nearest one.
     */
    public String start(List<FlywheelPosition.Element> load, double pollenSpeed, double nectarSpeed) {
        String why = refusal(load);
        if (why != null) return why;
        order = new ArrayList<>(load);
        return begin(pollenSpeed, nectarSpeed);
    }

    /** Why {@link #start} would refuse this load now, or null when it would start (nothing is changed). */
    public String refusal(List<FlywheelPosition.Element> load) {
        if (isActive()) return "a mixed salvo is already running";
        if (load == null || load.isEmpty()) return "the load is empty";
        if (position == null || !position.isConfigured()) return "the flywheel position servo is missing or its positions are not set";
        if (!pusher.isCalibrated()) return "the pusher is not calibrated";
        if (pusher.isStalled()) return "the pusher is faulted";
        if (!pusher.isStopped()) return "the pusher is still moving";
        double nowDeg = (pusher.getUnwrappedTicks() - pusher.getNearestHoldTicks()) * 360.0 / Pusher.TICKS_PER_REV;
        double firstExit = predictedExitDeg(load, 0);
        if (nowDeg > firstExit - START_MARGIN_DEG) {
            return String.format(Locale.US, "the arm rests at %.1f deg past the HOLD, within %.0f deg of the first element's predicted exit (%.0f): the launch-ready angle for this load is %.0f", nowDeg, START_MARGIN_DEG, firstExit, launchReadyDeg(load));
        }
        return null;
    }

    private String begin(double pollenSpeed, double nectarSpeed) {
        groups = plan(order);
        holdTicks = pusher.getNearestHoldTicks();
        pusher.setMoveTimeoutFloor(MOVE_TIMEOUT_SEC);   // on this Pusher, not the static MOVE_TIMEOUT_S (a crash before finish() left the static raised for every later opmode)
        StringBuilder plan = new StringBuilder();
        for (int g = 0; g < groups.size(); g++) {
            Group gr = groups.get(g);
            plan.append(String.format(Locale.US, "%s%s through element %d, to %.0f", g > 0 ? "; " : "", gr.type, gr.last + 1, gr.stopDeg));
        }
        StringBuilder exits = new StringBuilder();
        for (int k = 0; k < order.size(); k++) exits.append(String.format(Locale.US, "%s%c %.0f", k > 0 ? "  " : "", order.get(k) == FlywheelPosition.Element.NECTAR ? 'N' : 'P', predictedExitDeg(order, k)));
        RunLog.event(String.format(Locale.US, "MIXED SALVO started: load %s (first out first), predicted exits (deg past the HOLD) %s | plan: %s | each stop = the last exit + MARGIN %.0f, the last move to %.0f | speeds: pollen %.0f, nectar %.0f ticks/s | arm %.1f deg past the nearest HOLD",
                letters(order), exits, plan, MARGIN_DEG, FINISH_DEG, pollenSpeed, nectarSpeed, pusher.getAnglePastHoldDeg()));
        elements.begin(order);
        group = 0;
        seconds = Double.NaN;
        lastStopPassed = false;
        wasLow = false;
        result = "running";
        beginWait();
        return null;
    }

    private void beginWait() {
        position.set(groups.get(group).type);   // already there after an early flip (no new command)
        earlyFlipped = false;
        cs4ReadSeq = -1;
        cs4GoneReads = 0;
        creepState = 0;
        dipState = 0;
        settledSeen = false;
        waitClock.reset();
        state = State.WAIT;
    }

    private double speedFor(FlywheelPosition.Element type, double pollenSpeed, double nectarSpeed) {
        return type == FlywheelPosition.Element.NECTAR ? nectarSpeed : pollenSpeed;
    }

    private double turned() {
        return (pusher.getUnwrappedTicks() - holdTicks) * 360.0 / Pusher.TICKS_PER_REV;
    }

    private double ticksAt(double deg) {
        return holdTicks + deg * Pusher.TICKS_PER_REV / 360.0;
    }

    private void finish(State end, String text) {
        elements.finish("MIXED SALVO");
        state = end;
        result = text;
        pusher.setMoveTimeoutFloor(0.0);
        RunLog.event("MIXED SALVO " + (end == State.DONE ? "DONE" : "FAILED") + ": " + text);
    }

    /** Stops the salvo where it is (the arm holds the place it has reached). */
    public void cancel(String why) {
        if (!isActive()) return;
        pusher.cancelMove();
        finish(State.FAILED, "cancelled: " + why + String.format(Locale.US, " (arm %.1f deg past the HOLD, group %d of %d)", turned(), group + 1, groups.size()));
    }

    /** Call every loop after pusher.update() and the flywheel's update(). While the salvo runs it sets the flywheel's target and the servo. */
    public void update(double pollenSpeed, double nectarSpeed) {
        if (!isActive()) return;
        Group gr = groups.get(group);
        double ownTarget = speedFor(gr.type, pollenSpeed, nectarSpeed);
        double target = earlyFlipped && group + 1 < groups.size() ? speedFor(groups.get(group + 1).type, pollenSpeed, nectarSpeed) : ownTarget;   // after the early flip the flywheel already goes to the next group's speed
        fly.setTargetVelocity(target);
        boolean lastGroup = group == groups.size() - 1;
        elements.update(turned(), pollenSpeed, nectarSpeed, state == State.MOVE);

        if (state == State.WAIT) {
            if (position.isSettled() && !settledSeen) {
                settledSeen = true;
                settledClock.reset();
            }
            boolean servoReady = settledSeen && settledClock.seconds() >= SERVO_WAIT_SEC;
            boolean bandOnly = fly.isInLaunchBand();
            boolean rawOk = !RAW_GATE_ENABLED || fly.isOpenLoop() || fly.isEncoderLost() || fly.isManualPower() || (fly.getVelocity() >= RAW_START_FRACTION * ownTarget && (RAW_START_HIGH_FRACTION <= 0.0 || fly.getVelocity() <= RAW_START_HIGH_FRACTION * ownTarget));
            boolean band = bandOnly && rawOk;
            if (COAST_WHEN_HIGH && RAW_GATE_ENABLED && RAW_START_HIGH_FRACTION > 0.0 && !fly.isOpenLoop() && !fly.isEncoderLost() && !fly.isManualPower()) {
                fly.requestCoastAbove(RAW_START_HIGH_FRACTION * ownTarget);   // for the next loop; asked again each loop while waiting
            }
            if (servoReady && (band || waitClock.seconds() > BAND_TIMEOUT_SEC)) {
                if (group == 0) runClock.reset();
                moveFromDeg = turned();
                flyBefore = fly.getFilteredVelocity();
                flyLowest = fly.getVelocity();
                moveClock.reset();
                wasLow = false;
                RunLog.event(String.format(Locale.US, "MIXED SALVO group %d of %d (%s): waited %.2f s (servo %s, flywheel %.0f of %.0f, filtered %.0f%s), the arm goes from %.1f to %.0f (%s)",
                        group + 1, groups.size(), gr.type, waitClock.seconds(), position.target(), fly.getVelocity(), target, fly.getFilteredVelocity(), band ? "" : bandOnly ? String.format(Locale.US, ", the RAW speed never came inside %.0f to %.0f", RAW_START_FRACTION * ownTarget, RAW_START_HIGH_FRACTION * ownTarget) : ", NOT in its band", moveFromDeg, gr.stopDeg,
                        FAST_MOVES ? String.format(Locale.US, "fast move: %.0f deg/s, %.0f deg/s2, power cap %.2f%s", MOVE_SPEED_DEG_S, MOVE_ACCEL_DEG_S2, MOVE_MAX_POWER, lastGroup || LOOSE_STOPS ? ", loose end" : "") : "plain profile"));
                if (FAST_MOVES) {
                    pusher.startPositionMove(ticksAt(gr.stopDeg), MOVE_SPEED_DEG_S, MOVE_ACCEL_DEG_S2, MOVE_MAX_POWER, lastGroup ? TAIL_TOL_DEG : LOOSE_STOPS ? STOP_TOL_DEG : Pusher.PID_TOL_DEG, lastGroup ? TAIL_DONE_SPEED_DEG_S : LOOSE_STOPS ? STOP_DONE_SPEED_DEG_S : Pusher.PID_DONE_SPEED_DEG_S);
                } else {
                    pusher.startPositionMove(ticksAt(gr.stopDeg));
                }
                state = State.MOVE;
            }
            return;
        }

        // MOVE
        double vel = fly.getVelocity();
        flyLowest = Math.min(flyLowest, vel);
        if (lastGroup && !lastStopPassed && turned() >= predictedExitDeg(order, gr.last) + MARGIN_DEG) {
            lastStopPassed = true;
            seconds = runClock.seconds();
            RunLog.event(String.format(Locale.US, "MIXED SALVO: the arm passed the last element's stop (%.0f deg) %.2f s after the first move", predictedExitDeg(order, gr.last) + MARGIN_DEG, seconds));
        }
        // the CS4 gate: has the last element of this group left CS4?
        boolean gated = CS4_GATE && counter != null && !lastGroup && counter.isValid() && !fly.isOpenLoop() && !fly.isEncoderLost();
        boolean armed = turned() >= gr.stopDeg - EARLY_FLIP_DEG;
        boolean gone = true;
        if (gated) {
            int rc = counter.readCount(ElementCounter.ARM_SENSOR);
            if (!armed) {
                cs4ReadSeq = rc;
                cs4GoneReads = 0;
                gone = false;
            } else {
                if (rc != cs4ReadSeq) {
                    cs4ReadSeq = rc;
                    cs4Last = counter.readSlot(ElementCounter.ARM_SENSOR);
                    cs4GoneReads = sameKind(cs4Last, gr.type) ? 0 : cs4GoneReads + 1;
                }
                gone = cs4GoneReads >= CS4_GONE_READS;
            }
        }
        if (gated && creepState == 1 && gone) {
            pusher.cancelMove();
            creepState = 2;
            RunLog.event(String.format(Locale.US, "MIXED SALVO CS4 gate: CS4 reads %s, the %s of group %d has left: the arm stops at %.1f deg after creeping %.1f deg past the stop (%.0f)", cs4Last, gr.type, group + 1, turned(), turned() - gr.stopDeg, gr.stopDeg));
        }
        // FLIP_WAIT_DIP: after a nectar group the flip also waits for the nectar's dip in the wheel (it is past CS4 but not yet through the wheel)
        boolean speedReadNow = !fly.isOpenLoop() && !fly.isEncoderLost() && !fly.isManualPower();
        boolean dipOk = true;
        if (FLIP_WAIT_DIP && !lastGroup && gr.type == FlywheelPosition.Element.NECTAR && speedReadNow && !earlyFlipped) {
            if (armed && gone && dipState == 0) {
                dipState = 1;
                dipRef = vel;
                dipClock.reset();
            }
            if (dipState == 1) {
                dipRef = Math.max(dipRef, vel);
                if (vel <= dipRef - FLIP_DIP_TICKS) {
                    dipState = 2;
                    RunLog.event(String.format(Locale.US, "MIXED SALVO flip wait: the nectar of group %d is in the wheel (%.0f, %.0f below %.0f) %.2f s after CS4 read it gone, arm %.1f deg; the flip follows in %.2f s", group + 1, vel, dipRef - vel, dipRef, dipClock.seconds(), turned(), FLIP_AFTER_DIP_SEC));
                    dipClock.reset();
                } else if (dipClock.seconds() >= FLIP_DIP_MAX_SEC) {
                    dipState = 3;
                    RunLog.event(String.format(Locale.US, "WARNING MIXED SALVO flip wait: no dip of %.0f ticks/s in %.2f s after CS4 read the nectar of group %d gone (flywheel %.0f, highest %.0f, arm %.1f deg): the flip goes ahead", FLIP_DIP_TICKS, FLIP_DIP_MAX_SEC, group + 1, vel, dipRef, turned()));
                }
            }
            if (dipState == 2 && dipClock.seconds() >= FLIP_AFTER_DIP_SEC) dipState = 3;
            dipOk = dipState == 3;
        }
        if (EARLY_FLIP && !lastGroup && !earlyFlipped && armed && gone && dipOk) {
            earlyFlipped = true;
            FlywheelPosition.Element next = groups.get(group + 1).type;
            position.set(next);
            target = speedFor(next, pollenSpeed, nectarSpeed);
            fly.setTargetVelocity(target);
            RunLog.event(String.format(Locale.US, "MIXED SALVO early flip: the arm is at %.1f deg, %.1f short of the group %d stop (%.0f); the servo goes to %s and the flywheel to %.0f ticks/s now (flywheel %.0f)",
                    turned(), gr.stopDeg - turned(), group + 1, gr.stopDeg, next, target, vel));
        }
        // 2026-12-07 (code review): no stall test without a speed reading. With the encoder lost (or the open-loop override) the speed reads about 0 while the wheel runs at a fixed power, and every mixed
        // salvo ended here 0.12 s into its first move as "STALLED"; the start gate above already makes the same exception.
        boolean speedRead = !fly.isOpenLoop() && !fly.isEncoderLost();
        boolean low = speedRead && vel < STALL_FRACTION * ownTarget;
        if (low && !wasLow) lowClock.reset();
        wasLow = low;
        if (low && lowClock.seconds() >= STALL_SEC) {
            pusher.cancelMove();
            finish(State.FAILED, String.format(Locale.US, "the flywheel STALLED (%.0f of %.0f ticks/s) in group %d of %d (%s), the arm stopped at %.1f deg past the HOLD: an element is jammed in the wheel", vel, ownTarget, group + 1, groups.size(), gr.type, turned()));
            return;
        }
        if (pusher.isPositionMoveActive()) return;
        if (gated && !gone && creepState == 0 && CS4_CREEP_MAX_DEG > 0.0 && !pusher.isStalled()) {
            creepState = 1;
            creepFromDeg = turned();
            RunLog.event(String.format(Locale.US, "MIXED SALVO CS4 gate: the arm is at %.1f deg (stop %.0f) and CS4 still reads %s: the %s of group %d has not left; the arm creeps on at %.0f deg/s, to %.0f at most", turned(), gr.stopDeg, cs4Last, gr.type, group + 1,
                    CS4_CREEP_SPEED_DEG_S, gr.stopDeg + CS4_CREEP_MAX_DEG));
            pusher.startPositionMove(ticksAt(gr.stopDeg + CS4_CREEP_MAX_DEG), CS4_CREEP_SPEED_DEG_S, MOVE_ACCEL_DEG_S2, MOVE_MAX_POWER, TAIL_TOL_DEG, TAIL_DONE_SPEED_DEG_S);
            return;
        }
        if (gated && creepState == 1) {   // the creep reached its end without CS4 showing the element gone
            creepState = 2;
            if (CS4_CREEP_FAIL_STOPS) {
                RunLog.event(String.format(Locale.US, "MIXED SALVO CS4 gate: the creep ended at %.1f deg (%.1f past the stop) and CS4 still reads %s: the salvo STOPS here (CS4_CREEP_FAIL_STOPS), the servo and the speed stay %s", turned(), turned() - gr.stopDeg, cs4Last, gr.type));
                finish(State.FAILED, String.format(Locale.US, "CS4 still read %s after the creep to %.1f deg past the HOLD (group %d of %d, %s): stopped so that the next group's position and speed do not meet it", cs4Last, turned(), group + 1, groups.size(), gr.type));
                return;
            }
            RunLog.event(String.format(Locale.US, "MIXED SALVO CS4 gate: the creep ended at %.1f deg (%.1f past the stop) and CS4 still reads %s: the salvo goes on", turned(), turned() - gr.stopDeg, cs4Last));
        }
        if (!dipOk) return;   // the move has ended: the next group (and its flip) waits for the nectar's dip
        RunLog.event(String.format(Locale.US, "MIXED SALVO group %d (%s) moved %.1f to %.1f deg in %.2f s (%s) | flywheel before %.0f, lowest %.0f (DIP %.0f), now %.0f of %.0f",
                group + 1, gr.type, moveFromDeg, turned(), moveClock.seconds(), pusher.getLastResult(), flyBefore, flyLowest, flyBefore - flyLowest, vel, target));
        double lastExit = predictedExitDeg(order, gr.last);
        if (pusher.isStalled()) {
            finish(State.FAILED, "the pusher faulted: " + pusher.getLastResult());
        } else if (turned() < lastExit) {
            // 2026-12-07 (code review): a move that ended short of the predicted exit of its group's last element has not launched the group (a jam: the position move ends 0.6 s after its profile
            // arrives, as TIMED OUT, which is neither a fault nor a give-up). Before, the next group went on with the other type's position and speed, and a last group ended as DONE.
            finish(State.FAILED, String.format(Locale.US, "the arm stopped at %.1f deg past the HOLD, short of the predicted exit (%.0f) of element %d, the last of group %d of %d (%s): %s", turned(), lastExit, gr.last + 1, group + 1, groups.size(), gr.type,
                    pusher.getLastResult()));
        } else if (lastGroup) {
            finish(State.DONE, String.format(Locale.US, "load %s, %d type change(s), %s from the first move to the last element's stop, arm now %.1f deg past the HOLD", letters(order), groups.size() - 1,
                    Double.isNaN(seconds) ? "last stop not reached" : String.format(Locale.US, "%.2f s", seconds), turned()));
        } else {
            group++;
            beginWait();
        }
    }

    public boolean isActive() {
        return state == State.WAIT || state == State.MOVE;
    }

    public State getState() {
        return state;
    }

    /** The type being launched now (the servo and the speed are for it), or null when no salvo runs. */
    public FlywheelPosition.Element currentType() {
        return isActive() ? groups.get(group).type : null;
    }

    public int getGroup() {
        return group;
    }

    public int getGroupCount() {
        return groups.size();
    }

    /** True once the arm has passed the last element's predicted exit plus MARGIN_DEG in the running salvo: every element has left, the arm only finishes its travel (the TeleOp's drive hold ends here). */
    public boolean isLastElementOut() {
        return lastStopPassed;
    }

    /** Seconds from the first move to the arm passing the last element's stop (NaN when not reached). */
    public double getSeconds() {
        return seconds;
    }

    public String getResult() {
        return result;
    }
}
