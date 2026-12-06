package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * A salvo for a load of mixed pollen and nectar (written 2026-12-05; builds, NOT run on the robot): the arm goes forward in one piece per run of one type and stops ONLY where the type changes, where the flywheel position servo and the
 * flywheel speed are changed before the arm goes on. A pollen launched from the nectar position is no good and a nectar at the pollen position jams (user, 2026-12-05), so every element is launched with the servo and the speed of its own type.
 *
 * The plan: the load (first out first) is cut into groups of one type. Group g is a move of the arm, with the servo and the speed set for its type and the flywheel inside its band, to (the predicted exit of its LAST element + MARGIN_DEG),
 * or, for the last group, to FINISH_DEG (400 = what a pollen salvo does: the HOLD behind the arm plus 400, so the arm rests about 40 deg past a HOLD). Everything is measured from the HOLD nearest the arm when the salvo starts.
 *
 * The predicted exits are the arc-length model of the Mixed Launch Study (tools/logs/arc_length_fit.py, model B) plus OFFSET_DEG. The 2026-12-05 study logs (16:40, 750 ticks/s) put the exits within 0 to 4 deg of it for most elements and up to 12 deg early for an
 * element that sat close behind the one in front of it (the exits then came only 45 to 49 deg apart, against 56 to 65 predicted); the closest next exit seen was 40 deg after the previous one. MARGIN_DEG 15 puts a stop past the last exit of a group (late by up to 8)
 * and well short of the next group's first exit.
 *
 * The owner calls pusher.update() and flywheel.update() every loop and {@link #update} after them; while the salvo runs, this class sets the flywheel's target (the pollen speed, or the nectar speed while the servo is at NECTAR) and the servo.
 * The load order is given by the caller (typed in for now; later the counter's order).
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
     * FAST MOVES (2026-12-05, built, not run): the 21:29 TeleOp run's group moves took 0.9 to 1.6 s for 45 to 208 deg because the arm's profile was limited by its ACCELERATION (400 deg/s2: a 160 deg move is a triangle
     * that peaks at about 250 deg/s, under the 400 cap), with only 0.3 to 0.5 A drawn. These replace PID_MAX_SPEED_DEG_S, PID_MAX_ACCEL_DEG_S2 and PID_MAX_POWER for the salvo's moves only (the feed-forward at 500 deg/s is
     * about 0.43 of power at 11 V, so the cap of 0.45 left no room for the feedback). FAST_MOVES false returns to the plain profile. The one-sweep salvos already ran 316 to 580 deg/s.
     */
    public static boolean FAST_MOVES = true;
    public static double MOVE_SPEED_DEG_S = 500.0, MOVE_ACCEL_DEG_S2 = 1000.0, MOVE_MAX_POWER = 0.65;
    /** The LAST move ends loosely (the arm only has to be clear of the last element; the return to the HOLD follows): arrived within this many degrees and slower than this, no waiting to settle at 1 deg. */
    public static double TAIL_TOL_DEG = 6.0, TAIL_DONE_SPEED_DEG_S = 120.0;
    /**
     * LOOSE STOPS (2026-12-05, built, not run): the stop between two groups also ends loosely. The stop is the last exit + MARGIN 15 and the next element's exit is 50 deg or more beyond it, so the arm does not have to
     * settle at 1 deg: in the 22:00 log group 1 took 0.97 s for 44 deg (the profile needs about 0.45 s) because the arm overshot 5.7 deg and came back to the 1 deg band. The move ends within STOP_TOL_DEG and slower than
     * STOP_DONE_SPEED_DEG_S (the next move starts with the arm's own speed). The next group still waits for the servo and the flywheel's band, so the gain is the part of the settle they do not already cover. LOOSE_STOPS false: 1 deg.
     */
    public static boolean LOOSE_STOPS = true;
    public static double STOP_TOL_DEG = 5.0, STOP_DONE_SPEED_DEG_S = 100.0;
    /**
     * EARLY FLIP (2026-12-05, built, not run): at a type change the servo and the flywheel's new speed used to be commanded only after the arm had stopped and settled (0.2 to 0.3 s in the 21:29 log), and then the salvo
     * waited 0.3 to 0.7 s for the servo's travel and for the flywheel to reach its band (nectar to pollen: the wheel has to coast down 100 ticks/s). Now both are commanded together when the arm comes within
     * EARLY_FLIP_DEG of the group's stop (the last exit + MARGIN, so at least 11 deg past the predicted exit with the default), while it is still decelerating; the next group starts as soon as the move has settled and
     * the servo and the band are ready. EARLY_FLIP false returns to commanding both after the settle.
     */
    public static boolean EARLY_FLIP = true;
    public static double EARLY_FLIP_DEG = 4.0;
    /**
     * The LAUNCH-READY angle depends on the load (2026-12-05, user): the arm parks this far short of the FIRST element's predicted exit. The old constant (Pusher.LAUNCH_READY_DEG 141) came from pollen salvos only; for a load with nectar the first element
     * leaves much earlier (NNNN about 75 deg, PNPN 121, PPPP 176; a single element 320 to 338), so 141 would park the arm at or past it. 30 = the worst early exit measured (12 deg, the 2026-12-05 study) + the overshoot of a forward seek (up to 12) + 6.
     */
    public static double READY_MARGIN_DEG = 30.0;
    /** The salvo is refused when the arm already rests this close to (or beyond) the first element's predicted exit: it would push that element out as it starts. */
    public static double START_MARGIN_DEG = 15.0;
    /** The wait after the servo's travel time before the arm moves. */
    public static double SERVO_WAIT_SEC = 0.05;
    /**
     * RAW SPEED GATE (2026-12-06, built, not run): a group starts only when the flywheel's latest RAW speed reading is at least RAW_START_FRACTION of the group's speed, as well as the filtered speed being in the launch band. The band test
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
     * ELEMENT BOOST (2026-12-06, built, not run): while the arm moves, the flywheel's boost ({@link Flywheel#setBoost}, which only does anything in the SEEDED BAND control law) is on from BOOST_PRE before an element's
     * predicted exit to BOOST_POST after it, with that element's own margin (the values the 2026-12-06 pollen and nectar runs of the Shot Consistency Test settled on: the dip of an element bottoms out 20 to 45 deg AFTER its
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
    private double holdTicks = 0.0, moveTimeoutBefore = 0.0;
    private boolean settledSeen = false, lastStopPassed = false;
    private final ElapsedTime waitClock = new ElapsedTime(), settledClock = new ElapsedTime(), runClock = new ElapsedTime(), moveClock = new ElapsedTime(), lowClock = new ElapsedTime();
    private double moveFromDeg = 0.0, flyBefore = 0.0, flyLowest = 0.0, seconds = Double.NaN;
    private boolean wasLow = false, earlyFlipped = false;
    private String result = "-";
    private double[] elPre = new double[0], elLow = new double[0], elTarget = new double[0];
    private boolean[] elSet = new boolean[0], elClosed = new boolean[0];

    public MixedSalvo(Pusher pusher, Flywheel fly, FlywheelPosition position) {
        this.pusher = pusher;
        this.fly = fly;
        this.position = position;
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
        return Math.max(0.0, Math.min(Pusher.LAUNCH_READY_DEG, predictedExitDeg(order, 0) - READY_MARGIN_DEG));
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
        order = new ArrayList<>(load);
        groups = plan(order);
        holdTicks = pusher.getNearestHoldTicks();
        moveTimeoutBefore = Pusher.MOVE_TIMEOUT_S;
        Pusher.MOVE_TIMEOUT_S = Math.max(Pusher.MOVE_TIMEOUT_S, MOVE_TIMEOUT_SEC);
        StringBuilder plan = new StringBuilder();
        for (int g = 0; g < groups.size(); g++) {
            Group gr = groups.get(g);
            plan.append(String.format(Locale.US, "%s%s through element %d, to %.0f", g > 0 ? "; " : "", gr.type, gr.last + 1, gr.stopDeg));
        }
        StringBuilder exits = new StringBuilder();
        for (int k = 0; k < order.size(); k++) exits.append(String.format(Locale.US, "%s%c %.0f", k > 0 ? "  " : "", order.get(k) == FlywheelPosition.Element.NECTAR ? 'N' : 'P', predictedExitDeg(order, k)));
        RunLog.event(String.format(Locale.US, "MIXED SALVO started: load %s (first out first), predicted exits (deg past the HOLD) %s | plan: %s | each stop = the last exit + MARGIN %.0f, the last move to %.0f | speeds: pollen %.0f, nectar %.0f ticks/s | arm %.1f deg past the nearest HOLD",
                letters(order), exits, plan, MARGIN_DEG, FINISH_DEG, pollenSpeed, nectarSpeed, pusher.getAnglePastHoldDeg()));
        int n = order.size();
        elPre = new double[n];
        elLow = new double[n];
        elTarget = new double[n];
        elSet = new boolean[n];
        elClosed = new boolean[n];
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

    /** The per-element speed record and the boost windows, from the arm's angle; call every loop while the salvo runs. */
    private void trackElements(double pollenSpeed, double nectarSpeed) {
        double a = turned();
        double vel = fly.getVelocity(), filt = fly.getFilteredVelocity();
        boolean boostOn = false;
        double margin = Double.NaN;
        for (int k = 0; k < order.size(); k++) {
            double e = predictedExitDeg(order, k);
            boolean nectar = order.get(k) == FlywheelPosition.Element.NECTAR;
            elTarget[k] = speedFor(order.get(k), pollenSpeed, nectarSpeed);
            if (!elSet[k] && a >= e - MEAS_PRE_DEG) {
                elSet[k] = true;
                elPre[k] = filt;
                elLow[k] = vel;
            }
            if (elSet[k] && !elClosed[k]) {
                elLow[k] = Math.min(elLow[k], vel);
                if (a >= e + MEAS_POST_DEG) elClosed[k] = true;
            }
            double pre = nectar ? BOOST_PRE_NECTAR_DEG : BOOST_PRE_POLLEN_DEG, post = nectar ? BOOST_POST_NECTAR_DEG : BOOST_POST_POLLEN_DEG;
            if (!BOOST_BEFORE_DOWN_STEP && nectar && k + 1 < order.size() && order.get(k + 1) == FlywheelPosition.Element.POLLEN) continue;   // a nectar followed by a pollen: no boost
            if (a >= e - pre && a <= e + post) {
                boostOn = true;
                double m = nectar ? BOOST_MARGIN_NECTAR : BOOST_MARGIN_POLLEN;
                if (Double.isNaN(margin) || m > margin) margin = m;
            }
        }
        boolean boost = BOOST_ENABLED && state == State.MOVE && boostOn;
        fly.setBoostMargin(boost ? margin : Double.NaN);
        fly.setBoost(boost);
    }

    private void logElements() {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < order.size(); k++) {
            b.append(String.format(Locale.US, "%s%d %c: %s", k > 0 ? "   " : "", k + 1, order.get(k) == FlywheelPosition.Element.NECTAR ? 'N' : 'P',
                    elSet[k] ? String.format(Locale.US, "met %.0f (%+.0f of target %.0f), dip %.0f", elPre[k], elPre[k] - elTarget[k], elTarget[k], elPre[k] - elLow[k]) : "not reached"));
        }
        RunLog.event("MIXED SALVO elements (speed met, against the target of its type; dip = met less the lowest speed to " + String.format(Locale.US, "%.0f", MEAS_POST_DEG) + " deg after the exit; control " + fly.getControlMode()
                + ", boost " + (BOOST_ENABLED ? "on" : "off") + "): " + b);
    }

    private void finish(State end, String text) {
        fly.setBoost(false);
        fly.setBoostMargin(Double.NaN);
        if (order.size() == elSet.length) logElements();
        state = end;
        result = text;
        Pusher.MOVE_TIMEOUT_S = moveTimeoutBefore;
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
        trackElements(pollenSpeed, nectarSpeed);

        if (state == State.WAIT) {
            if (position.isSettled() && !settledSeen) {
                settledSeen = true;
                settledClock.reset();
            }
            boolean servoReady = settledSeen && settledClock.seconds() >= SERVO_WAIT_SEC;
            boolean bandOnly = fly.isInLaunchBand();
            boolean rawOk = !RAW_GATE_ENABLED || fly.isOpenLoop() || fly.isEncoderLost() || fly.isManualPower() || (fly.getVelocity() >= RAW_START_FRACTION * ownTarget && (RAW_START_HIGH_FRACTION <= 0.0 || fly.getVelocity() <= RAW_START_HIGH_FRACTION * ownTarget));
            boolean band = bandOnly && rawOk;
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
        if (EARLY_FLIP && !lastGroup && !earlyFlipped && turned() >= gr.stopDeg - EARLY_FLIP_DEG) {
            earlyFlipped = true;
            FlywheelPosition.Element next = groups.get(group + 1).type;
            position.set(next);
            target = speedFor(next, pollenSpeed, nectarSpeed);
            fly.setTargetVelocity(target);
            RunLog.event(String.format(Locale.US, "MIXED SALVO early flip: the arm is at %.1f deg, %.1f short of the group %d stop (%.0f); the servo goes to %s and the flywheel to %.0f ticks/s now (flywheel %.0f)",
                    turned(), gr.stopDeg - turned(), group + 1, gr.stopDeg, next, target, vel));
        }
        boolean low = vel < STALL_FRACTION * ownTarget;
        if (low && !wasLow) lowClock.reset();
        wasLow = low;
        if (low && lowClock.seconds() >= STALL_SEC) {
            pusher.cancelMove();
            finish(State.FAILED, String.format(Locale.US, "the flywheel STALLED (%.0f of %.0f ticks/s) in group %d of %d (%s), the arm stopped at %.1f deg past the HOLD: an element is jammed in the wheel", vel, ownTarget, group + 1, groups.size(), gr.type, turned()));
            return;
        }
        if (pusher.isPositionMoveActive()) return;
        RunLog.event(String.format(Locale.US, "MIXED SALVO group %d (%s) moved %.1f to %.1f deg in %.2f s (%s) | flywheel before %.0f, lowest %.0f (DIP %.0f), now %.0f of %.0f",
                group + 1, gr.type, moveFromDeg, turned(), moveClock.seconds(), pusher.getLastResult(), flyBefore, flyLowest, flyBefore - flyLowest, vel, target));
        if (pusher.isStalled()) {
            finish(State.FAILED, "the pusher faulted: " + pusher.getLastResult());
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

    /** Seconds from the first move to the arm passing the last element's stop (NaN when not reached). */
    public double getSeconds() {
        return seconds;
    }

    public String getResult() {
        return result;
    }
}
