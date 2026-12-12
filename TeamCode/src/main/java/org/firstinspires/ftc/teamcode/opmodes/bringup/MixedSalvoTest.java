package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BeamBreak;
import org.firstinspires.ftc.teamcode.subsystems.BeamThread;
import org.firstinspires.ftc.teamcode.subsystems.Cs1FullFlag;
import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.MixedSalvo;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.subsystems.PusherCheck;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mixed Salvo Test (written 2026-12-05; ran 16 times, 2026-12-05 17:00 to 2026-12-06 00:53, hub clock): fires the production mixed salvo ({@link MixedSalvo}) on a load labelled by hand. It is the same class the TeleOp uses (since the 20:13 run of 2026-12-05, hub clock), so what is tested here is what ships.
 *
 * SENSORS ONLY (2026-12-05, user: "only use the sensors now and do not rely on me labeling"; SENSED_ONLY, default on): there are no labels. The load is the steady reading of CS1 to CS4 (first out first, CS4 first; P pollen, N nectar, ? unclassified, launched as nectar); RB is the single launch button, pressed only when the displayed detection looks right (ignored while the reading is still changing); X logs DETECTION BAD with the steady and instant reading, the stack, the beam break counts and the CS1 flags. B and Y do nothing. Where the text below speaks of labels, read the detected load.
 *
 * ONE LOOP (2026-12-05, user: "too much granularity on the controls: it should intake at start, then after I label, a single button to launch them all and back to hold, then intake back on"):
 *   INTAKE   the intake runs from Start. Label each element as it goes in: X pollen, B nectar (first in = first out). Y clears the labels.
 *   RB       the one button: the intake stops, the flywheel spins up for the first element's type, and when it is in its band the salvo runs: the arm goes forward in one move per run of one type, stops only where the type changes,
 *            the servo and the flywheel speed follow the type (the nectar speed is the pollen speed + NECTAR +), and the last move goes to FINISH. Then the arm goes back to the nearest HOLD, the flywheel stops,
 *            the labels clear and the intake runs again.
 * TRACK SENSORS (2026-12-05, user: check the track color sensors against the labels and the baselines, CS5 is NOT used for the kind): CS1 to CS4 are read all the time (ElementCounter). The log has the stored baselines at SETUP, a `TRACK a -> b` line when the stack changes (each
 * sensor's slot, shift from its baseline, alpha, distance, shares), an `ORDER CHECK` at each RB (labels against the sensed order, first out first, CS4 first; P pollen, N nectar, ? unclassified) and a `TRACK AFTER THE SALVO` line (empty expected).
 * NECTAR WAIT POSITION: when the track sensors read a nectar (or a B is labelled, NECTAR_WAIT_FROM_LABELS) the arm moves to NECTAR_WAIT_DEG (30) forward of the HOLD and waits there so the track is longer; the salvo starts from there, and the arm returns to HOLD after it.
 * Other buttons (all optional): A cancels a running salvo (the arm stays where it is and the test waits for BACK + Y); BACK + Y sends the arm to the nearest HOLD and starts the intake again; LB pre-spins the flywheel (saves the spin-up wait);
 * RT turns the intake off / on, LT (hold) outtake; D-pad left = the last salvo scored every element, D-pad right = one missed (once per missed element), only for the log; BACK + D-pad up / down choose a number, BACK + D-pad left / right change it
 * (FLYWHEEL pollen speed, NECTAR +, MARGIN, OFFSET, FINISH), between salvos.
 * Procedure: the arm at HOLD (or within a few degrees: the load's HOLD is the nearest one) and the track empty, Start, feed the elements in with the intake and label each. Hands out of the launcher: the elements really fly.
 * The numbers start at the real speeds since 2026-12-06 (pollen 1450, nectar +100, seeded band and element boost on; they were a slow 750 and +0 so the elements were not yeeted).
 */
@Config
@Disabled   // hidden from the Driver Station for States (2026-12-12, user); remove this line and the import to use it again
@TeleOp(name = "Mixed Salvo Test", group = "Bring-up")
public class MixedSalvoTest extends LinearOpMode {

    public static double TRIGGER_THRESHOLD = 0.3;
    public static int MAX_ELEMENTS = 4;
    /**
     * 2026-12-05 (user: "only use the sensors now and do not rely on me labeling"): the load is what the track sensors CS1 to CS4 read (steady for STACK_STEADY_SEC), not X / B labels. RB is the one launch button, pressed only when the detection looks right; X logs
     * DETECTION BAD with everything the sensors and the beam break read. P pollen, N nectar, ? an unclassified element (launched as a nectar, shown as ?). False: the hand labels of the earlier builds.
     */
    public static boolean SENSED_ONLY = true;
    /**
     * The clear of a fourth element that does not fit starts BY ITSELF (2026-12-05, user: "if we are confident in our determination of the problem case then it should resolve automatically"; the 19:39 run read NPNP for 40 s and nothing happened because the clear
     * waited for RB): the steady sensed load is a problem load (fourthProblemSensed) for AUTO_CLEAR_HOLD_SEC, the arm is at rest and no move is running. One try per load: if the sensors still read a problem load afterwards it is logged and RB decides. SENSED_ONLY only.
     */
    public static boolean AUTO_CLEAR_ENABLED = true;
    public static double AUTO_CLEAR_HOLD_SEC = 0.5;
    /** The flywheel and pusher currents are read this often (ms) so the log shows an element leaving. */
    public static double SIGNAL_REFRESH_MS = 40.0;
    /** RB waits this long for the flywheel's band (and the servo) before it gives up and goes back to the intake. */
    public static double SPINUP_TIMEOUT_SEC = 6.0;
    /**
     * The beam break is read like the Intake Count Study does (2026-12-05, user: so the data lines up with the other counts and the full detection): a thread sends the hub's digital-input command itself every BEAM_POLL_MS and keeps each change of state with
     * the time of the read (BEAM THREAD lines, columns beam_thr / beam_thr_n), beside the once-per-loop BeamBreak (beam_blocked / beam_count). It is paused while the arm moves (nothing enters then), so the salvo is not slowed by it.
     */
    public static boolean BEAM_THREAD = true;
    public static double BEAM_POLL_MS = 3.0;
    /**
     * THE NECTAR WAIT POSITION (2026-12-05, user): when a nectar has come into one of the four track slots, the arm moves to wait this many degrees FORWARD of the HOLD (further into the ramp) so the track can be longer (a nectar is wider than a pollen).
     * The trigger is the track color sensors (CS1 to CS4 read nectar); NECTAR_WAIT_FROM_LABELS also triggers it from a B label, so the test goes on when the sensors miss a nectar (CS2 and CS3 often read it as OTHER). The arm returns to HOLD after the salvo.
     * The exit angles are still measured from the HOLD, so the salvo is planned as before: whether they shift with the arm waiting here is what the verdicts and the flywheel dips of these runs will show.
     */
    public static boolean NECTAR_WAIT_ENABLED = true;
    public static double NECTAR_WAIT_DEG = 30.0;
    /** While the flywheel spins up (RB), the arm goes forward to the launch-ready angle of the load ({@link MixedSalvo#launchReadyDeg}: the first element's predicted exit less READY_MARGIN_DEG, at most 141): a shorter first move, and the first element is near the wheel. */
    public static boolean READY_MOVE_ENABLED = true;
    public static boolean NECTAR_WAIT_FROM_LABELS = true;
    /**
     * 2026-12-05 (user: one or more nectar causes the move; the logs of 17:45 and 17:48): a sensor reading OTHER (unclassified) also counts as a possible nectar for the wait. CS2 and CS3 read nectar as OTHER often (the 17:45 PNNP load had `..OP` while the wait had not started),
     * and a pollen reads as pollen well, so an unclassified element is more likely a nectar than not. A phantom OTHER only moves the arm 30 deg forward and back.
     */
    public static boolean NECTAR_WAIT_ON_UNCLASSIFIED = false;
    /** After every salvo the arm must come to rest within this many degrees of the HOLD (2026-12-05, user: firmly): a move that ends further off is repeated, up to FIRM_HOLD_TRIES times. */
    public static double FIRM_HOLD_TOL_DEG = 1.5;
    public static int FIRM_HOLD_TRIES = 3;
    /**
     * After every salvo, once the arm is firmly at the HOLD and the track reads empty, the production pusher check ({@link PusherCheck}: park the arm in front of CS4 and see it; sweep and correct the zero if a belt tooth has skipped) runs, and ends with the arm at the HOLD.
     * It skips when the track does not read empty within CHECK_WAIT_SEC.
     */
    public static boolean PUSHER_CHECK_AFTER_SALVO = true;
    /**
     * THE TRACK HOLDS ARC LENGTH, NOT FOUR ELEMENTS (2026-12-05, user: two nectars plus two pollen cannot launch, the arm forces the last element out and the order is confused). The arm travels about W_POLLEN 57.5 deg per pollen and W_NECTAR 85.1 per nectar
     * (the arc-length fit): four pollen are 230, three pollen and a nectar 257 (those loads launched), two and two are 285 (PNNP failed three times, NNPP once passed). TRACK_CAPACITY_DEG is a FIRST GUESS between 257 and 285; with the arm at the nectar wait
     * position. The intake stops when the held elements (the larger of the sensed and the labelled) plus one more pollen would not fit, so a load of two nectars stops at three. Measure it: load NNP or PNN and add a pollen by hand with the intake off.
     */
    public static boolean CAPACITY_STOP_ENABLED = true;
    /**
     * THE FOURTH ELEMENT THAT DOES NOT FIT (2026-12-05, user): with two nectars and a pollen in the fourth spot, or three nectars and any fourth, the arm's sweep forces the fourth element out and the order is confused, so the fourth is cleared first and the other
     * three are launched. RETAIN (the user's sequence, untested): the feed wheel runs BACKWARD with the intake stopped for CLEAR_WHEEL_BACK_SEC, the wheel stops and the intake runs OUT for CLEAR_INTAKE_OUT_SEC, both stop, and the wheel runs forward again with the
     * intake stopped, which should leave the fourth element held in the intake; after the salvo it is labelled again and the intake takes it. Not RETAIN: the wheel backward and the intake OUT together until CS1 reads clear (at most CLEAR_EJECT_SEC), and the fourth
     * is gone. Triggered at RB from the labels.
     */
    public static boolean CLEAR_FOURTH_ENABLED = true;
    public static boolean CLEAR_RETAIN = true;
    public static double CLEAR_WHEEL_BACK_SEC = 2.0;
    public static double CLEAR_INTAKE_OUT_SEC = 0.10;
    public static double CLEAR_WHEEL_FRACTION = 1.0;
    public static double CLEAR_EJECT_SEC = 2.0;
    /** After the clear the wheel runs forward with the intake stopped this long before the salvo, to seat the three. */
    public static double CLEAR_SETTLE_SEC = 0.5;
    public static double TRACK_CAPACITY_DEG = 270.0;
    public static double CHECK_SETTLE_SEC = 0.5;
    public static double CHECK_WAIT_SEC = 5.0;
    /**
     * The arm counts as at the wait position within this many degrees of the wait angle (8 in the 17:56 build: an arm resting at 36.8 deg counted as waiting and did not move, 18:00 run; the wait move itself ends 1 to 5 deg short, so this is not
     * used to judge an arm that has been moved there).
     */
    public static double NECTAR_WAIT_TOL_DEG = 3.0;
    /** An arm that has been pushed this far from the wait position goes back to it. */
    public static double NECTAR_WAIT_DRIFT_DEG = 10.0;
    /** An arm resting further than this beyond the wait angle is not moved back (Back + Y); between the tolerance and this it goes back to the wait angle. */
    public static double NECTAR_WAIT_BEYOND_DEG = 20.0;
    /**
     * A track sensor must read a coloured nectar (red or blue, not OTHER) for this long, without a break, before the sensors trigger the wait (2026-12-05, user: only move when a nectar is firmly seen; an all-pollen load showed OTHER for a moment and moved the
     * arm). A B label triggers at once.
     */
    public static double NECTAR_WAIT_CONFIRM_SEC = 0.2;
    /** The track sensors' stack must read the same this long before a change is logged (CS2 and CS3 flicker). */
    public static double STACK_STEADY_SEC = 0.25;
    /** The arm counts as near CS4 within this many degrees of HOLD either way (Mechanisms.ARM_NEAR_*_DEG). */
    public static double ARM_NEAR_DEG = 70.0;
    /** The track should read empty this long after the arm is back at HOLD; if it does not, the stack is logged with the readings against the baselines. */
    public static double EMPTY_CHECK_SEC = 1.5;

    private static final int P_SPEED = 0, P_NECTAR = 1, P_MARGIN = 2, P_OFFSET = 3, P_FINISH = 4, P_SEEDED = 5, P_BOOST = 6;
    private static final String[] PARAM_NAME = {"FLYWHEEL (pollen) ticks/s", "NECTAR + ticks/s", "MARGIN deg", "OFFSET deg", "FINISH deg", "SEEDED BAND (0 bang-bang, 1 seeded)", "ELEMENT BOOST (0 off, 1 on; seeded only)"};
    private static final double[] PARAM_STEP = {10.0, 10.0, 1.0, 1.0, 5.0, 1.0, 1.0};
    private static final double[] PARAM_MIN = {0.0, 0.0, 0.0, -60.0, 300.0, 0.0, 0.0};
    private static final double[] PARAM_MAX = {2200.0, 400.0, 60.0, 60.0, 720.0, 1.0, 1.0};
    /** Static: they survive a Stop and Start of the opmode, not a restart of the robot app. MARGIN, OFFSET and FINISH are copied into {@link MixedSalvo} at the start and on each change. */
    private static final double[] PARAM = {1450.0, 100.0, MixedSalvo.MARGIN_DEG, MixedSalvo.OFFSET_DEG, MixedSalvo.FINISH_DEG, 1.0, 1.0};   // 2026-12-06: the real speeds (the shot test: pollen about 1450, nectar +100), the seeded band and the element boost on
    private static int selected = P_SPEED;

    private enum Flow { INTAKE, SPINUP, SALVO, RETURN, CHECK, CLEAR, HALTED }

    private final List<FlywheelPosition.Element> order = new ArrayList<>();
    private Flow flow = Flow.INTAKE;
    private boolean spinning = false;
    private int missed = 0, loadNo = 0;
    private boolean fired = false, verdictGiven = false;
    private String lastResult = "-", lastLoad = "";
    private double logTurned, logVel, logTarget;
    private String logState = "", logPosition = "", logSlots = "";
    // the track sensors and the nectar wait position
    private boolean waitMoving = false, atWait = false, waitToHold = false, readyMoving = false, waitBeyondLogged = false;
    private final ElapsedTime waitClock = new ElapsedTime();
    private double nectarSeenSince = Double.NaN;
    private String lastStack = "", pendingStack = "";
    private long trackReadSeq = -1L;
    private String steadySensed = "", pendingSensed = "";
    private final ElapsedTime sensedClock = new ElapsedTime();
    private int badCount = 0;
    private final ElapsedTime stackClock = new ElapsedTime(), emptyClock = new ElapsedTime();
    private boolean emptyCheckPending = false;
    private int beamAtLastCheck = 0, beamThrAtLastCheck = 0;
    private String logBeam = "";
    private String logFull = ",,,";
    private String logExit = ",,,,,,,,";   // the exit check's columns (2026-12-08): pusher_vel ... fly_ticks
    /** CS1 is not judged for this long after the arm is back at the HOLD (the arm sweeps past CS1 and the track is emptying), as in the Intake Count Study. */
    public static double CS1_IGNORE_AFTER_SALVO_SEC = 1.5;

    private static double p(int i) {
        return PARAM[i];
    }

    private static String paramText(int i) {
        return String.format(Locale.US, "%s %.0f", PARAM_NAME[i], PARAM[i]);
    }

    private static String allParams() {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < PARAM.length; i++) s.append(i > 0 ? ", " : "").append(paramText(i));
        return s.toString();
    }

    private static void applyParams() {
        MixedSalvo.MARGIN_DEG = PARAM[P_MARGIN];
        MixedSalvo.OFFSET_DEG = PARAM[P_OFFSET];
        MixedSalvo.FINISH_DEG = PARAM[P_FINISH];
        MixedSalvo.BOOST_ENABLED = PARAM[P_BOOST] > 0.5;
    }

    /** The flywheel's control law for this run: the seeded band or the bang-bang (set from the numbers; cleared when the opmode ends). */
    private static String controlMode() {
        return PARAM[P_SEEDED] > 0.5 ? "SEEDED_BAND" : "BANG_BANG";
    }

    /** The order the track sensors read, first out first (CS4 is deepest, it launches first): P pollen, N nectar of either colour, ? something unclassified (O), A the pusher arm; empty slots are left out. */
    private static String sensedOrder(ElementCounter c) {
        return c.sensedLetters();   // four nectar letters (a ? beside them counts) are three nectars: ElementCounter.normalizeLetters
    }

    /** Each sensor's slot, how far its color is from its empty baseline, its alpha and its distance: the numbers the classification and the baselines are judged on. */
    private static String slotDetail(ElementCounter c) {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < ElementCounter.N; i++) {
            s.append(String.format(Locale.US, "%s%s %s shift %.3f alpha %.3f dist %.1f shares %.2f/%.2f/%.2f", i > 0 ? " | " : "", ElementCounter.NAMES[i], c.slotsCompact().charAt(i), c.colorShift(i), c.lastAlpha(i), c.lastDistCm(i),
                    c.lastShare(i, 0), c.lastShare(i, 1), c.lastShare(i, 2)));
        }
        return s.toString();
    }

    /** A sensed order such as "NP?N" as a load: P pollen, N and ? nectar; the arm (A) is not an element. */
    private static List<FlywheelPosition.Element> loadFromLetters(String letters) {
        List<FlywheelPosition.Element> l = new ArrayList<>();
        for (char ch : letters.toCharArray()) {
            if (ch == 'P') l.add(FlywheelPosition.Element.POLLEN);
            else if (ch == 'N' || ch == '?') l.add(FlywheelPosition.Element.NECTAR);
        }
        return l;
    }

    /** DETECTION BAD (X): everything the sensors, the beam break and the full flag read at this moment, for the log. */
    private void logDetectionBad(ElementCounter counter, BeamBreak beam, BeamThread bt, Cs1FullFlag full, Pusher pusher, double clock) {
        badCount++;
        RunLog.event(String.format(Locale.US, "DETECTION BAD #%d at clock %.2f s, flow %s: steady load %s, sensed now %s, stack %s, count %d%s, beam break since the last launch %s (thread %s), CS1 flags gated %s raw %s conf %s, arm %.1f deg past a HOLD | %s",
                badCount, clock, flow, steadySensed.isEmpty() ? "-" : steadySensed, counter != null && counter.isValid() ? (sensedOrder(counter).isEmpty() ? "-" : sensedOrder(counter)) : "NOT READ", counter != null ? counter.slotsCompact() : "-", counter != null ? counter.count() : -1,
                counter != null && counter.hasGap() ? ", GAP" : "", beam == null ? "-" : String.valueOf(beam.count() - beamAtLastCheck), bt == null ? "-" : String.valueOf(bt.count() - beamThrAtLastCheck),
                full.isGated() ? "UP" : "down", full.isRaw() ? "UP" : "down", full.isConf() ? "UP" : "down", pusher.getAnglePastHoldDeg(), counter != null && counter.isValid() ? slotDetail(counter) : "-"));
    }

    /** The load the track sensors read, first out first, as a list: P pollen, N and ? (unclassified: the worst case) nectar, the arm and empty slots left out. */
    private static List<FlywheelPosition.Element> sensedList(ElementCounter c) {
        List<FlywheelPosition.Element> l = new ArrayList<>();
        for (char ch : sensedOrder(c).toCharArray()) {
            if (ch == 'P') l.add(FlywheelPosition.Element.POLLEN);
            else if (ch == 'N' || ch == '?') l.add(FlywheelPosition.Element.NECTAR);
        }
        return l;
    }

    /** True for a load of four that does not fit: three or more nectars, or two nectars with a pollen in the fourth (last labelled) spot. */
    private static boolean fourthProblem(List<FlywheelPosition.Element> l) {
        if (l.size() != 4) return false;
        int n = 0;
        for (FlywheelPosition.Element e : l) if (e == FlywheelPosition.Element.NECTAR) n++;
        return n >= 3 || (n == 2 && l.get(3) == FlywheelPosition.Element.POLLEN);
    }

    /**
     * The same test on what the track sensors read (first out first, CS4 first, so the last letter is the fourth spot): four elements read, no arm, three or more N, or two N with the fourth not a nectar (a ? counts as a pollen here). The 19:17 run: labels NNN
     * and NN while the track held four and three, because the extra element was rammed in past the stopped intake and never labelled, so the labels never said "problem" and nothing was cleared.
     */
    private static boolean fourthProblemSensed(String sensed) {
        if (sensed.length() != 4 || sensed.indexOf('A') >= 0) return false;
        int n = 0;
        for (int i = 0; i < sensed.length(); i++) if (sensed.charAt(i) == 'N') n++;
        return n >= 3 || (n == 2 && sensed.charAt(3) != 'N');
    }

    /** The arc of the arm the elements take: a pollen W_POLLEN_DEG, a nectar W_NECTAR_DEG. */
    private static double widthOf(List<FlywheelPosition.Element> l) {
        double w = 0.0;
        for (FlywheelPosition.Element e : l) w += e == FlywheelPosition.Element.NECTAR ? MixedSalvo.W_NECTAR_DEG : MixedSalvo.W_POLLEN_DEG;
        return w;
    }

    /** The arc of a sensed order such as "NP?N": N a nectar, anything else (P, and ? an unclassified element) a pollen, because a pollen read as OTHER stopped the intake at three elements in the 18:54 run. */
    private static double widthOfLetters(String letters) {
        double w = 0.0;
        for (int i = 0; i < letters.length(); i++) w += letters.charAt(i) == 'N' ? MixedSalvo.W_NECTAR_DEG : MixedSalvo.W_POLLEN_DEG;
        return w;
    }

    /** The load the arm's parking angles are worked out for: the labels, else what the track sensors read. */
    private static List<FlywheelPosition.Element> loadForAngles(ElementCounter c, List<FlywheelPosition.Element> labels) {
        if (!labels.isEmpty()) return labels;
        return c != null && c.isValid() ? sensedList(c) : labels;
    }

    /** Where the arm waits when a nectar is in the track: NECTAR_WAIT_DEG, but never beyond the launch-ready angle of the load (the first element's exit less READY_MARGIN_DEG). */
    private static double waitDegFor(ElementCounter c, List<FlywheelPosition.Element> labels) {
        List<FlywheelPosition.Element> l = loadForAngles(c, labels);
        return l.isEmpty() ? NECTAR_WAIT_DEG : Math.min(NECTAR_WAIT_DEG, MixedSalvo.launchReadyDeg(l));
    }

    /** Why the arm should wait at the nectar wait position now, or null: the track sensors read a nectar, or (NECTAR_WAIT_FROM_LABELS) a B was labelled. */
    private String nectarReason(ElementCounter c, List<FlywheelPosition.Element> labels) {
        if (c != null && c.isValid() && c.hasNectar()) return "the track sensors read nectar (" + c.slotsCompact() + ")";
        if (NECTAR_WAIT_ON_UNCLASSIFIED && c != null && c.isValid()) {
            for (int i = 0; i < ElementCounter.N; i++) if (c.slot(i) == ElementCounter.Slot.OTHER) return "a track sensor reads an unclassified element, a possible nectar (" + c.slotsCompact() + ")";
        }
        if (NECTAR_WAIT_FROM_LABELS && !SENSED_ONLY && labels.contains(FlywheelPosition.Element.NECTAR)) return "a nectar was labelled (" + MixedSalvo.letters(labels) + ")";
        return null;
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Mixed Salvo Test", hardwareMap);
        double flyRefresh = Flywheel.CURRENT_REFRESH_MS, pusherRefresh = Pusher.CURRENT_DISPLAY_REFRESH_MS;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            Flywheel.CURRENT_REFRESH_MS = flyRefresh;
            Pusher.CURRENT_DISPLAY_REFRESH_MS = pusherRefresh;
            RunLog.close();
        }
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher pusher = new Pusher(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);   // 2026-12-05 (user): zero at every init; the arm must rest at the HOLD when the opmode is initialised
        pusher.setAutoCorrect(false);   // only this opmode moves the arm
        Flywheel fly = hardwareMap.tryGet(DcMotorEx.class, "fly_motor_enc") != null ? new Flywheel(hardwareMap) : null;
        Intake intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        FeedWheel feedWheel = FeedWheel.tryCreate(hardwareMap);   // runs all the time like in a match
        FlywheelPosition position = FlywheelPosition.tryCreate(hardwareMap);
        BeamBreak beam = BeamBreak.tryCreate(hardwareMap);
        final BeamThread bt = BEAM_THREAD && beam != null ? BeamThread.tryCreate(hardwareMap, BEAM_POLL_MS) : null;   // the beam break in the second stage: read once per loop and counted, logged only (nothing acts on it)
        ElementCounter counter = ElementCounter.tryCreate(hardwareMap);   // the track color sensors CS1 to CS4 (CS5 is NOT used here: the order is read from the track)
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        ElapsedTime voltClock = new ElapsedTime(), spinClock = new ElapsedTime(), runClock = new ElapsedTime();
        Cs1FullFlag full = new Cs1FullFlag();
        boolean servoOk = position != null && position.isConfigured();
        applyParams();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher zero", "ASSUMED at this init: the arm must rest at the HOLD now (angle reads " + String.format(Locale.US, "%.1f", pusher.getAnglePastHoldDeg()) + ")");
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated (the arm at HOLD, the track empty)" : "NOT CALIBRATED: TICKS_PER_REV is not set");
            telemetry.addData("Flywheel", fly != null ? "present" : "NOT in the configuration");
            telemetry.addData("Flywheel position servo", servoOk ? "present" : "MISSING or its positions are not set (" + FlywheelPosition.SERVO_NAME + ")");
            telemetry.addData("Track color sensors CS1 to CS4", counter != null ? "present" : "NOT all configured: the order is labels only");
            telemetry.addLine(SENSED_ONLY ? "Start: the intake runs. The track sensors read the load; RB launches it when the detection looks right, X = detection bad. Hands out of the launcher." : "Start: the intake runs. Label each element (X pollen, B nectar), then RB launches them all. Hands out of the launcher.");
            telemetry.update();
        }
        if (isStopRequested() || fly == null || !servoOk || !pusher.isCalibrated()) return;
        MixedSalvo salvo = new MixedSalvo(pusher, fly, position);
        salvo.setCounter(counter);
        Flywheel.CURRENT_REFRESH_MS = SIGNAL_REFRESH_MS;
        Pusher.CURRENT_DISPLAY_REFRESH_MS = SIGNAL_REFRESH_MS;
        RunLog.started();
        RunLog.setSampler("flow,state,group,turned_deg,fly_vel,fly_target,fly_pos,slots,beam_blocked,beam_count,beam_thr,beam_thr_n,cs1_occ,cs1_raw,cs1_full,cs1_conf,"
                        + "pusher_vel,pusher_power,pusher_amps,fly_power,fly_amps,pusher_plan_err_deg,pusher_plan_dps,pusher_ff,fly_ticks", 1,
                () -> String.format(Locale.US, "%s,%s,%d,%.1f,%.0f,%.0f,%s,%s,%s,%s,%s", flow, logState, salvo.getGroup(), logTurned, logVel, logTarget, logPosition, logSlots, logBeam, logFull, logExit));
        RunLog.event("BEAM THREAD " + (bt != null ? "on: " + bt.how() + ", period asked " + BEAM_POLL_MS + " ms, paused while the arm moves" : "off (BEAM_THREAD " + BEAM_THREAD + ", beam break " + (beam == null ? "not there" : "there") + ")"));
        if (bt != null) {
            bt.markOrigin();
            bt.start();
        }
        runClock.reset();
        RunLog.event(String.format(Locale.US, "CS1 FULL FLAG (the Intake Count Study's method, judged per load because the labels come late): %s, dwell %.1f s, gate mask %d (CS1 and the sensors in the mask), ignored while a salvo runs and %.1f s after the arm is back; the feed wheel %s", counter != null ? "on" : "OFF (no track sensors)", Cs1FullFlag.DWELL_SEC, Cs1FullFlag.GATE_MASK, CS1_IGNORE_AFTER_SALVO_SEC, feedWheel != null ? "runs with the intake" : "is NOT in the configuration"));
        RunLog.event("COUNTER baselines (the stored empty readings the track sensors are judged against): " + ElementCounter.describeBaselines());
        RunLog.event(String.format(Locale.US, "NECTAR WAIT POSITION: %s, %.0f deg forward of the HOLD (trigger: the track sensors read nectar%s)", NECTAR_WAIT_ENABLED ? "ON" : "off", NECTAR_WAIT_DEG, NECTAR_WAIT_FROM_LABELS ? ", or a B label" : ""));
        RunLog.event(String.format(Locale.US, "SETUP mixed salvo test: model C pollen %.1f, C nectar %.1f, w pollen %.1f, w nectar %.1f, on the arm %.1f shorter | %s | arm %.1f deg past HOLD",
                MixedSalvo.C_POLLEN_DEG, MixedSalvo.C_NECTAR_DEG, MixedSalvo.W_POLLEN_DEG, MixedSalvo.W_NECTAR_DEG, MixedSalvo.ON_ARM_SHORTER_DEG, allParams(), pusher.getAnglePastHoldDeg()));
        position.set(FlywheelPosition.Element.NECTAR);   // the servo has no signal between opmodes; nothing jams at the nectar position
        boolean intakeOn = true, prevTrigger = false, checkStarted = false, afterCheck = false, widthFullLogged = false, rbAuto = false, autoClearTried = false, autoClearTriedLogged = false, clearByAuto = false;
        double problemSince = Double.NaN;
        int clearStep = 0;
        FlywheelPosition.Element carry = null, carryKind = null;
        ElapsedTime clearClock = new ElapsedTime();
        int returnTries = 0;
        ElapsedTime checkClock = new ElapsedTime();
        PusherCheck check = counter != null ? new PusherCheck(pusher, counter) : null;
        RunLog.event(String.format(Locale.US, "PUSHER ZERO: ASSUMED at HOLD at this init (arm %.1f deg past HOLD by definition); the pusher check after each salvo: %s; firm HOLD within %.1f deg, up to %d tries", pusher.getAnglePastHoldDeg(), PUSHER_CHECK_AFTER_SALVO && check != null ? "ON" : "off", FIRM_HOLD_TOL_DEG, FIRM_HOLD_TRIES));
        RunLog.event(SENSED_ONLY ? "INTAKE on from the start: the load is read by the track sensors CS1 to CS4 (no labels); RB launches it when the detection looks right, X logs DETECTION BAD" : "INTAKE on from the start: label each element (X pollen, B nectar), then RB launches them all");

        while (opModeIsActive()) {
            if (check != null && check.isActive()) check.update();   // before the pusher's own update
            pusher.update();
            if (battery != null && voltClock.seconds() > 0.5) {
                voltClock.reset();
                try {
                    double volts = battery.getVoltage();
                    pusher.setBatteryVolts(volts);
                    fly.setBatteryVolts(volts);
                } catch (RuntimeException ignored) {
                }
            }
            fly.setControlModeOverride(controlMode());
            fly.update();
            if (intake != null) intake.update();
            if (beam != null) beam.update();
            logBeam = (beam == null ? "," : (beam.isBlocked() ? "1" : "0") + "," + beam.count()) + "," + (bt == null ? "," : (bt.isBlocked() ? "1" : "0") + "," + bt.count());
            if (bt != null) {
                bt.setPaused(flow != Flow.INTAKE);   // the reads only while the intake runs
                bt.drainToLog();
            }
            if (counter != null) {
                double angle = pusher.getAngleDeg();
                counter.setArmNear(angle <= ARM_NEAR_DEG || angle >= 360.0 - ARM_NEAR_DEG);
                counter.setSweep(salvo.isActive());   // 2026-12-07: the sweep reading and a TR line per read, as in the match opmodes (ElementCounter.SWEEP_READING), here with the typed labels as the truth when SENSED_ONLY is off (else the robot's own sensed load)
                counter.update();
                if (Mechanisms.TRACK_READ_LOG && counter.readSeq() != trackReadSeq) {
                    trackReadSeq = counter.readSeq();
                    for (String line : counter.readLines(angle)) RunLog.event(line);
                }
                // a change of the track's stack is logged once it has read the same for STACK_STEADY_SEC (CS2 and CS3 flicker), with each sensor's readings against its baseline
                String stack = counter.isValid() ? counter.slotsCompact() : "";
                if (!stack.equals(pendingStack)) {
                    pendingStack = stack;
                    stackClock.reset();
                } else if (!stack.isEmpty() && !stack.equals(lastStack) && stackClock.seconds() >= STACK_STEADY_SEC) {
                    RunLog.event(String.format(Locale.US, "TRACK %s -> %s (sensed order first out first: %s, labels %s, count %d%s, arm %.1f deg) | %s", lastStack.isEmpty() ? "-" : lastStack, stack, sensedOrder(counter).isEmpty() ? "-" : sensedOrder(counter),
                            order.isEmpty() ? "-" : MixedSalvo.letters(order), counter.count(), counter.hasGap() ? ", GAP" : "", pusher.getAnglePastHoldDeg(), slotDetail(counter)));
                    lastStack = stack;
                }
                logSlots = stack;
                if (counter.isValid()) {
                    boolean ignoringFull = flow != Flow.INTAKE || emptyClock.seconds() < CS1_IGNORE_AFTER_SALVO_SEC;
                    boolean gate = true;
                    for (int g = 0; g < ElementCounter.N; g++) {
                        if ((Cs1FullFlag.GATE_MASK & (1 << g)) == 0) continue;
                        ElementCounter.Slot gs = counter.slot(g);
                        if (gs == ElementCounter.Slot.EMPTY || gs == ElementCounter.Slot.PUSHER_ARM) gate = false;
                    }
                    full.update(runClock.seconds(), counter.readCount(0), counter.slot(0), gate, ignoringFull);
                    logFull = full.columns();
                }
            }

            // sensors only: the load is the steady reading of the track sensors (INTAKE only; frozen from the press of RB until the load is done)
            if (SENSED_ONLY) {
                if (counter != null && counter.isValid()) {
                    String now = sensedOrder(counter);
                    if (!now.equals(pendingSensed)) {
                        pendingSensed = now;
                        sensedClock.reset();
                    } else if (!now.equals(steadySensed) && sensedClock.seconds() >= STACK_STEADY_SEC) {
                        steadySensed = now;
                    }
                }
                if (flow == Flow.INTAKE) {
                    List<FlywheelPosition.Element> detected = loadFromLetters(steadySensed);
                    if (!detected.equals(order)) {
                        order.clear();
                        order.addAll(detected);
                    }
                }
            }

            boolean back = gamepad1.back;
            boolean aEdge = gamepad1.aWasPressed(), xEdge = gamepad1.xWasPressed(), bEdge = gamepad1.bWasPressed(), yEdge = gamepad1.yWasPressed();
            boolean autoPress = rbAuto;
            boolean lbEdge = gamepad1.leftBumperWasPressed(), rbEdge = gamepad1.rightBumperWasPressed() || rbAuto;
            rbAuto = false;
            boolean upEdge = gamepad1.dpadUpWasPressed(), downEdge = gamepad1.dpadDownWasPressed(), leftEdge = gamepad1.dpadLeftWasPressed(), rightEdge = gamepad1.dpadRightWasPressed();
            if (gamepad1.backWasPressed()) pusher.clearStall();
            double pollenSpeed = p(P_SPEED), nectarSpeed = p(P_SPEED) + p(P_NECTAR);
            FlywheelPosition.Element first = order.isEmpty() ? FlywheelPosition.Element.NECTAR : order.get(0);
            double firstSpeed = first == FlywheelPosition.Element.NECTAR ? nectarSpeed : pollenSpeed;

            // the numbers (Back + D-pad), only while the intake runs (between salvos)
            if (back && (upEdge || downEdge || leftEdge || rightEdge)) {
                if (upEdge) selected = (selected + PARAM.length - 1) % PARAM.length;
                if (downEdge) selected = (selected + 1) % PARAM.length;
                if (leftEdge || rightEdge) {
                    if (flow != Flow.INTAKE) {
                        RunLog.event("NUMBER change ignored: a salvo is running (" + flow + ")");
                    } else {
                        double v = PARAM[selected] + (rightEdge ? 1.0 : -1.0) * PARAM_STEP[selected];
                        PARAM[selected] = Math.max(PARAM_MIN[selected], Math.min(PARAM_MAX[selected], Math.round(v * 100.0) / 100.0));
                        applyParams();
                        RunLog.event("NUMBER " + paramText(selected) + " | " + allParams());
                    }
                }
            }

            // the labels (INTAKE only); with SENSED_ONLY there are none: X says the detection is bad
            if (SENSED_ONLY) {
                if (xEdge) logDetectionBad(counter, beam, bt, full, pusher, runClock.seconds());
                if (bEdge) RunLog.event("B: nothing to do, the load comes from the track sensors (X = detection bad)");
            } else if (xEdge || bEdge) {
                if (flow != Flow.INTAKE) {
                    RunLog.event("LABEL ignored: a salvo is running (" + flow + ")");
                } else if (order.size() >= MAX_ELEMENTS) {
                    RunLog.event("LABELS are full (" + MAX_ELEMENTS + "): Y clears them");
                } else {
                    order.add(xEdge ? FlywheelPosition.Element.POLLEN : FlywheelPosition.Element.NECTAR);
                    RunLog.event("LABEL " + MixedSalvo.letters(order));
                }
            }
            if (yEdge) {
                if (back) {
                    if (flow == Flow.INTAKE || flow == Flow.HALTED) {
                        order.clear();
                        spinning = false;
                        RunLog.event(String.format(Locale.US, "GO TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD, labels cleared", pusher.getAnglePastHoldDeg()));
                        pusher.startPositionMove(pusher.getNearestHoldTicks());
                        waitMoving = false;
                        returnTries = 0;
                        flow = Flow.RETURN;
                    } else {
                        RunLog.event("BACK + Y ignored: a salvo is running (" + flow + ")");
                    }
                } else if (SENSED_ONLY) {
                    RunLog.event("Y: nothing to clear, the load comes from the track sensors (Back + Y takes the arm to the HOLD)");
                } else if (flow == Flow.INTAKE) {
                    RunLog.event("LABELS cleared (" + (order.isEmpty() ? "empty" : MixedSalvo.letters(order)) + ")");
                    order.clear();
                } else {
                    RunLog.event("Y ignored: a salvo is running (" + flow + ")");
                }
            }

            // the pre-spin and the intake switches
            if (lbEdge && flow == Flow.INTAKE) {
                spinning = !spinning;
                RunLog.event("FLYWHEEL pre-spin " + (spinning ? "ON" : "off") + String.format(Locale.US, " (pollen %.0f, nectar %.0f ticks/s)", pollenSpeed, nectarSpeed));
            }
            boolean trigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (trigger && !prevTrigger) intakeOn = !intakeOn;
            prevTrigger = trigger;

            // the one button
            if (rbEdge) {
                if (flow != Flow.INTAKE) {
                    RunLog.event("RB ignored: a salvo is running (" + flow + ")");
                } else if (SENSED_ONLY && (counter == null || !counter.isValid())) {
                    RunLog.event("RB refused: the track sensors are not being read");
                } else if (SENSED_ONLY && !autoPress && !sensedOrder(counter).equals(steadySensed)) {
                    RunLog.event(String.format(Locale.US, "RB ignored: the sensors are still changing (now %s, steady %s); press again when the reading holds", sensedOrder(counter).isEmpty() ? "-" : sensedOrder(counter), steadySensed.isEmpty() ? "-" : steadySensed));
                } else if (SENSED_ONLY && autoPress && !sensedOrder(counter).equals(steadySensed)) {
                    // after the clear the sensors' reading is the load now, steady or not
                    steadySensed = sensedOrder(counter);
                    pendingSensed = steadySensed;
                    order.clear();
                    order.addAll(loadFromLetters(steadySensed));
                    rbAuto = true;   // try again next loop with the load as read now
                    RunLog.event("RB (after the clear): the load is taken as the sensors read it now: " + (steadySensed.isEmpty() ? "-" : steadySensed));
                } else if (order.isEmpty()) {
                    RunLog.event(SENSED_ONLY ? "RB refused: the track sensors read no element" : "RB refused: label the elements first (X pollen, B nectar)");
                } else if (waitMoving) {
                    RunLog.event("RB ignored: the arm is still moving to the nectar wait position");
                } else if (SENSED_ONLY && autoPress && CLEAR_FOURTH_ENABLED && fourthProblemSensed(sensedOrder(counter))) {
                    RunLog.event(String.format(Locale.US, "RB after the clear: the sensors still read %s (a problem load); not clearing again and not launching: press RB when you want it, X if the detection is bad, A/outtake to take an element out", sensedOrder(counter)));
                } else if (CLEAR_FOURTH_ENABLED && (counter != null && counter.isValid() ? fourthProblemSensed(sensedOrder(counter)) : fourthProblem(order))) {
                    RunLog.event(String.format(Locale.US, "CLEAR 4TH: the load %s (the track sensors read %s) does not fit (the fourth element would be forced out by the sweep): %s; the first three are launched, stack now %s, count %d", MixedSalvo.letters(order), counter != null && counter.isValid() ? sensedOrder(counter) : "-",
                            CLEAR_RETAIN ? String.format(Locale.US, "feed wheel backward %.1f s with the intake stopped, then the intake out %.2f s, then the wheel forward again", CLEAR_WHEEL_BACK_SEC, CLEAR_INTAKE_OUT_SEC) : String.format(Locale.US, "feed wheel backward and the intake out until CS1 reads clear (at most %.1f s)", CLEAR_EJECT_SEC),
                            counter != null ? counter.slotsCompact() : "-", counter != null ? counter.count() : -1));
                    String sensedNow = counter != null && counter.isValid() ? sensedOrder(counter) : "";
                    carryKind = sensedNow.length() == 4 ? (sensedNow.charAt(3) == 'N' ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN) : order.get(order.size() - 1);
                    clearStep = 0;
                    clearClock.reset();
                    clearByAuto = false;
                    autoClearTried = true;
                    flow = Flow.CLEAR;
                } else {
                    if (beam != null) {
                        RunLog.event(String.format(Locale.US, "BEAM BREAK COUNT since the last launch: %d (labels %d; the beam is read once per loop, so a fast pass can be missed; shortest block %s ms)", beam.count() - beamAtLastCheck, order.size(),
                                Double.isNaN(beam.shortestBlockedMs()) ? "none yet" : String.format(Locale.US, "%.0f", beam.shortestBlockedMs())));
                        beamAtLastCheck = beam.count();
                    }
                    if (bt != null) {
                        bt.drainToLog();
                        RunLog.event(String.format(Locale.US, "BEAM THREAD COUNT since the last launch: %d (labels %d; the once-per-loop beam break saw %s) | %s", bt.count() - beamThrAtLastCheck, order.size(), beam == null ? "-" : String.valueOf(beam.count() - beamAtLastCheck), bt.stats()));
                        beamThrAtLastCheck = bt.count();
                    }
                    if (counter != null && counter.isValid()) {
                        full.judgeLoad(runClock.seconds(), order.size());
                    }
                    if (counter != null && counter.isValid()) {
                        String sensed = sensedOrder(counter), typed = MixedSalvo.letters(order);
                        RunLog.event(String.format(Locale.US, "ORDER CHECK: labels %s, track sensors %s -> %s (stack %s, count %d%s) | %s", typed, sensed.isEmpty() ? "-" : sensed, sensed.equals(typed) ? "SAME" : "DIFFERENT", counter.slotsCompact(), counter.count(),
                                counter.hasGap() ? ", GAP" : "", slotDetail(counter)));
                    }
                    RunLog.event(String.format(Locale.US, "LAUNCH ALL: load %s, the intake stops, the flywheel spins up for %s (%.0f ticks/s), arm %.1f deg past the nearest HOLD%s", MixedSalvo.letters(order), first, firstSpeed, pusher.getAnglePastHoldDeg(), atWait ? " (at the nectar wait position)" : ""));
                    // the launch-ready angle of THIS load: the arm goes forward to it while the flywheel spins up (never backward, never past it)
                    double ready = MixedSalvo.launchReadyDeg(order);
                    double nowAngle = pusher.getAnglePastHoldDeg();
                    if (READY_MOVE_ENABLED && nowAngle < ready - 3.0) {
                        RunLog.event(String.format(Locale.US, "LAUNCH READY: the arm goes from %.1f to %.0f deg past the HOLD (load %s: first exit predicted at %.0f, less READY_MARGIN %.0f, at most %.0f); the track sensors' load would give %.0f", nowAngle, ready, MixedSalvo.letters(order),
                                MixedSalvo.predictedExitDeg(order, 0), MixedSalvo.READY_MARGIN_DEG, Pusher.LAUNCH_READY_DEG, MixedSalvo.launchReadyDeg(loadForAngles(counter, new ArrayList<FlywheelPosition.Element>()))));
                        pusher.startPositionMove(pusher.getNearestHoldTicks() + ready * Pusher.TICKS_PER_REV / 360.0);
                        readyMoving = true;
                    } else {
                        RunLog.event(String.format(Locale.US, "LAUNCH READY: the arm stays at %.1f deg (the load's launch-ready angle is %.0f%s)", nowAngle, ready, READY_MOVE_ENABLED ? "" : "; the move is off"));
                    }
                    spinning = true;
                    spinClock.reset();
                    flow = Flow.SPINUP;
                }
            }

            // the automatic clear of a problem load of four (sensors only): no button
            if (SENSED_ONLY && AUTO_CLEAR_ENABLED && CLEAR_FOURTH_ENABLED && counter != null) {
                boolean problem = flow == Flow.INTAKE && counter.isValid() && fourthProblemSensed(steadySensed) && sensedOrder(counter).equals(steadySensed) && !waitMoving && pusher.isStopped();
                if (steadySensed.length() < 4) {
                    autoClearTried = false;
                    autoClearTriedLogged = false;
                }
                if (!problem) {
                    problemSince = Double.NaN;
                } else {
                    if (Double.isNaN(problemSince)) problemSince = runClock.seconds();
                    if (runClock.seconds() - problemSince >= AUTO_CLEAR_HOLD_SEC) {
                        if (autoClearTried) {
                            if (!autoClearTriedLogged) {
                                autoClearTriedLogged = true;
                                RunLog.event(String.format(Locale.US, "AUTO CLEAR: the sensors still read the problem load %s after one clear; not trying again by itself (RB clears or launches, X logs the detection as bad)", steadySensed));
                            }
                        } else {
                            RunLog.event(String.format(Locale.US, "AUTO CLEAR 4TH: the steady load %s (stack %s, count %d) does not fit and has read the same for %.1f s: %s; the other three stay for RB", steadySensed, counter.slotsCompact(), counter.count(), AUTO_CLEAR_HOLD_SEC,
                                    CLEAR_RETAIN ? String.format(Locale.US, "feed wheel backward %.1f s with the intake stopped, then the intake out %.2f s, then the wheel forward again", CLEAR_WHEEL_BACK_SEC, CLEAR_INTAKE_OUT_SEC) : String.format(Locale.US, "feed wheel backward and the intake out until CS1 reads clear (at most %.1f s)", CLEAR_EJECT_SEC)));
                            carryKind = steadySensed.charAt(3) == 'N' ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN;
                            clearStep = 0;
                            clearClock.reset();
                            clearByAuto = true;
                            autoClearTried = true;
                            problemSince = Double.NaN;
                            flow = Flow.CLEAR;
                        }
                    }
                }
            }

            // the flow
            boolean finishLoad = false;
            switch (flow) {
                case INTAKE:
                    position.set(spinning && !order.isEmpty() ? first : FlywheelPosition.Element.NECTAR);
                    fly.setTargetVelocity(spinning ? firstSpeed : 0.0);
                    // a nectar in the track (or labelled): the arm waits further into the ramp so the track is longer
                    if (NECTAR_WAIT_ENABLED && !waitMoving && pusher.isStopped()) {
                        String why = nectarReason(counter, order);
                        boolean sensorOnly = why != null && !(NECTAR_WAIT_FROM_LABELS && !SENSED_ONLY && order.contains(FlywheelPosition.Element.NECTAR));
                        if (why == null) nectarSeenSince = Double.NaN;
                        else if (sensorOnly) {
                            if (Double.isNaN(nectarSeenSince)) nectarSeenSince = runClock.seconds();
                            if (runClock.seconds() - nectarSeenSince < NECTAR_WAIT_CONFIRM_SEC) why = null;   // not yet firm
                        }
                        double waitDeg = waitDegFor(counter, order);
                        double nowDeg = pusher.getAnglePastHoldDeg();
                        if (why != null && !atWait && Math.abs(nowDeg - waitDeg) <= NECTAR_WAIT_TOL_DEG) {
                            // the arm already rests at the wait position (left there, or reached by hand): count it as waiting, no move
                            atWait = true;
                            RunLog.event(String.format(Locale.US, "NECTAR WAIT: %s: the arm already rests at %.1f deg past the HOLD (wait angle %.0f), no move", why, nowDeg, waitDeg));
                        } else if (why != null && !atWait && nowDeg > waitDeg + NECTAR_WAIT_BEYOND_DEG) {
                            if (!waitBeyondLogged) {
                                waitBeyondLogged = true;
                                RunLog.event(String.format(Locale.US, "NECTAR WAIT NOT POSSIBLE: %s, but the arm rests at %.1f deg past the HOLD, beyond the wait angle %.0f (Back + Y takes it to the nearest HOLD)", why, nowDeg, waitDeg));
                            }
                        } else if (why != null && !atWait && nowDeg >= -NECTAR_WAIT_TOL_DEG) {
                            waitBeyondLogged = false;
                            RunLog.event(String.format(Locale.US, "NECTAR WAIT: %s: the arm goes from %.1f to %.0f deg past the HOLD (NECTAR_WAIT_DEG %.0f, the load's launch-ready angle %.0f)", why, pusher.getAnglePastHoldDeg(), waitDeg, NECTAR_WAIT_DEG,
                                    MixedSalvo.launchReadyDeg(loadForAngles(counter, order))));
                            pusher.startPositionMove(pusher.getNearestHoldTicks() + waitDeg * Pusher.TICKS_PER_REV / 360.0);
                            waitMoving = true;
                        } else if (atWait && why != null && Math.abs(nowDeg - waitDeg) > NECTAR_WAIT_DRIFT_DEG && waitClock.seconds() > 1.0) {
                            // the arm was pushed off the wait position (the elements or the intake): back to it
                            waitClock.reset();
                            RunLog.event(String.format(Locale.US, "NECTAR WAIT: the arm has left the wait position (%.1f deg past the HOLD, wait angle %.0f): it goes back", nowDeg, waitDeg));
                            pusher.startPositionMove(pusher.getNearestHoldTicks() + waitDeg * Pusher.TICKS_PER_REV / 360.0);
                            waitMoving = true;
                        }
                    }
                    if (atWait && !waitMoving && order.isEmpty() && nectarReason(counter, order) == null && (counter == null || (counter.isValid() && counter.count() == 0)) && pusher.isStopped()) {
                        RunLog.event("NECTAR WAIT over: no nectar is labelled or sensed and the track reads empty: the arm goes back to the HOLD");
                        pusher.startPositionMove(pusher.getNearestHoldTicks());
                        atWait = false;
                        waitMoving = true;   // the same completion check below logs the arrival; it is a move to the HOLD, not to the wait position
                        waitToHold = true;
                    }
                    if (waitMoving && !pusher.isPositionMoveActive()) {
                        waitMoving = false;
                        atWait = !waitToHold;
                        if (waitToHold) {
                            waitToHold = false;
                            RunLog.event(String.format(Locale.US, "NECTAR WAIT left: the arm is %.1f deg past the HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                            break;
                        }
                        RunLog.event(String.format(Locale.US, "NECTAR WAIT reached: the arm is %.1f deg past the HOLD (%s), the stack %s", pusher.getAnglePastHoldDeg(), pusher.getLastResult(), counter != null ? counter.slotsCompact() : "-"));
                    }
                    if (emptyCheckPending && emptyClock.seconds() >= EMPTY_CHECK_SEC && counter != null && counter.isValid()) {
                        emptyCheckPending = false;
                        RunLog.event(String.format(Locale.US, "TRACK AFTER THE SALVO (%.1f s at HOLD, empty expected): %s, count %d, sensed order %s | %s", EMPTY_CHECK_SEC, counter.slotsCompact(), counter.count(), sensedOrder(counter).isEmpty() ? "-" : sensedOrder(counter), slotDetail(counter)));
                    }
                    break;
                case SPINUP:
                    position.set(first);
                    fly.setTargetVelocity(firstSpeed);
                    if (readyMoving && !pusher.isPositionMoveActive()) {
                        readyMoving = false;
                        RunLog.event(String.format(Locale.US, "LAUNCH READY reached: the arm is %.1f deg past the HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                    }
                    if (position.isSettled() && fly.isInLaunchBand() && !readyMoving && pusher.isStopped()) {   // isStopped: the 18:31 run started the salvo at the end of a 129 deg ready move while the arm still coasted and MixedSalvo refused, twice
                        String why = salvo.start(order, pollenSpeed, nectarSpeed);
                        if (why != null) {
                            RunLog.event("LAUNCH ALL refused: " + why + "; back to the intake");
                            readyMoving = false;
                            spinning = false;
                            flow = Flow.INTAKE;
                        } else {
                            loadNo++;
                            fired = true;
                            verdictGiven = false;
                            missed = 0;
                            lastLoad = MixedSalvo.letters(order);
                            flow = Flow.SALVO;
                        }
                    } else if (spinClock.seconds() > SPINUP_TIMEOUT_SEC) {
                        RunLog.event(String.format(Locale.US, "LAUNCH ALL stopped: the flywheel did not reach its band in %.0f s (%.0f of %.0f ticks/s, %s); back to the intake, the labels are kept", SPINUP_TIMEOUT_SEC, fly.getVelocity(), firstSpeed, fly.launchBandState()));
                        spinning = false;
                        readyMoving = false;
                        flow = Flow.INTAKE;
                    }
                    break;
                case SALVO:
                    if (aEdge) salvo.cancel("A pressed");
                    salvo.update(pollenSpeed, nectarSpeed);
                    if (!salvo.isActive()) {
                        lastResult = String.format(Locale.US, "load %d %s: %s", loadNo, lastLoad, salvo.getResult());
                        spinning = false;
                        fly.setTargetVelocity(0.0);
                        if (salvo.getState() == MixedSalvo.State.DONE) {
                            RunLog.event(String.format(Locale.US, "BACK TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD, the flywheel stops", pusher.getAnglePastHoldDeg()));
                            pusher.startPositionMove(pusher.getNearestHoldTicks());
                            returnTries = 0;
                            flow = Flow.RETURN;
                        } else {
                            RunLog.event("HALTED: the salvo did not finish; the arm stays where it is. BACK + Y takes it to the nearest HOLD and starts the intake again");
                            flow = Flow.HALTED;
                        }
                    }
                    break;
                case RETURN:
                    fly.setTargetVelocity(0.0);
                    if (!pusher.isPositionMoveActive()) {
                        double holdErr = pusher.getAnglePastHoldDeg();
                        if (Math.abs(holdErr) > FIRM_HOLD_TOL_DEG && returnTries < FIRM_HOLD_TRIES) {
                            returnTries++;
                            RunLog.event(String.format(Locale.US, "HOLD NOT FIRM: the arm stopped %.1f deg past a HOLD (%s), more than %.1f: move again (try %d of %d)", holdErr, pusher.getLastResult(), FIRM_HOLD_TOL_DEG, returnTries, FIRM_HOLD_TRIES));
                            pusher.startPositionMove(pusher.getNearestHoldTicks());
                        } else {
                            RunLog.event(String.format(Locale.US, "AT HOLD: the arm is %.1f deg past a HOLD (%s)%s", holdErr, pusher.getLastResult(), Math.abs(holdErr) > FIRM_HOLD_TOL_DEG ? ", NOT FIRM after " + returnTries + " tries" : ", firm"));
                            order.clear();
                            spinning = false;
                            atWait = false;
                            waitMoving = false;
                            if (PUSHER_CHECK_AFTER_SALVO && check != null && !afterCheck) {
                                flow = Flow.CHECK;
                                checkStarted = false;
                                checkClock.reset();
                                RunLog.event("PUSHER CHECK next: it starts when the track reads empty and the arm is at rest");
                            } else {
                                finishLoad = true;
                            }
                        }
                    }
                    break;
                case CHECK:
                    fly.setTargetVelocity(0.0);
                    if (!checkStarted) {
                        if (counter != null && counter.isValid() && counter.count() == 0 && pusher.isStopped() && checkClock.seconds() >= CHECK_SETTLE_SEC) {
                            if (check.start()) {
                                checkStarted = true;
                            } else {
                                RunLog.event("PUSHER CHECK could not start: " + check.startRefusal());
                                finishLoad = true;
                            }
                        } else if (checkClock.seconds() > CHECK_WAIT_SEC) {
                            RunLog.event(String.format(Locale.US, "PUSHER CHECK skipped: the track did not read empty (%s, count %d) within %.0f s", counter != null ? counter.slotsCompact() : "-", counter != null ? counter.count() : -1, CHECK_WAIT_SEC));
                            finishLoad = true;
                        }
                    } else if (!check.isActive()) {
                        check.takeFinished();
                        pusher.setAutoCorrect(false);   // the check turns it back on; only this opmode moves the arm
                        RunLog.event(String.format(Locale.US, "PUSHER CHECK finished: %s (%s), the arm is %.1f deg past a HOLD", check.lastResult(), check.lastDetail(), pusher.getAnglePastHoldDeg()));
                        if (Math.abs(pusher.getAnglePastHoldDeg()) > FIRM_HOLD_TOL_DEG) {
                            // the check ends with the arm 5 to 12 deg past the HOLD (its return is a forward-only hold, 18:31 run): a firm return of our own
                            RunLog.event(String.format(Locale.US, "HOLD AFTER THE CHECK: the arm goes from %.1f deg past a HOLD to the nearest HOLD", pusher.getAnglePastHoldDeg()));
                            pusher.startPositionMove(pusher.getNearestHoldTicks());
                            returnTries = 0;
                            afterCheck = true;
                            flow = Flow.RETURN;
                        } else {
                            finishLoad = true;
                        }
                    } else if (!check.isSweeping() && counter != null && counter.isValid() && counter.count() > 0) {
                        check.abort("an element is in the track");
                    }
                    break;
                case CLEAR:
                    fly.setTargetVelocity(0.0);
                    if (aEdge) {
                        RunLog.event("CLEAR 4TH cancelled (A): back to the intake, the labels are kept");
                        clearByAuto = false;
                        flow = Flow.INTAKE;
                    } else if (CLEAR_RETAIN) {
                        if (clearStep == 0 && clearClock.seconds() >= CLEAR_WHEEL_BACK_SEC) {
                            clearStep = 1;
                            clearClock.reset();
                            RunLog.event(String.format(Locale.US, "CLEAR 4TH step 2: the wheel stops, the intake runs out %.2f s (stack %s)", CLEAR_INTAKE_OUT_SEC, counter != null ? counter.slotsCompact() : "-"));
                        } else if (clearStep == 1 && clearClock.seconds() >= CLEAR_INTAKE_OUT_SEC) {
                            clearStep = 2;
                            clearClock.reset();
                            RunLog.event("CLEAR 4TH step 3: the intake stops, the wheel runs forward again");
                        } else if (clearStep == 2 && clearClock.seconds() >= CLEAR_SETTLE_SEC) {
                            if (order.size() >= 4) order.remove(order.size() - 1);   // labels for the fourth: it goes; fewer labels (the extra was rammed in unlabelled): none to remove
                            carry = carryKind;
                            RunLog.event(String.format(Locale.US, "CLEAR 4TH done: the fourth (%s) is held back for after the salvo; labels now %s; stack %s, count %d, CS1 %s", carry == FlywheelPosition.Element.NECTAR ? "N" : "P", MixedSalvo.letters(order),
                                    counter != null ? counter.slotsCompact() : "-", counter != null ? counter.count() : -1, counter != null ? counter.slot(0) : "-"));
                            rbAuto = !clearByAuto;   // a clear that RB started goes on to the launch; an automatic one waits for RB
                            clearByAuto = false;
                            flow = Flow.INTAKE;
                        }
                    } else {
                        boolean cs1Clear = counter != null && counter.isValid() && counter.slot(0) == ElementCounter.Slot.EMPTY;
                        if (clearStep == 0 && ((cs1Clear && clearClock.seconds() >= 0.5) || clearClock.seconds() >= CLEAR_EJECT_SEC)) {
                            RunLog.event(String.format(Locale.US, "CLEAR 4TH step 2: ejected after %.1f s (CS1 %s); the wheel runs forward again", clearClock.seconds(), counter != null ? counter.slot(0) : "-"));
                            clearStep = 2;
                            clearClock.reset();
                        } else if (clearStep == 2 && clearClock.seconds() >= CLEAR_SETTLE_SEC) {
                            if (order.size() >= 4) order.remove(order.size() - 1);
                            RunLog.event(String.format(Locale.US, "CLEAR 4TH done: the fourth is gone; labels now %s; stack %s, count %d", MixedSalvo.letters(order), counter != null ? counter.slotsCompact() : "-", counter != null ? counter.count() : -1));
                            rbAuto = !clearByAuto;
                            clearByAuto = false;
                            flow = Flow.INTAKE;
                        }
                    }
                    break;
                case HALTED:
                    fly.setTargetVelocity(0.0);
                    break;
            }
            if (finishLoad) {
                if (carry != null && SENSED_ONLY) {
                    RunLog.event("CLEAR 4TH: the held-back element is in the intake; the sensors will read it once it is in");
                    carry = null;
                } else if (carry != null) {
                    order.add(carry);   // the held-back fourth is in the intake: the intake takes it in now and it is the first label of the next load
                    RunLog.event("CLEAR 4TH: the held-back element is labelled again: " + MixedSalvo.letters(order));
                    carry = null;
                }
                RunLog.event(String.format(Locale.US, "LOAD DONE: the arm is %.1f deg past a HOLD; the load is cleared and the intake runs again", pusher.getAnglePastHoldDeg()));
                intakeOn = true;
                emptyCheckPending = true;
                if (beam != null) beamAtLastCheck = beam.count();   // the passes counted for the next load start here
                if (bt != null) beamThrAtLastCheck = bt.count();
                emptyClock.reset();
                full.newLoad();
                autoClearTried = false;
                autoClearTriedLogged = false;
                afterCheck = false;
                widthFullLogged = false;
                flow = Flow.INTAKE;
            }

            // the track is full by arc length: the intake stops (the last element would be forced out)
            double heldWidth = Math.max(widthOf(order), counter != null && counter.isValid() ? widthOfLetters(sensedOrder(counter)) : 0.0);
            boolean widthFull = CAPACITY_STOP_ENABLED && flow == Flow.INTAKE && heldWidth > 0.0 && heldWidth + MixedSalvo.W_POLLEN_DEG > TRACK_CAPACITY_DEG;
            if (widthFull && !widthFullLogged) {
                widthFullLogged = true;
                RunLog.event(String.format(Locale.US, "TRACK FULL BY WIDTH: the held elements take %.0f deg (labels %s, track sensors %s) and one more pollen (%.1f) would pass the capacity %.0f: the intake stops", heldWidth, order.isEmpty() ? "-" : MixedSalvo.letters(order),
                        counter != null && counter.isValid() ? sensedOrder(counter) : "-", MixedSalvo.W_POLLEN_DEG, TRACK_CAPACITY_DEG));
            }
            // the intake: on only while the load is taken in (INTAKE, and labelling when SENSED_ONLY is off), never during a salvo
            if (intake != null) intake.setMode(gamepad1.left_trigger > TRIGGER_THRESHOLD ? Intake.Mode.OUT : (flow == Flow.INTAKE && intakeOn && !widthFull && !rbAuto) ? Intake.Mode.IN : (flow == Flow.CLEAR && ((CLEAR_RETAIN && clearStep == 1) || (!CLEAR_RETAIN && clearStep == 0))) ? Intake.Mode.OUT : Intake.Mode.OFF);
            if (feedWheel != null) {
                if (flow == Flow.CLEAR && ((CLEAR_RETAIN && clearStep == 0) || (!CLEAR_RETAIN && clearStep == 0))) feedWheel.runSigned(-FeedWheel.POWER * CLEAR_WHEEL_FRACTION);   // backward, away from the hold
                else if (flow == Flow.CLEAR && CLEAR_RETAIN && clearStep == 1) feedWheel.runSigned(0.0);   // the wheel stops while the intake backs out
                else feedWheel.drive(intake != null && intake.getMode() == Intake.Mode.IN, intake != null && intake.getMode() == Intake.Mode.OUT, false, true);
            }

            // the verdict on the last salvo (only for the log)
            if ((leftEdge || rightEdge) && !back) {
                if (fired && flow != Flow.SPINUP && flow != Flow.SALVO) {
                    if (rightEdge) missed++;
                    verdictGiven = true;
                    RunLog.event(String.format(Locale.US, "VERDICT load %d %s: %s", loadNo, lastLoad, leftEdge ? "EVERY element scored" : missed + " element(s) MISSED so far"));
                    lastResult += leftEdge ? " | ALL SCORED" : " | missed " + missed;
                } else {
                    RunLog.event("D-pad ignored: no finished salvo to give a verdict on");
                }
            }
            if ((upEdge || downEdge) && !back) RunLog.event("NOTE (D-pad up/down): nothing to do here, the servo follows the load");

            logTurned = pusher.getAnglePastHoldDeg();
            logState = salvo.getState() + "/" + pusher.getState();
            logVel = fly.getVelocity();
            logTarget = fly.getTargetVelocity();
            logPosition = position.target() == null ? "" : position.target().name();
            if (counter == null) logSlots = "";
            boolean moving = pusher.isPositionMoveActive();   // the exit check's columns: speed, power and current of both motors (currents every SIGNAL_REFRESH_MS here), the move's plan, the flywheel's count
            logExit = String.format(Locale.US, "%.0f,%.2f,%.2f,%.2f,%.2f,%s,%s,%s,%d", pusher.getVelocityTicksPerSec(), pusher.getAppliedPower() + 0.0, pusher.getCurrentAmps(), fly.getLastPower(), fly.getCurrentAmps(),
                    moving ? String.format(Locale.US, "%.1f", pusher.getPidTrackingErrDeg()) : "", moving ? String.format(Locale.US, "%.0f", pusher.getPidProfileSpeedDegS()) : "",
                    moving ? String.format(Locale.US, "%.3f", pusher.getPidFeedForward()) : "", fly.getPositionTicks());
            RunLog.tick();

            telemetry.addData("Step", flow == Flow.INTAKE ? (SENSED_ONLY ? "INTAKE: the sensors read the load, RB launches it when it looks right" : "INTAKE: label each element, RB launches them all") : flow == Flow.SPINUP ? "SPINNING UP for the first element" : flow == Flow.SALVO
                    ? String.format(Locale.US, "LAUNCHING group %d of %d (%s)", salvo.getGroup() + 1, salvo.getGroupCount(), salvo.currentType()) : flow == Flow.RETURN ? "BACK TO HOLD" : "HALTED: BACK + Y to go to HOLD");
            if (SENSED_ONLY) {
                String nowS = counter != null && counter.isValid() ? sensedOrder(counter) : "NOT READ";
                telemetry.addData("DETECTED LOAD (first out first)", String.format(Locale.US, "%s%s   (P pollen, N nectar, ? unclassified = launched as nectar)   detection-bad presses %d", steadySensed.isEmpty() ? "(none)" : steadySensed,
                        !nowS.equals(steadySensed) && !(nowS.isEmpty() && steadySensed.isEmpty()) ? "   ...reading now " + (nowS.isEmpty() ? "(none)" : nowS) + " (settling)" : "", badCount));
            } else {
                telemetry.addData("Labels (first out first)", order.isEmpty() ? "(none: X pollen, B nectar)" : MixedSalvo.letters(order));
            }
            telemetry.addData("Track sensors", counter == null ? "not configured" : !counter.isValid() ? "NOT READ RECENTLY" : String.format(Locale.US, "%s   sensed order %s (labels %s)   count %d%s", counter.stackString(),
                    sensedOrder(counter).isEmpty() ? "-" : sensedOrder(counter), order.isEmpty() ? "-" : MixedSalvo.letters(order), counter.count(), counter.hasGap() ? "   GAP" : ""));
            telemetry.addData("CS1 full flag (gated / raw / colour-confirmed)", counter == null ? "no track sensors" : String.format(Locale.US, "%s / %s / %s (CS1 %s, gate %s)", full.isGated() ? "UP" : "down", full.isRaw() ? "UP" : "down", full.isConf() ? "UP" : "down", full.isOccupied() ? "reads an element" : "clear", full.gateOpen() ? "open" : "closed"));
            telemetry.addData("Track arc", String.format(Locale.US, "%.0f of %.0f deg (labels %.0f)%s", heldWidth, TRACK_CAPACITY_DEG, widthOf(order), widthFull ? "  FULL BY WIDTH: the intake is stopped" : ""));
            telemetry.addData("Beam break", beam == null ? "not configured" : String.format(Locale.US, "%s, %d passes since Start (once per loop)%s", beam.isBlocked() ? "BLOCKED" : "clear", beam.count(), bt == null ? "" : String.format(Locale.US, ", thread %s %d", bt.isBlocked() ? "BLOCKED" : "clear", bt.count())));
            telemetry.addData("Nectar wait position", !NECTAR_WAIT_ENABLED ? "off" : waitMoving ? "MOVING" : atWait ? String.format(Locale.US, "WAITING at %.0f deg", NECTAR_WAIT_DEG) : "not needed (at HOLD)");
            telemetry.addData("Launch-ready angle (this load)", order.isEmpty() ? String.format(Locale.US, "%.0f (no labels: the cap)", MixedSalvo.launchReadyDeg(order)) : String.format(Locale.US, "%.0f deg past the HOLD: first exit predicted at %.0f less %.0f, at most %.0f", MixedSalvo.launchReadyDeg(order), MixedSalvo.predictedExitDeg(order, 0), MixedSalvo.READY_MARGIN_DEG, Pusher.LAUNCH_READY_DEG));
            telemetry.addData("Servo", "%s%s", position.target(), position.isSettled() ? "" : " (moving)");
            telemetry.addData("Arm", "%.1f deg past the nearest HOLD   %s", pusher.getAnglePastHoldDeg(), pusher.getState());
            telemetry.addData("Flywheel", "%.0f of %.0f ticks/s   %s", fly.getVelocity(), fly.getTargetVelocity(), fly.getTargetVelocity() <= 0.0 ? "off" : fly.isInLaunchBand() ? "in the band" : "NOT in the band");
            telemetry.addData("Last salvo", lastResult);
            telemetry.addData("Number (Back + D-pad)", "> %s", paramText(selected));
            telemetry.addLine(SENSED_ONLY ? "RB launch the detected load and back to HOLD (only when the detection looks right) | X = detection BAD (log) | A cancel | Back + Y arm to HOLD | D-pad left = all scored, right = one missed"
                    : "X pollen, B nectar, Y clear labels | RB launch all and back to HOLD | A cancel | Back + Y arm to HOLD | D-pad left = all scored, right = one missed");
            telemetry.update();
        }
        if (bt != null) {
            bt.stop();
            bt.drainToLog();
            RunLog.event("BEAM THREAD SUMMARY: " + bt.stats());
        }
        RunLog.event("CS1 FULL SUMMARY: " + full.summary());
        salvo.cancel("the opmode stopped");
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        if (counter != null) counter.setSweep(false);   // CS4 back to its usual colour rate
        fly.setTargetVelocity(0.0);
        fly.update();
        fly.setControlModeOverride(null);
        fly.setBoost(false);
        fly.setBoostMargin(Double.NaN);
        pusher.cancelMove();
    }
}
