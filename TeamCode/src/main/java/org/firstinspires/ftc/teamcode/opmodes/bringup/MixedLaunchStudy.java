package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Mixed Launch Study (written 2026-11-16 on the deleted branch flywheel-servo-prototype; RESTORED 2026-12-04 onto integration with the pusher position control merged into Pusher; ran six times on 2026-12-05, 16:05 to 16:40 hub clock; the test sheet is specs/mixed-launch-study.md): ONE opmode for a known, hand-loaded mix of pollen and nectar, at a real launch speed. It has two ways to move the arm, on the same typed load:
 *
 * STEP (A): the arm goes in small steps (5 deg; the first A of a load brings it to APPROACH_BEFORE_DEG short of the first predicted exit in one move) and the user marks what happens. The servo NEVER moves by itself here (D-pad up toggles it), so after an element
 * has left the user can keep stepping at the OLD gap until the next element of the other type touches the wheel: the degrees between are the WINDOW, the room a stop has at that boundary. It measures, per load: where each element leaves (with its type typed
 * in, not inferred), the window pollen-then-nectar (at the pollen gap: the wheel grabs the nectar and stalls, seen by itself; the arm then backs off BACKOFF deg so the element rolls back down the ramp), the window nectar-then-pollen (at the nectar gap: the pollen
 * is pushed out without a launch, D-pad right), and whether a back-off clears the wheel. The screen shows each exit against the prediction and the windows, so OFFSET and MARGIN can be set on the spot.
 *
 * RUN (RB): the whole load in one go, the way a match would: elements of one type go through with the arm moving, the arm stops only where the type changes, at (the predicted exit of the last element of that type + MARGIN), optionally backs off REVERSE deg,
 * the servo moves, the arm goes on. It logs the time from the first move to the last element's stop and the value per second (a nectar counts NECTAR_VALUE pollen), to compare with the pollen-only TeleOp salvo (about 1.1 s for 4 pollen, 2026-11-14). After it the
 * user gives the verdict: D-pad left = every element scored, D-pad right = one missed (once per missed element).
 *
 * The prediction is the arc-length model fitted by tools/logs/arc_length_fit.py (model B, the 15 deg steps of 2026-11-15): the element in position k leaves when the arm has turned C[its type] minus the widths of the elements behind it, plus
 * ON_ARM_SHORTER_DEG unless it rests on the arm, plus OFFSET (-20 as set; 21 at first: the 5 deg steps left that much later than the 15 deg ones).
 *
 * SPEED (2026-12-05, user: "pollen launched from a nectar position is absolutely no good", and nectar needs about +100 ticks/s): the flywheel speed follows the servo. FLYWHEEL is the POLLEN speed (1410, the near-cell spots 4 to 6) and NECTAR is added while the
 * servo is at the nectar position (+100), so every type change in a RUN also changes the speed, and RUN waits for the flywheel's band after the servo (up to BAND_TIMEOUT_SEC) as it did. The log has "FLYWHEEL TARGET a -> b" and "FLYWHEEL in its band ... s after the
 * target changed": how long a pollen-to-nectar spin-up and a nectar-to-pollen coast-down take. FLYWHEEL defaults to a SLOW 750 and NECTAR + to 0 (2026-12-05, user: do not yeet the elements); for a real-speed run set 1410 and +100 and stand at near-cell spot 4, 5 or 6 (about 38 in from the cell), aimed at it by hand. The exit angles may depend on the speed: repeat test 1 after changing it.
 *
 * Everything on gamepad 1 (no dashboard needed):
 *   X pollen onto the load, B nectar (the order they went in, first in = first out), Y clears the load and turns the arm FORWARD to the next HOLD (the servo goes to NECTAR first: nothing jams there)
 *   A one step (hold it: a step after each measurement)     BACK + A one step in REVERSE     RB run the whole load     LB flywheel on / off     RT intake toggle, LT (hold) outtake
 *   D-pad left  the front element LEFT (a real launch)     D-pad right  it came out WEAK (pushed out, no real launch)     D-pad down  the front element is TOUCHING the wheel     D-pad up  servo to the other position
 *   BACK + D-pad up / down  choose a number     BACK + D-pad left / right  change it: FLYWHEEL (pollen), STEP, OFFSET, MARGIN, REVERSE, BACKOFF, RUN ACCEL, RUN TOP, SERVO WAIT, NECTAR + (they keep their values until the robot app restarts)
 * Procedure: the arm at HOLD and the track empty, load by hand, type the load, LB, then A (or RB). Hands out of the launcher: the elements really fly.
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Mixed Launch Study", group = "Bring-up")
public class MixedLaunchStudy extends LinearOpMode {

    /** The arc-length model (arm degrees; tools/logs/arc_length_fit.py, model B, 15 deg steps, 2026-11-16): the angle past the load's HOLD at which an element resting on the arm leaves, each type's width, and how much shorter the element on the arm counts. */
    public static double C_POLLEN_DEG = 358.1, C_NECTAR_DEG = 340.2, W_POLLEN_DEG = 57.5, W_NECTAR_DEG = 85.1, ON_ARM_SHORTER_DEG = 10.6;
    /** The first A of a load turns the arm to this many degrees short of the first predicted exit in one move (the earliest marks of 2026-11-15, the 15 deg steps, lay 21 deg before the prediction with OFFSET 21). */
    public static double APPROACH_BEFORE_DEG = 50.0;
    /** After a RUN the arm turns on, forward, to this many degrees past the load's HOLD: the next HOLD ahead of the last exit. */
    public static double FINISH_DEG = 720.0;
    /** Seconds the arm rests after a step before the step is logged and the next may start (the element has time to leave, the user to mark it). */
    public static double MEASURE_SEC = 0.4;
    /** A held this long repeats the step. */
    public static double REPEAT_AFTER_SEC = 0.4;
    /** The longest wait for the flywheel's launch band before a step or a RUN move starts anyway. */
    public static double BAND_TIMEOUT_SEC = 1.5;
    /** A flywheel under STALL_FRACTION of its speed for STALL_SEC has an element jammed in it: the arm stops and backs off. Still under it STALL_OFF_SEC later: the flywheel is turned off. */
    public static double STALL_FRACTION = 0.5, STALL_SEC = 0.12, STALL_OFF_SEC = 1.0;
    /** A nectar's value in pollen (user, 2026-11-16: it weighs 1.67 times a pollen toward a tip). */
    public static double NECTAR_VALUE = 1.67;
    public static int MAX_ELEMENTS = 4;
    public static double TRIGGER_THRESHOLD = 0.3;
    /** The flywheel's and the pusher's motor currents are read this often here (ms; 250 elsewhere), to see afterwards whether either shows an element leaving. Costs two hub reads per loop. */
    public static double SIGNAL_REFRESH_MS = 40.0;
    /** The Pusher gives a move up after MOVE_TIMEOUT_S (3 s); a RUN of one type turns 720 deg in one move (about 2.8 s as tuned, longer with a lower RUN TOP), so it gets this long here. */
    public static double MOVE_TIMEOUT_SEC = 6.0;

    private static final int P_SPEED = 0, P_STEP = 1, P_OFFSET = 2, P_MARGIN = 3, P_REVERSE = 4, P_BACKOFF = 5, P_ACCEL = 6, P_TOP = 7, P_SERVO_WAIT = 8, P_NECTAR = 9;
    private static final String[] PARAM_NAME = {"FLYWHEEL ticks/s", "STEP deg", "OFFSET deg", "MARGIN deg", "REVERSE deg", "BACKOFF deg", "RUN ACCEL deg/s2", "RUN TOP deg/s", "SERVO WAIT s", "NECTAR + ticks/s"};
    private static final String[] PARAM_HELP = {
            "the POLLEN launch speed (the nectar speed is this + NECTAR; the flywheel goes to it with the servo)",
            "one step of A",
            "added to every predicted exit",
            "RUN stops this far past the predicted exit of the last element before a type change (set it to about half the smallest window)",
            "RUN backs the arm off this far at a type change before the servo moves (0 = no reverse)",
            "the arm backs off this far when the flywheel stalls",
            "RUN's arm acceleration (400 = as tuned)",
            "RUN's arm top speed (400 = as tuned)",
            "RUN waits this long after the servo's travel time",
            "added to the launch speed while the servo is at NECTAR (100: the 2026-12-05 grid run)"};
    private static final double[] PARAM_STEP = {10.0, 1.0, 1.0, 1.0, 5.0, 5.0, 100.0, 50.0, 0.05, 10.0};
    private static final double[] PARAM_MIN = {0.0, 1.0, -60.0, 0.0, 0.0, 0.0, 100.0, 100.0, 0.0, 0.0};
    private static final double[] PARAM_MAX = {2200.0, 30.0, 60.0, 60.0, 60.0, 90.0, 3000.0, 800.0, 1.0, 400.0};
    /** The numbers changed from the gamepad (2026-12-05, user: run the flywheel SLOW so the elements are not yeeted: FLYWHEEL 750 ticks/s and NECTAR + 0; the real speeds are 1410 pollen and +100 nectar at the near-cell spots 4 to 6 from the Launch Grid Tuner run. OFFSET is -20: in the 16:15 run every element left about 41 deg EARLIER than the old model + 21 predicted, which put the first one out during the approach move). Static: they survive a Stop and Start of the opmode, not a restart of the robot app. MARGIN 6 is only a start: set it from the windows STEP measures. */
    private static final double[] PARAM = {750.0, 5.0, -20.0, 6.0, 0.0, 30.0, 400.0, 400.0, 0.05, 0.0};
    private static int selected = P_OFFSET;

    private enum Phase { IDLE, STEPPING, MEASURING, BACKOFF, RUN_WAIT, RUN_MOVE, RUN_REVERSE, GO_HOLD }

    private Pusher pusher;
    private Flywheel fly;
    private Intake intake;
    private FeedWheel feedWheel;   // runs all the time like in a match (2026-12-05, user: it was not moving here: this opmode builds its own intake, not Mechanisms)
    private FlywheelPosition position;

    private final List<FlywheelPosition.Element> order = new ArrayList<>();
    private int front = 0;              // how many elements of the load are marked gone: order.get(front) is the one at the wheel
    private boolean started = false;    // the load's HOLD is fixed and the arm has been asked to leave it
    private boolean ranLoad = false;    // this load went through RUN: D-pad left / right are the verdict
    private double holdTicks = 0.0;     // the HOLD the load started from: every angle is measured from it
    private Phase phase = Phase.IDLE;
    private final ElapsedTime phaseClock = new ElapsedTime();
    private boolean spinning = false, readySeen = false;

    // STEP
    private int stepNo = 0;
    private boolean stepPending = false, pendingReverse = false;
    private final ElapsedTime pendingClock = new ElapsedTime(), aDownClock = new ElapsedTime(), idleClock = new ElapsedTime(), upClock = new ElapsedTime();
    /** A D-pad left or right this soon after an up press is the same finger sliding onto a diagonal, not a mark (2026-12-05 16:40 run: up then right 28 ms later marked the nectar WEAK and finished the load). */
    private static final double DIAGONAL_SEC = 0.25;
    private double stepFromDeg = 0.0, stepCmdDeg = 0.0, lastLoDeg = Double.NaN, lastHiDeg = Double.NaN, flyBefore = 0.0, flyLowest = 0.0;
    private boolean servoMovedAtRest = false;

    // marks
    private double prevExitLoDeg = Double.NaN, prevExitHiDeg = Double.NaN;
    private String prevExitName = "";
    private double residualSum = 0.0, smallestWindowDeg = Double.NaN;
    private int residualCount = 0, loadNo = 0, missed = 0;
    private String lastText = "-", windowText = "none measured yet";

    // the stall guard
    private boolean wasLow = false, stallHandled = false;
    private final ElapsedTime lowClock = new ElapsedTime();

    // RUN
    private final List<FlywheelPosition.Element> runTypes = new ArrayList<>();
    private final List<Integer> runLast = new ArrayList<>();
    private final List<Double> runStops = new ArrayList<>();
    private int runGroup = 0;
    private boolean settledSeen = false, lastStopPassed = false;
    private final ElapsedTime settledClock = new ElapsedTime(), runClock = new ElapsedTime(), moveClock = new ElapsedTime();
    private double runSeconds = Double.NaN, runWaitSec = 0.0, runMoveFromDeg = 0.0;
    private String runText = "-";
    private double tunedAccel, tunedTop;

    private double lastSpeedWanted = 0.0;                    // the flywheel speed last asked for (0 while it is off), to log each change and the time to reach the band
    private final ElapsedTime speedChangeClock = new ElapsedTime();
    private boolean speedChangeOpen = false;
    private double logTurned, logPast, logPusherPower, logPusherAmps, logProfileErr, logVel, logTarget, logFlyPower, logFlyAmps;
    private String logState = "", logPosition = "", logOrder = "";
    private boolean logSettled;

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Mixed Launch Study", hardwareMap);
        double flyRefresh = Flywheel.CURRENT_REFRESH_MS, pusherRefresh = Pusher.CURRENT_DISPLAY_REFRESH_MS, moveTimeout = Pusher.MOVE_TIMEOUT_S;
        tunedAccel = Pusher.PID_MAX_ACCEL_DEG_S2;
        tunedTop = Pusher.PID_MAX_SPEED_DEG_S;
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            Flywheel.CURRENT_REFRESH_MS = flyRefresh;
            Pusher.CURRENT_DISPLAY_REFRESH_MS = pusherRefresh;
            Pusher.PID_MAX_ACCEL_DEG_S2 = tunedAccel;
            Pusher.PID_MAX_SPEED_DEG_S = tunedTop;
            Pusher.MOVE_TIMEOUT_S = moveTimeout;
            RunLog.close();
        }
    }

    private static double p(int which) {
        return PARAM[which];
    }

    /** The speed the flywheel is asked for: the pollen speed, plus NECTAR while the servo is (being sent) to the nectar position, so a type change moves the speed with the servo. */
    private double speedNow() {
        return p(P_SPEED) + (position != null && position.target() == FlywheelPosition.Element.NECTAR ? p(P_NECTAR) : 0.0);
    }

    private static char letter(FlywheelPosition.Element e) {
        return e == FlywheelPosition.Element.NECTAR ? 'N' : 'P';
    }

    private String orderText() {
        StringBuilder s = new StringBuilder();
        for (FlywheelPosition.Element e : order) s.append(letter(e));
        return s.toString();
    }

    private static String paramText(int i) {
        return String.format(Locale.US, i == P_SERVO_WAIT ? "%s %.2f" : "%s %.0f", PARAM_NAME[i], PARAM[i]);
    }

    private static String allParams() {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < PARAM.length; i++) s.append(i > 0 ? ", " : "").append(paramText(i));
        return s.toString();
    }

    /** The arm angle, degrees past the load's HOLD, at which the element in position k (0 = the first out) of the load is predicted to leave. */
    private double predicted(int k) {
        double a = order.get(k) == FlywheelPosition.Element.NECTAR ? C_NECTAR_DEG : C_POLLEN_DEG;
        for (int j = k + 1; j < order.size(); j++) a -= order.get(j) == FlywheelPosition.Element.NECTAR ? W_NECTAR_DEG : W_POLLEN_DEG;
        if (k < order.size() - 1) a += ON_ARM_SHORTER_DEG;
        return a + p(P_OFFSET);
    }

    private String predictedText() {
        StringBuilder s = new StringBuilder();
        for (int k = 0; k < order.size(); k++) s.append(String.format(Locale.US, "%s%c %.0f", k > 0 ? "  " : "", letter(order.get(k)), predicted(k)));
        return s.toString();
    }

    private double turned() {
        return (pusher.getUnwrappedTicks() - holdTicks) * 360.0 / Pusher.TICKS_PER_REV;
    }

    private double ticksAt(double deg) {
        return holdTicks + deg * Pusher.TICKS_PER_REV / 360.0;
    }

    private String frontName() {
        return front < order.size() ? String.format(Locale.US, "#%d %s", front + 1, order.get(front)) : "none";
    }

    private boolean rightGap() {
        return front < order.size() && position.target() == order.get(front);
    }

    private String gapText() {
        return (position.target() == null ? "not commanded" : position.target().name()) + (front >= order.size() ? "" : rightGap() ? " = the RIGHT gap" : " = the WRONG gap");
    }

    /** Fixes the load's HOLD and sets the servo for the first element. False (with the reason in the log when asked for) when the load cannot start. */
    private boolean startLoad(String what, boolean say) {
        if (!spinning) {
            if (say) RunLog.event(what + " refused: the flywheel is off (LB)");
            return false;
        }
        // (2026-12-05, user: do not stop the test from starting because the arm is off the HOLD) no refusal: the load's HOLD is the NEAREST one, and every angle is measured from it, so an arm that rests a few degrees
        // past it (the 16:28 run: +12.1 deg after a clear) simply starts from there; Y still takes the arm to the nearest HOLD (forward or back) when you want it exactly there.
        if (Math.abs(pusher.getAnglePastHoldDeg()) > Pusher.HOLD_TOLERANCE_DEG && say) {
            RunLog.event(String.format(Locale.US, "%s: the arm is %.1f deg past the nearest HOLD: starting from there (the load's HOLD is that HOLD)", what, pusher.getAnglePastHoldDeg()));
        }
        holdTicks = pusher.getNearestHoldTicks();
        started = true;
        front = 0;
        stepNo = 0;
        missed = 0;
        loadNo++;
        lastLoDeg = lastHiDeg = prevExitLoDeg = prevExitHiDeg = Double.NaN;
        prevExitName = "";
        position.set(order.get(0));
        RunLog.event(String.format(Locale.US, "LOAD %d (%s) %s, first out first; predicted exits (deg past this HOLD): %s | %s", loadNo, what, orderText(), predictedText(), allParams()));
        return true;
    }

    /** The arm range, degrees past the load's HOLD, in which something the user (or the stall guard) just noticed happened: {low, high}. */
    private double[] markRange() {
        double now = turned();
        if (phase == Phase.STEPPING || phase == Phase.MEASURING) return new double[]{Math.min(stepFromDeg, now), Math.max(stepFromDeg, now)};
        if (servoMovedAtRest || Double.isNaN(lastLoDeg)) return new double[]{now, now};
        return new double[]{Math.min(lastLoDeg, lastHiDeg), Math.max(lastLoDeg, lastHiDeg)};
    }

    private String markWhen() {
        if (phase == Phase.STEPPING || phase == Phase.MEASURING) return "during step " + stepNo;
        if (phase != Phase.IDLE) return "during " + phase;
        if (servoMovedAtRest) return "at rest, after the servo moved";
        return Double.isNaN(lastLoDeg) ? "before any step" : "after step " + stepNo;
    }

    /** The room since the previous exit, as text, and the smallest such room at a wrong gap kept for the screen. */
    private String sincePrevious(double lo, double hi, boolean isWindow, String what) {
        if (Double.isNaN(prevExitHiDeg)) return "";
        double atLeast = Math.max(0.0, lo - prevExitHiDeg), about = 0.5 * (lo + hi) - 0.5 * (prevExitLoDeg + prevExitHiDeg);
        if (isWindow) {
            if (Double.isNaN(smallestWindowDeg) || atLeast < smallestWindowDeg) smallestWindowDeg = atLeast;
            windowText = String.format(Locale.US, "%s after %s: at least %.0f, about %.0f deg (load %d %s)", what, prevExitName, atLeast, about, loadNo, orderText());
        }
        return String.format(Locale.US, " | since %s left: at least %.0f, about %.0f deg%s", prevExitName, atLeast, about, isWindow ? " = the WINDOW at this boundary" : "");
    }

    private void markExit(boolean weak) {
        if (!started || front >= order.size()) {
            RunLog.event("EXIT mark ignored: no element of the load is left to mark (type the load, or Y for a new one)");
            return;
        }
        double[] r = markRange();
        FlywheelPosition.Element type = order.get(front);
        boolean right = rightGap();
        double mid = 0.5 * (r[0] + r[1]), pred = predicted(front);
        String since = sincePrevious(r[0], r[1], !right, type + " came out at the wrong gap");
        if (right && !weak && !(servoMovedAtRest && phase == Phase.IDLE)) {   // a launch set off by the servo closing the gap says nothing about where the arm pushes an element out
            residualSum += mid - pred;
            residualCount++;
        }
        lastText = String.format(Locale.US, "#%d %s %s at %.0f to %.0f, %+.0f from the prediction, servo %s", front + 1, type, weak ? "WEAK" : "LEFT", r[0], r[1], mid - pred, position.target());
        RunLog.event(String.format(Locale.US, "EXIT %d of %d (load %d %s): %s %s, servo at %s, arm %.1f to %.1f deg past the load's HOLD (%s), predicted %.1f, measured %+.1f from it%s",
                front + 1, order.size(), loadNo, orderText(), type, weak ? "came out WEAK (no real launch)" : "LEFT (a real launch)", gapText(), r[0], r[1], markWhen(), pred, mid - pred, since));
        prevExitLoDeg = r[0];
        prevExitHiDeg = r[1];
        prevExitName = "#" + (front + 1) + " " + type;
        front++;
        servoMovedAtRest = false;
        if (front == order.size()) RunLog.event("LOAD " + loadNo + " done: every element is marked. Y clears the load and turns the arm on to the next HOLD");
    }

    private void noteTouch(String how) {
        double[] r = markRange();
        boolean wrong = front < order.size() && !rightGap();
        String since = sincePrevious(r[0], r[1], wrong, frontName() + " touched the wheel");
        lastText = String.format(Locale.US, "%s: %s at %.0f to %.0f, servo %s", how, frontName(), r[0], r[1], position.target());
        RunLog.event(String.format(Locale.US, "TOUCH (%s): the front element %s, servo at %s, arm %.1f to %.1f deg past the load's HOLD (%s), flywheel %.0f of %.0f ticks/s%s",
                how, frontName(), gapText(), r[0], r[1], markWhen(), fly.getVelocity(), speedNow(), since));
    }

    private void endRun(String how) {
        Pusher.PID_MAX_ACCEL_DEG_S2 = tunedAccel;
        Pusher.PID_MAX_SPEED_DEG_S = tunedTop;
        double value = 0.0;
        for (FlywheelPosition.Element e : order) value += e == FlywheelPosition.Element.NECTAR ? NECTAR_VALUE : 1.0;
        boolean timed = !Double.isNaN(runSeconds);
        runText = String.format(Locale.US, "load %d %s %s: %s, value %.2f%s", loadNo, orderText(), how, timed ? String.format(Locale.US, "%.2f s", runSeconds) : "no time",
                value, timed ? String.format(Locale.US, " = %.2f per s if all scored", value / Math.max(0.05, runSeconds)) : "");
        RunLog.event(String.format(Locale.US, "RUN %s: load %d %s, %d type change(s), %s from the first move to the last element's stop, value %.2f (a nectar = %.2f)%s, arm now %.1f deg past the load's HOLD | %s | VERDICT: D-pad left = every element scored, D-pad right = one missed (once per element)",
                how, loadNo, orderText(), runTypes.size() - 1, timed ? String.format(Locale.US, "%.2f s", runSeconds) : "not reached", value, NECTAR_VALUE,
                timed ? String.format(Locale.US, " = %.2f per s if every element scored", value / Math.max(0.05, runSeconds)) : "", turned(), allParams()));
        front = order.size();
        phase = Phase.IDLE;
        idleClock.reset();
    }

    private void startRunGroupWait() {
        position.set(runTypes.get(runGroup));
        settledSeen = false;
        phase = Phase.RUN_WAIT;
        phaseClock.reset();
    }

    private void run() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        pusher = new Pusher(hardwareMap, Pusher.Reference.CONTINUE);
        pusher.setAutoCorrect(false);   // only this opmode moves the arm
        fly = hardwareMap.tryGet(DcMotorEx.class, "fly_motor_enc") != null ? new Flywheel(hardwareMap) : null;
        intake = hardwareMap.tryGet(DcMotorEx.class, "intake") != null ? new Intake(hardwareMap) : null;
        feedWheel = FeedWheel.tryCreate(hardwareMap);
        position = FlywheelPosition.tryCreate(hardwareMap);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        ElapsedTime voltClock = new ElapsedTime();
        boolean servoOk = position != null && position.isConfigured();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Pusher", pusher.isCalibrated() ? "calibrated (the arm must be at HOLD, the track empty)" : "NOT CALIBRATED: TICKS_PER_REV is not set");
            if (pusher.isCalibrated() && Math.abs(pusher.getAnglePastHoldDeg()) > Pusher.HOLD_TOLERANCE_DEG) telemetry.addData("Arm is off HOLD", "%.1f deg past the nearest HOLD: the test starts from there anyway (Y after Start takes it to the HOLD)", pusher.getAnglePastHoldDeg());
            telemetry.addData("Flywheel", fly != null ? "present" : "NOT in the configuration");
            telemetry.addData("Flywheel position servo", servoOk ? "present" : "MISSING or its positions are not set (" + FlywheelPosition.SERVO_NAME + "): this study needs it");
            telemetry.addLine("Load by hand, Start, type the load (X pollen, B nectar), LB flywheel, then A steps or RB runs it. Hands out of the launcher.");
            telemetry.update();
        }
        if (isStopRequested() || fly == null || !servoOk || !pusher.isCalibrated()) return;
        Flywheel.CURRENT_REFRESH_MS = SIGNAL_REFRESH_MS;
        Pusher.CURRENT_DISPLAY_REFRESH_MS = SIGNAL_REFRESH_MS;
        Pusher.MOVE_TIMEOUT_S = Math.max(Pusher.MOVE_TIMEOUT_S, MOVE_TIMEOUT_SEC);
        RunLog.started();
        RunLog.setSampler("phase,front,turned_deg,past_hold_deg,pusher_state,pusher_power,pusher_amps,profile_err_deg,fly_vel,fly_target,fly_power,fly_amps,fly_pos,servo_settled,order", 1,
                () -> String.format(Locale.US, "%s,%d,%.1f,%.1f,%s,%.3f,%.2f,%s,%.0f,%.0f,%.2f,%.2f,%s,%d,%s", phase, front, logTurned, logPast, logState, logPusherPower, logPusherAmps,
                        Double.isNaN(logProfileErr) ? "" : String.format(Locale.US, "%.1f", logProfileErr), logVel, logTarget, logFlyPower, logFlyAmps, logPosition, logSettled ? 1 : 0, logOrder));
        RunLog.event(String.format(Locale.US, "SETUP mixed launch study: model C pollen %.1f, C nectar %.1f, w pollen %.1f, w nectar %.1f, on the arm %.1f shorter; approach %.0f deg before the first exit; nectar value %.2f; arm tuned at %.0f deg/s2, %.0f deg/s | %s | arm %.1f deg past HOLD",
                C_POLLEN_DEG, C_NECTAR_DEG, W_POLLEN_DEG, W_NECTAR_DEG, ON_ARM_SHORTER_DEG, APPROACH_BEFORE_DEG, NECTAR_VALUE, tunedAccel, tunedTop, allParams(), pusher.getAnglePastHoldDeg()));
        position.set(FlywheelPosition.Element.NECTAR);   // the servo has no signal between opmodes; nothing jams at the nectar position
        holdTicks = pusher.getNearestHoldTicks();
        boolean intakeOn = false, prevTrigger = false;
        idleClock.reset();

        while (opModeIsActive()) {
            pusher.update();
            if (battery != null && voltClock.seconds() > 0.5) {
                voltClock.reset();
                try {
                    pusher.setBatteryVolts(battery.getVoltage());
                } catch (RuntimeException ignored) {
                }
            }
            fly.update();
            if (intake != null) intake.update();
            if (!started) holdTicks = pusher.getNearestHoldTicks();

            // every button edge is read once per loop, whatever is done with it
            boolean back = gamepad1.back;
            boolean aEdge = gamepad1.aWasPressed(), xEdge = gamepad1.xWasPressed(), bEdge = gamepad1.bWasPressed(), yEdge = gamepad1.yWasPressed();
            boolean lbEdge = gamepad1.leftBumperWasPressed(), rbEdge = gamepad1.rightBumperWasPressed();
            boolean upEdge = gamepad1.dpadUpWasPressed(), downEdge = gamepad1.dpadDownWasPressed(), leftEdge = gamepad1.dpadLeftWasPressed(), rightEdge = gamepad1.dpadRightWasPressed();
            if (gamepad1.backWasPressed()) pusher.clearStall();
            boolean idle = phase == Phase.IDLE;
            boolean running = phase == Phase.RUN_WAIT || phase == Phase.RUN_MOVE || phase == Phase.RUN_REVERSE;
            double vel = fly.getVelocity();

            // the numbers (Back + D-pad)
            if (back) {
                if (upEdge) selected = (selected + PARAM.length - 1) % PARAM.length;
                if (downEdge) selected = (selected + 1) % PARAM.length;
                if (leftEdge || rightEdge) {
                    if (!idle) {
                        RunLog.event("NUMBER change ignored: the arm is busy (" + phase + ")");
                    } else {
                        double v = PARAM[selected] + (rightEdge ? 1.0 : -1.0) * PARAM_STEP[selected];
                        PARAM[selected] = Math.max(PARAM_MIN[selected], Math.min(PARAM_MAX[selected], Math.round(v * 100.0) / 100.0));
                        RunLog.event("NUMBER " + paramText(selected) + " | " + allParams());
                        if (selected == P_OFFSET) {
                            residualSum = 0.0;
                            residualCount = 0;
                        }
                        if (selected == P_SPEED) readySeen = false;
                    }
                }
            }

            // the flywheel and the intake
            if (lbEdge) {
                spinning = !spinning;
                readySeen = false;
                RunLog.event("FLYWHEEL " + (spinning ? "ON" : "off") + String.format(Locale.US, " (%.0f ticks/s, %s at the servo)", speedNow(), position.target()));
            }
            double speedWanted = speedNow();
            if (spinning && Math.abs(speedWanted - lastSpeedWanted) > 0.5) {
                RunLog.event(String.format(Locale.US, "FLYWHEEL TARGET %.0f -> %.0f ticks/s (servo at %s), now %.0f", lastSpeedWanted, speedWanted, position.target(), fly.getFilteredVelocity()));
                speedChangeClock.reset();
                speedChangeOpen = true;
            }
            lastSpeedWanted = spinning ? speedWanted : 0.0;
            fly.setTargetVelocity(spinning ? speedWanted : 0.0);
            if (speedChangeOpen && spinning && fly.isInLaunchBand()) {
                speedChangeOpen = false;
                RunLog.event(String.format(Locale.US, "FLYWHEEL in its band at %.0f ticks/s %.2f s after the target changed (filtered %.0f)", speedWanted, speedChangeClock.seconds(), fly.getFilteredVelocity()));
            }
            if (spinning && fly.isInLaunchBand()) readySeen = true;
            boolean trigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (trigger && !prevTrigger) intakeOn = !intakeOn;
            prevTrigger = trigger;
            if (intake != null) intake.setMode(gamepad1.left_trigger > TRIGGER_THRESHOLD ? Intake.Mode.OUT : intakeOn ? Intake.Mode.IN : Intake.Mode.OFF);
            if (feedWheel != null) feedWheel.drive(intake != null && intake.getMode() == Intake.Mode.IN, intake != null && intake.getMode() == Intake.Mode.OUT, false, true);

            // the load
            if (idle && !started) {
                if (xEdge || bEdge) {
                    if (order.size() >= MAX_ELEMENTS) RunLog.event("LOAD is full (" + MAX_ELEMENTS + "): Y clears it");
                    else order.add(xEdge ? FlywheelPosition.Element.POLLEN : FlywheelPosition.Element.NECTAR);
                }
            } else if (xEdge || bEdge) {
                RunLog.event("LOAD not changed: it has started (Y clears it" + (idle ? ")" : ", once the arm rests)"));
            }
            if (yEdge) {
                if (!idle) {
                    RunLog.event("Y ignored: the arm is busy (" + phase + ")");
                } else {
                    boolean away = Math.abs(pusher.getAnglePastHoldDeg()) > Pusher.HOLD_TOLERANCE_DEG;
                    RunLog.event(String.format(Locale.US, "LOAD cleared (%s, %d of %d marked gone); the arm is %.1f deg past a HOLD%s", orderText().isEmpty() ? "empty" : orderText(), Math.min(front, order.size()), order.size(),
                            pusher.getAnglePastHoldDeg(), away ? ": servo to NECTAR, the arm goes to the NEAREST HOLD (forward or back)" : ""));
                    order.clear();
                    front = 0;
                    started = false;
                    ranLoad = false;
                    stepPending = false;
                    servoMovedAtRest = false;
                    lastLoDeg = lastHiDeg = prevExitLoDeg = prevExitHiDeg = Double.NaN;
                    if (away) {
                        position.set(FlywheelPosition.Element.NECTAR);
                        // (2026-12-05, user) was pusher.hold(): forward only, and its RETURN overshot (+12.1 deg past the HOLD in the 16:28 run), which STEP refuses, and the only way on was a whole turn forward or turning the
                        // arm by hand (which skips the belt). Now the position control goes to the nearest HOLD whichever side it is on.
                        pusher.startPositionMove(pusher.getNearestHoldTicks());
                        phase = Phase.GO_HOLD;
                        RunLog.event(String.format(Locale.US, "GO TO HOLD: the arm goes from %.1f deg past a HOLD to the nearest HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getAnglePastHoldDeg() > 0 ? "back" : "forward"));
                    }
                }
            }

            // the marks (D-pad without Back)
            if (!back) {
                if (upEdge) {
                    upClock.reset();
                    if (phase == Phase.IDLE || phase == Phase.MEASURING) {
                        position.toggle();
                        if (phase == Phase.IDLE) servoMovedAtRest = true;
                        RunLog.event(String.format(Locale.US, "SERVO moved by hand to %s with the arm at %.1f deg past the load's HOLD, the front element %s", gapText(), turned(), frontName()));
                    } else {
                        RunLog.event("SERVO change ignored: the arm is moving (" + phase + ")");
                    }
                }
                if ((leftEdge || rightEdge) && upClock.seconds() < DIAGONAL_SEC) {
                    RunLog.event(String.format(Locale.US, "D-pad %s ignored: %.0f ms after an up press (a diagonal, not a mark)", leftEdge ? "left" : "right", upClock.seconds() * 1000.0));
                } else if (leftEdge || rightEdge) {
                    if (running || phase == Phase.BACKOFF) {
                        RunLog.event(String.format(Locale.US, "MARK during %s: the arm at %.1f deg past the load's HOLD", phase, turned()));
                    } else if (ranLoad) {
                        if (rightEdge) missed++;
                        RunLog.event(String.format(Locale.US, "VERDICT load %d %s: %s", loadNo, orderText(), leftEdge ? "EVERY element scored" : missed + " element(s) MISSED so far"));
                        runText += leftEdge ? " | ALL SCORED" : " | missed " + missed;
                    } else {
                        markExit(rightEdge);
                    }
                }
                if (downEdge) noteTouch("seen by the user");
            }

            // the stall guard: any time the flywheel has been up to speed and falls under half of it
            boolean low = spinning && readySeen && vel < STALL_FRACTION * speedNow();
            if (low && !wasLow) lowClock.reset();
            wasLow = low;
            if (!low) stallHandled = false;
            if (low && !stallHandled && lowClock.seconds() >= STALL_SEC) {
                stallHandled = true;
                noteTouch("the FLYWHEEL STALLED");
                pusher.cancelMove();
                stepPending = false;
                if (running) {
                    runSeconds = Double.NaN;
                    endRun("STALLED in group " + (runGroup + 1));
                }
                if (started && p(P_BACKOFF) > 0.0) {
                    RunLog.event(String.format(Locale.US, "BACKOFF: the arm goes back %.0f deg from %.1f (the element should roll back down the ramp); the servo stays at %s", p(P_BACKOFF), turned(), position.target()));
                    pusher.startPositionMove(pusher.getUnwrappedTicks() - p(P_BACKOFF) * Pusher.TICKS_PER_REV / 360.0);
                    phase = Phase.BACKOFF;
                } else {
                    phase = Phase.IDLE;
                    idleClock.reset();
                }
            }
            if (low && stallHandled && spinning && lowClock.seconds() >= STALL_SEC + STALL_OFF_SEC) {
                spinning = false;
                readySeen = false;
                fly.setTargetVelocity(0.0);
                RunLog.event(String.format(Locale.US, "FLYWHEEL OFF: still at %.0f of %.0f ticks/s %.1f s after the stall. Clear the wheel (D-pad up opens the gap if it is at POLLEN), then LB", vel, speedNow(), STALL_OFF_SEC));
            }
            if (phase == Phase.GO_HOLD && !pusher.isPositionMoveActive()) {
                holdTicks = pusher.getNearestHoldTicks();
                RunLog.event(String.format(Locale.US, "GO TO HOLD done: the arm is %.1f deg past a HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                lastLoDeg = lastHiDeg = Double.NaN;
                phase = Phase.IDLE;
                idleClock.reset();
            }
            if (phase == Phase.BACKOFF && !pusher.isPositionMoveActive()) {
                RunLog.event(String.format(Locale.US, "BACKOFF done: the arm at %.1f deg past the load's HOLD, flywheel %.0f of %.0f ticks/s (%s)", turned(), fly.getVelocity(), speedNow(), pusher.getLastResult()));
                lastLoDeg = lastHiDeg = turned();
                phase = Phase.IDLE;
                idleClock.reset();
            }

            // STEP
            if (aEdge) {
                stepPending = true;
                pendingReverse = back;
                pendingClock.reset();
                aDownClock.reset();
            }
            boolean repeat = gamepad1.a && !back && aDownClock.seconds() > REPEAT_AFTER_SEC;
            if (phase == Phase.IDLE && (stepPending || repeat) && pusher.isStopped()) {
                boolean say = stepPending;
                boolean reverse = stepPending && pendingReverse;
                boolean go = false;
                if (order.isEmpty()) {
                    if (say) RunLog.event("STEP refused: type the load first (X pollen, B nectar)");
                    stepPending = false;
                } else if (ranLoad || front >= order.size()) {
                    if (say) RunLog.event("STEP refused: this load is finished; Y for a new one");
                    stepPending = false;
                } else if (!started && reverse) {
                    if (say) RunLog.event("STEP BACK refused: the load has not started (A first)");
                    stepPending = false;
                } else if (!started && !startLoad("STEP", say)) {
                    stepPending = false;
                } else if (!position.isSettled()) {
                    go = false;   // the servo is still travelling: the step waits
                } else {
                    double waited = Math.min(idleClock.seconds(), stepPending ? pendingClock.seconds() : idleClock.seconds());
                    go = reverse || fly.isInLaunchBand() || waited > BAND_TIMEOUT_SEC;
                }
                if (go) {
                    double now = turned();
                    double target = reverse ? now - p(P_STEP) : stepNo == 0 ? Math.max(now + p(P_STEP), predicted(0) - APPROACH_BEFORE_DEG) : now + p(P_STEP);
                    stepNo++;
                    stepFromDeg = now;
                    stepCmdDeg = target - now;
                    flyBefore = fly.getFilteredVelocity();
                    flyLowest = vel;
                    servoMovedAtRest = false;
                    stepPending = false;
                    pusher.startPositionMove(ticksAt(target));
                    phase = Phase.STEPPING;
                }
            }
            if (phase == Phase.STEPPING || phase == Phase.MEASURING) flyLowest = Math.min(flyLowest, vel);
            if (phase == Phase.STEPPING && !pusher.isPositionMoveActive()) {
                phase = Phase.MEASURING;
                phaseClock.reset();
            }
            if (phase == Phase.MEASURING && phaseClock.seconds() >= MEASURE_SEC) {
                double now = turned();
                RunLog.event(String.format(Locale.US, "STEP %d (load %d %s): arm %.1f to %.1f deg past the load's HOLD (commanded %+.1f, moved %+.1f; %s) | front element %s, predicted exit %s | servo at %s | flywheel before %.0f, lowest %.0f (DIP %.0f), now %.0f of %.0f | pusher %.2f A",
                        stepNo, loadNo, orderText(), stepFromDeg, now, stepCmdDeg, now - stepFromDeg, pusher.getLastResult(), frontName(), front < order.size() ? String.format(Locale.US, "%.1f", predicted(front)) : "-",
                        gapText(), flyBefore, flyLowest, flyBefore - flyLowest, vel, speedNow(), pusher.getCurrentAmps()));
                lastLoDeg = stepFromDeg;
                lastHiDeg = now;
                phase = Phase.IDLE;
                idleClock.reset();
            }

            // RUN
            if (rbEdge) {
                if (!idle || !pusher.isStopped()) {
                    RunLog.event("RUN refused: the arm is busy (" + phase + ")");
                } else if (order.isEmpty()) {
                    RunLog.event("RUN refused: type the load first (X pollen, B nectar)");
                } else if (started) {
                    RunLog.event("RUN refused: this load has already started; Y for a new one (a RUN starts from HOLD)");
                } else if (startLoad("RUN", true)) {
                    ranLoad = true;
                    runTypes.clear();
                    runLast.clear();
                    runStops.clear();
                    for (int k = 0; k < order.size(); k++) {
                        if (k == order.size() - 1 || order.get(k + 1) != order.get(k)) {
                            runTypes.add(order.get(k));
                            runLast.add(k);
                            runStops.add(predicted(k) + p(P_MARGIN));
                        }
                    }
                    StringBuilder plan = new StringBuilder();
                    for (int g = 0; g < runTypes.size(); g++) {
                        plan.append(String.format(Locale.US, "%s%s through element %d, stop %.0f", g > 0 ? "; " : "", runTypes.get(g), runLast.get(g) + 1, runStops.get(g)));
                    }
                    RunLog.event(String.format(Locale.US, "RUN plan, load %d %s: %s (deg past the load's HOLD; each stop = the predicted exit + MARGIN %.0f; REVERSE %.0f at a type change); then on to %.0f", loadNo, orderText(), plan, p(P_MARGIN), p(P_REVERSE), FINISH_DEG));
                    Pusher.PID_MAX_ACCEL_DEG_S2 = p(P_ACCEL);
                    Pusher.PID_MAX_SPEED_DEG_S = p(P_TOP);
                    runGroup = 0;
                    runSeconds = Double.NaN;
                    lastStopPassed = false;
                    startRunGroupWait();
                }
            }
            if (phase == Phase.RUN_WAIT) {
                if (position.isSettled() && !settledSeen) {
                    settledSeen = true;
                    settledClock.reset();
                }
                boolean servoReady = settledSeen && settledClock.seconds() >= p(P_SERVO_WAIT);
                boolean band = fly.isInLaunchBand();
                if (servoReady && (band || phaseClock.seconds() > BAND_TIMEOUT_SEC)) {
                    boolean last = runGroup == runTypes.size() - 1;
                    runWaitSec = phaseClock.seconds();
                    if (runGroup == 0) runClock.reset();
                    runMoveFromDeg = turned();
                    flyBefore = fly.getFilteredVelocity();
                    flyLowest = vel;
                    moveClock.reset();
                    RunLog.event(String.format(Locale.US, "RUN group %d of %d (%s): waited %.2f s (servo %s, flywheel %.0f of %.0f%s), the arm goes from %.1f to %.0f", runGroup + 1, runTypes.size(), runTypes.get(runGroup), runWaitSec,
                            position.target(), vel, speedNow(), band ? "" : ", NOT in its band", runMoveFromDeg, last ? FINISH_DEG : runStops.get(runGroup)));
                    pusher.startPositionMove(ticksAt(last ? FINISH_DEG : runStops.get(runGroup)));
                    phase = Phase.RUN_MOVE;
                }
            }
            if (phase == Phase.RUN_MOVE) {
                flyLowest = Math.min(flyLowest, vel);
                boolean last = runGroup == runTypes.size() - 1;
                if (last && !lastStopPassed && turned() >= runStops.get(runGroup)) {
                    lastStopPassed = true;
                    runSeconds = runClock.seconds();
                    RunLog.event(String.format(Locale.US, "RUN: the arm passed the last element's stop (%.0f deg) %.2f s after the first move", runStops.get(runGroup), runSeconds));
                }
                if (!pusher.isPositionMoveActive()) {
                    RunLog.event(String.format(Locale.US, "RUN group %d (%s) moved %.1f to %.1f deg in %.2f s (%s) | flywheel before %.0f, lowest %.0f (DIP %.0f), now %.0f of %.0f", runGroup + 1, runTypes.get(runGroup), runMoveFromDeg, turned(),
                            moveClock.seconds(), pusher.getLastResult(), flyBefore, flyLowest, flyBefore - flyLowest, vel, speedNow()));
                    if (last) {
                        endRun("done");
                    } else if (p(P_REVERSE) > 0.0) {
                        pusher.startPositionMove(pusher.getUnwrappedTicks() - p(P_REVERSE) * Pusher.TICKS_PER_REV / 360.0);
                        phase = Phase.RUN_REVERSE;
                    } else {
                        runGroup++;
                        startRunGroupWait();
                    }
                }
            } else if (phase == Phase.RUN_REVERSE && !pusher.isPositionMoveActive()) {
                RunLog.event(String.format(Locale.US, "RUN reverse done: the arm at %.1f deg (%s)", turned(), pusher.getLastResult()));
                runGroup++;
                startRunGroupWait();
            }

            logTurned = turned();
            logPast = pusher.getAnglePastHoldDeg();
            logState = String.valueOf(pusher.getState());
            logPusherPower = pusher.getAppliedPower();
            logPusherAmps = pusher.getCurrentAmps();
            double profile = pusher.getPidProfileDeg();
            logProfileErr = Double.isNaN(profile) ? Double.NaN : profile - pusher.getUnwrappedTicks() * 360.0 / Pusher.TICKS_PER_REV;
            logVel = vel;
            logTarget = spinning ? speedNow() : 0.0;
            logFlyPower = fly.getLastPower();
            logFlyAmps = fly.getCurrentAmps();
            logPosition = position.target() == null ? "" : position.target().name();
            logSettled = position.isSettled();
            logOrder = orderText();
            RunLog.tick();

            telemetry.addData("LOAD (first out first)", order.isEmpty() ? "(empty: X pollen, B nectar)" : orderText() + (started ? "   front element " + frontName() : "   not started") + (ranLoad ? "   RUN" : ""));
            telemetry.addData("Servo", "%s%s", gapText(), position.isSettled() ? "" : " (moving)");
            if (!started && Math.abs(pusher.getAnglePastHoldDeg()) > Pusher.HOLD_TOLERANCE_DEG) telemetry.addData("Arm is off HOLD", "%.1f deg past the nearest HOLD: a step or RUN starts from here anyway; Y takes it to the HOLD (forward or back)", pusher.getAnglePastHoldDeg());
            telemetry.addData("Arm", "%.1f deg past the load's HOLD   %s   %s", turned(), phase, order.isEmpty() ? "" : "predicted exits " + predictedText());
            telemetry.addData("Flywheel", "%s %.0f of %.0f ticks/s   %s", spinning ? "ON" : "off", vel, speedNow(), fly.isInLaunchBand() ? "in the band" : "NOT in the band");
            telemetry.addData("Last mark", lastText);
            telemetry.addData("Exits vs prediction", residualCount == 0 ? "no real launch marked at the right gap yet" : String.format(Locale.US, "%+.1f deg on average over %d (add it to OFFSET)", residualSum / residualCount, residualCount));
            telemetry.addData("Window (last)", windowText);
            telemetry.addData("Window (smallest)", Double.isNaN(smallestWindowDeg) ? "-" : String.format(Locale.US, "at least %.0f deg: MARGIN about half of it", smallestWindowDeg));
            telemetry.addData("Last RUN", runText);
            telemetry.addData("Number (Back + D-pad)", "> %s: %s", paramText(selected), PARAM_HELP[selected]);
            telemetry.addData("All numbers", allParams());
            telemetry.addLine("X pollen, B nectar, Y clear + arm to the nearest HOLD | A step (hold repeats), Back + A step back, RB run | LB flywheel | D-pad left LEFT, right WEAK, down TOUCHING, up servo | RT intake, LT out");
            telemetry.update();
        }
        if (intake != null) {
            intake.setMode(Intake.Mode.OFF);
            intake.update();
        }
        if (feedWheel != null) feedWheel.stop();
        fly.setTargetVelocity(0.0);
        fly.update();
        pusher.cancelMove();
    }
}
