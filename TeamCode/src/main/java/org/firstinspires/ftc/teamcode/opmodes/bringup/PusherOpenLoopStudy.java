package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * PUSHER OPEN LOOP STUDY (2026-12-05, the user's idea; ran five times on 2026-12-05, 22:16 to 22:44 hub clock): how far does the pusher arm turn when it is given a plain power for a whole number of fixed-length loops?
 * Everything runs by itself once Start is pressed; nothing needs a button.
 *
 * The loop is PACED to LOOP_MS (50 ms): each tick reads the arm, writes one power, and waits for the next tick, so every power lasts one exact window (the real period of each tick is logged, dt_ms).
 * The arm is driven open loop (Pusher.jog: no PID, no hold servo) and the log has one row per tick: trial, phase, tick number, the power written, the arm angle read at the start of the tick, its speed, the current, dt_ms.
 *
 * Trials (each starts from a measured rest angle; between trials the arm goes back with the plain position move and rests):
 *   1. SINGLE  forward pulses from rest: every power in POWERS for every length in LOOPS, REPEATS times (repeats are spread apart in time to show drift).
 *   2. REVERSE reverse pulses from REVERSE_START_DEG (the backoff and the return to HOLD use reverse).
 *   3. STACK   chains of pulses with no gap, STACKS (for example 0.40:3,0.40:3 = three loops at 0.40 then three more): the check that windows ADD (does a stack move the sum of its parts?), a gap, and a reverse BRAKE pulse after a drive.
 * After each pulse the power is 0 (the motor's zero-power behavior is BRAKE) until the arm has stopped, so the coast is measured. A pulse is cut short when the arm reaches MAX_DEG (or MIN_DEG going back).
 * Per trial, a TRIAL line: start, angle at the end of the pulse, angle at rest, the coast, the peak speed, the mean current, the volts. At the end a TABLE of the rest angle and the peak speed per power and length.
 * The peak speed column is there for a speed limit: pick the powers whose peak stays under it.
 *
 * Before Start: the track EMPTY (no pollen or nectar anywhere), the arm anywhere it can turn about 330 deg forward without hitting anything (HOLD is best: angles are measured from where it is at init), the flywheel and intake are not touched.
 * The coast is with zero power (brake); a salvo ends with the hold servo, which brakes harder, so the real stopping distance can be shorter. The battery voltage is in the log (volt column): power times the voltage matters.
 * The log is a BRINGUP log, about 20 rows a second. Duration with the defaults: about 3 minutes (the screen shows the time left).
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Pusher Open Loop Study", group = "Bring-up")
public class PusherOpenLoopStudy extends LinearOpMode {

    /** The tick period, ms: every power lasts one window of this length. */
    public static double LOOP_MS = 50.0;
    public static String POWERS = "0.10,0.15,0.20,0.30,0.40,0.50,0.60,0.80,1.00";
    public static String LOOPS = "1,2,3,4,6,8,12";
    public static int REPEATS = 2;
    public static boolean RUN_SINGLE = true, RUN_REVERSE = true, RUN_STACKS = true;
    public static String REVERSE_POWERS = "0.10,0.20,0.30,0.50,0.80,1.00";
    public static String REVERSE_LOOPS = "1,2,4,8";
    public static double REVERSE_START_DEG = 200.0;
    /** Chains of pulses: blocks power:loops separated by commas, chains by semicolons. A power of 0 is a gap, a negative power brakes. */
    public static String STACKS = "0.40:3,0.40:3;0.60:2,0.00:2,0.60:2;0.50:4,-0.30:2;0.30:2,0.60:2;0.60:2,0.30:4;0.30:4,0.50:4,-0.30:2;1.00:2,-0.50:2;1.00:3,-1.00:2;1.00:1,0.00:3,1.00:1";
    /** A forward pulse is cut when the arm is (or by its speed will be, at the next tick) this far from HOLD, a reverse one at MIN_DEG. Full power: the coast after the cut can carry the arm tens of degrees further. */
    public static double MAX_DEG = 330.0, MIN_DEG = 15.0;
    /** The tick count of the rest after a pulse: at least, at most, and it ends when the speed has been under REST_SPEED_DPS for REST_QUIET_TICKS ticks. */
    public static int REST_MIN_TICKS = 4, REST_MAX_TICKS = 30, REST_QUIET_TICKS = 2;
    public static double REST_SPEED_DPS = 10.0;
    public static int LEAD_TICKS = 2, LEAD_EXTRA_TICKS = 6;
    /** Getting back to the start angle between trials. */
    public static double RETURN_TIMEOUT_SEC = 5.0, RETURN_SETTLE_SEC = 0.2, RETURN_TOL_DEG = 3.0;
    /**
     * FAST RETURNS (2026-12-05): the move that takes the arm back to the start angle between trials only has to put it there, so it runs a quick profile (the plain one is 400 deg/s, 400 deg/s2), arrived within
     * RETURN_ARRIVE_DEG and slower than RETURN_DONE_DPS. The start angle of every trial is MEASURED after it (the rows have it), so a return that is a degree or two off costs nothing.
     */
    public static double RETURN_SPEED_DPS = 700.0, RETURN_ACCEL_DPS2 = 1800.0, RETURN_MAX_POWER = 0.8, RETURN_ARRIVE_DEG = 2.5, RETURN_DONE_DPS = 60.0;
    /**
     * CHAINED TRIALS (2026-12-05): the forward pulses, the stacks and the reverse pulses do not need an exact start angle (it is measured), so they run from wherever the arm is: a forward trial from FWD_FREE_MIN..MAX,
     * a reverse one from REV_FREE_MIN..MAX, and the arm is only taken back (to 0, or to REVERSE_START_DEG) when it is in neither window. The forward pulses push it up, the reverse ones bring it down. The start-angle grid
     * and the sweeps always start from their exact angle. CHAIN_TRIALS false returns before every trial. Friction depends on the angle, so the start angles of these trials now vary: use the logged start.
     */
    public static boolean CHAIN_TRIALS = true;
    public static double FWD_FREE_MIN = -5.0, FWD_FREE_MAX = 120.0, REV_FREE_MIN = 150.0, REV_FREE_MAX = 320.0;

    /**
     * WHERE THE ARM RUNS (2026-12-05, the user: there is friction going through the ramp and by the feed wheel, so measurements are repeated through, by and past them): the zone pass repeats short pulses from START ANGLES
     * spread over the travel (ZONE_STARTS), so a pulse starts before, inside and after each friction zone, and the sweeps run the arm at a constant low power across the whole travel (SWEEP_POWERS), forward and back, so
     * its speed against angle shows WHERE it slows (a SWEEP PROFILE line per sweep: the mean speed in each 30 deg bin). Both are run with the feed wheel OFF and ON (FEED_WHEEL_MODE; the wheel runs at FeedWheel.POWER toward
     * the hold, as in a match). The zone angles are not known in advance (NOT RECORDED): the profile finds them. The label of a trial ends _W0 (wheel off) or _W1 (on); the base trials above all run with it OFF.
     */
    public static boolean RUN_SWEEPS = false, RUN_ZONES = false;   // both measured 2026-12-05 22:32: the ramp and the feed wheel show no friction effect unloaded, so off by default
    public static String FEED_WHEEL_MODE = "BOTH";   // OFF, ON or BOTH for the sweeps and the zone pass (ON needs the wheel configured)
    public static String SWEEP_POWERS = "0.12,0.20,0.30";
    public static double SWEEP_END_DEG = 330.0;
    public static int SWEEP_MAX_TICKS = 240, SWEEP_BLOCKED_TICKS = 6;
    public static double SWEEP_BIN_DEG = 30.0;
    public static String ZONE_POWERS = "0.20,0.30,0.50,1.00";
    public static String ZONE_LOOPS = "2,4";
    public static String ZONE_STARTS = "0,45,90,135,180,225,270";

    private static final String COLUMNS = "trial,label,phase,k,u,deg,vel_dps,amps,dt_ms,wheel";

    private static final class Trial {
        final String label;
        final double startDeg;
        final List<double[]> blocks = new ArrayList<>();   // {power, loops}
        int freeDir = 0;            // +1 / -1: may start from wherever the arm is within the forward / reverse window (CHAIN_TRIALS); 0: exact start angle
        boolean wheel = false;      // the feed wheel runs during the trial
        double sweepPower = 0.0;    // nonzero: a constant-power sweep to SWEEP_END_DEG (or back to MIN_DEG) instead of pulses

        Trial(String label, double startDeg) {
            this.label = label;
            this.startDeg = startDeg;
        }
    }

    private static final class Result {
        String label, kind;
        boolean wheel;
        double power, loops, startDeg, endPulseDeg, restDeg, peakVelDps, meanAmps, volts;
        boolean truncated;
    }

    private Pusher pusher;
    private long periodNs, nextNs, lastTickNs;
    private int trialNo = 0, trialCount = 0;
    private String curLabel = "-", curPhase = "-";
    private int curK = 0;
    private double curU = 0.0, curDt = 0.0;
    private int lateTicks = 0, totalTicks = 0;
    private double dtSum = 0.0, dtMax = 0.0;
    private long runStartNs;
    private final List<Result> results = new ArrayList<>();
    private FeedWheel feedWheel;
    private boolean curWheel = false;

    private double degNow() {
        return pusher.getUnwrappedTicks() * 360.0 / Pusher.TICKS_PER_REV;
    }

    private double batteryVolts() {
        try {
            return hardwareMap.voltageSensor.iterator().next().getVoltage();   // one hub call per trial
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    private double velDps() {
        return pusher.getVelocityTicksPerSec() * 360.0 / Pusher.TICKS_PER_REV;
    }

    private static List<Double> parseList(String s) {
        List<Double> l = new ArrayList<>();
        for (String p : s.split(",")) {
            p = p.trim();
            if (!p.isEmpty()) l.add(Double.parseDouble(p));
        }
        return l;
    }

    private String row() {
        return String.format(Locale.US, "%d,%s,%s,%d,%.3f,%.2f,%.1f,%.2f,%.1f,%d", trialNo, curLabel, curPhase, curK, curU, degNow(), velDps(), pusher.getCurrentAmps(), curDt, curWheel ? 1 : 0);
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Pusher Open Loop Study", hardwareMap);
        try {
            study();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (feedWheel != null) feedWheel.stop();
            if (pusher != null) {
                pusher.jog(0.0);
                pusher.update();
            }
            RunLog.close();
        }
    }

    private void study() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pusher.CURRENT_DISPLAY_REFRESH_MS = 0.0;   // the Pusher refreshes its current only every 250 ms; the study logs it every 50 ms tick, so read it every update
        pusher = new Pusher(hardwareMap, Pusher.Reference.ASSUME_AT_HOLD);
        pusher.setAutoCorrect(false);
        feedWheel = FeedWheel.tryCreate(hardwareMap);
        while (!isStarted() && !isStopRequested()) {
            pusher.update();
            telemetry.addLine("Pusher Open Loop Study. The track must be EMPTY and the arm free to turn about " + (int) MAX_DEG + " deg forward. Press Start: it runs by itself (about 3 minutes).");
            telemetry.addData("Arm angle from its start (deg)", String.format(Locale.US, "%.1f", degNow()));
            telemetry.update();
        }
        if (isStopRequested()) return;
        if (!pusher.isCalibrated()) {
            RunLog.event("STOP: Pusher.TICKS_PER_REV is not set");
            return;
        }
        RunLog.started();
        RunLog.setSampler(COLUMNS, 50, this::row);
        RunLog.setBurst(true);   // one row on every tick
        periodNs = (long) (LOOP_MS * 1e6);

        List<Trial> trials = buildTrials();
        trialCount = trials.size();
        RunLog.event(String.format(Locale.US, "SETUP feed wheel %s, mode %s, sweeps %s (powers %s), zone pass %s (starts %s, powers %s, loops %s)", feedWheel == null ? "NOT configured" : "configured (power " + FeedWheel.POWER + ")", FEED_WHEEL_MODE,
                RUN_SWEEPS ? "yes" : "no", SWEEP_POWERS, RUN_ZONES ? "yes" : "no", ZONE_STARTS, ZONE_POWERS, ZONE_LOOPS));
        RunLog.event(String.format(Locale.US, "SETUP loop %.0f ms, %d trials, powers %s, loops %s, repeats %d, reverse %s, stacks %s, forward limit %.0f deg, TICKS_PER_REV %.1f",
                LOOP_MS, trialCount, POWERS, LOOPS, REPEATS, RUN_REVERSE ? "yes" : "no", RUN_STACKS ? "yes" : "no", MAX_DEG, Pusher.TICKS_PER_REV));
        runStartNs = System.nanoTime();
        nextNs = runStartNs;
        lastTickNs = 0L;

        List<Trial> fwdQ = new ArrayList<>(), revQ = new ArrayList<>(), fixed = new ArrayList<>();
        for (Trial t : trials) {
            if (CHAIN_TRIALS && t.freeDir > 0) fwdQ.add(t);
            else if (CHAIN_TRIALS && t.freeDir < 0) revQ.add(t);
            else fixed.add(t);
        }
        while (opModeIsActive() && (!fwdQ.isEmpty() || !revQ.isEmpty())) {
            double a = degNow();
            Trial next = null;
            boolean needReturn = false;
            if (!revQ.isEmpty() && a >= REV_FREE_MIN && a <= REV_FREE_MAX) next = revQ.remove(0);
            else if (!fwdQ.isEmpty() && a >= FWD_FREE_MIN && a <= FWD_FREE_MAX) next = fwdQ.remove(0);
            else {
                next = !fwdQ.isEmpty() ? fwdQ.remove(0) : revQ.remove(0);
                needReturn = true;
            }
            trialNo++;
            runTrial(next, needReturn);
        }
        for (Trial t : fixed) {
            if (!opModeIsActive()) break;
            trialNo++;
            runTrial(t, true);
        }
        if (opModeIsActive()) {
            gotoAngle("HOME", 0.0);
            logTable();
            logZoneTable();
            RunLog.event(String.format(Locale.US, "PACING: %d ticks, mean period %.1f ms (asked %.0f), longest %.1f ms, %d ticks more than one period late", totalTicks, totalTicks == 0 ? 0.0 : dtSum / totalTicks, LOOP_MS, dtMax, lateTicks));
            while (opModeIsActive()) {
                telemetry.addLine("DONE: the study finished. Stop the opmode and pull the log (the TABLE line is at its end).");
                telemetry.update();
                sleep(200);
            }
        }
    }

    private List<Trial> buildTrials() {
        List<Trial> l = new ArrayList<>();
        List<Double> powers = parseList(POWERS), loops = parseList(LOOPS);
        if (RUN_SINGLE) {
            for (int r = 1; r <= REPEATS; r++) {
                for (double n : loops) {
                    for (double p : powers) {
                        Trial t = new Trial(String.format(Locale.US, "F_p%.2f_n%d_r%d", p, (int) n, r), 0.0);
                        t.freeDir = 1;
                        t.blocks.add(new double[]{p, n});
                        l.add(t);
                    }
                }
            }
        }
        if (RUN_REVERSE) {
            List<Double> rp = parseList(REVERSE_POWERS), rl = parseList(REVERSE_LOOPS);
            for (int r = 1; r <= Math.max(1, REPEATS - 1); r++) {
                for (double n : rl) {
                    for (double p : rp) {
                        Trial t = new Trial(String.format(Locale.US, "R_p%.2f_n%d_r%d", p, (int) n, r), REVERSE_START_DEG);
                        t.freeDir = -1;
                        t.blocks.add(new double[]{-p, n});
                        l.add(t);
                    }
                }
            }
        }
        if (RUN_STACKS) {
            for (int r = 1; r <= REPEATS; r++) {
                int idx = 0;
                for (String chain : STACKS.split(";")) {
                    chain = chain.trim();
                    if (chain.isEmpty()) continue;
                    idx++;
                    Trial t = new Trial(String.format(Locale.US, "S%d_r%d", idx, r), 0.0);
                    t.freeDir = 1;
                    for (String b : chain.split(",")) {
                        String[] pn = b.trim().split(":");
                        t.blocks.add(new double[]{Double.parseDouble(pn[0]), Double.parseDouble(pn[1])});
                    }
                    l.add(t);
                }
            }
        }
        List<Boolean> wheels = new ArrayList<>();
        String mode = FEED_WHEEL_MODE.trim().toUpperCase(Locale.US);
        if (!mode.equals("ON")) wheels.add(false);
        if (!mode.equals("OFF")) {
            if (feedWheel != null) wheels.add(true);
            else RunLog.event("NOTE the feed wheel is not configured: the ON passes are skipped");
        }
        for (boolean w : wheels) {
            if (RUN_SWEEPS) {
                for (double p : parseList(SWEEP_POWERS)) {
                    Trial f = new Trial(String.format(Locale.US, "W_p%.2f_fwd_W%d", p, w ? 1 : 0), 0.0);
                    f.sweepPower = p;
                    f.wheel = w;
                    l.add(f);
                    Trial b = new Trial(String.format(Locale.US, "W_p%.2f_rev_W%d", p, w ? 1 : 0), SWEEP_END_DEG);
                    b.sweepPower = -p;
                    b.wheel = w;
                    l.add(b);
                }
            }
            if (RUN_ZONES) {
                for (double sd : parseList(ZONE_STARTS)) {
                    for (double n : parseList(ZONE_LOOPS)) {
                        for (double p : parseList(ZONE_POWERS)) {
                            Trial t = new Trial(String.format(Locale.US, "Z_p%.2f_n%d_s%03d_W%d", p, (int) n, (int) sd, w ? 1 : 0), sd);
                            t.blocks.add(new double[]{p, n});
                            t.wheel = w;
                            l.add(t);
                        }
                    }
                }
            }
        }
        return l;
    }

    private void setWheel(boolean on) {
        curWheel = on;
        if (feedWheel == null) return;
        if (on) feedWheel.runSigned(FeedWheel.POWER);
        else feedWheel.stop();
    }

    /** One tick: read the arm, write the power (when jogging), log a row, wait for the next window. */
    private void tick(String phase, int k, double u, boolean jog) {
        long now = System.nanoTime();
        curDt = lastTickNs == 0L ? 0.0 : (now - lastTickNs) / 1e6;
        lastTickNs = now;
        if (lastTickNs != 0L && curDt > 0.0) {
            totalTicks++;
            dtSum += curDt;
            if (curDt > dtMax) dtMax = curDt;
            if (curDt > LOOP_MS * 1.5) lateTicks++;
        }
        if (jog) pusher.jog(u);
        pusher.update();
        curPhase = phase;
        curK = k;
        curU = jog ? u : pusher.getAppliedPower();
        RunLog.tick();
        nextNs += periodNs;
        long wait = nextNs - System.nanoTime();
        if (wait < -periodNs) nextNs = System.nanoTime();   // far behind (a long stall): do not try to catch up
        else if (wait > 3_000_000L) sleep((wait - 2_000_000L) / 1_000_000L);
        while (System.nanoTime() < nextNs) {
            // the last 2 ms are spent waiting, so the tick starts on time
        }
    }

    /** The plain position move to an angle from HOLD, then a rest; no pulse is run until it is there. */
    private void gotoAngle(String label, double deg) {
        curLabel = label;
        pusher.startPositionMove(deg * Pusher.TICKS_PER_REV / 360.0, RETURN_SPEED_DPS, RETURN_ACCEL_DPS2, RETURN_MAX_POWER, RETURN_ARRIVE_DEG, RETURN_DONE_DPS);
        long t0 = System.nanoTime();
        int k = 0;
        while (opModeIsActive() && (System.nanoTime() - t0) / 1e9 < RETURN_TIMEOUT_SEC) {
            tick("RETURN", k++, 0.0, false);
            if (!pusher.isPositionMoveActive()) break;
        }
        int settle = (int) Math.ceil(RETURN_SETTLE_SEC * 1000.0 / LOOP_MS);
        for (int i = 0; i < settle && opModeIsActive(); i++) tick("SETTLE", i, 0.0, false);
        if (Math.abs(degNow() - deg) > RETURN_TOL_DEG) {
            RunLog.event(String.format(Locale.US, "WARNING %s: the arm is at %.1f deg, %.1f from the wanted %.0f (the trial starts from where it is)", label, degNow(), degNow() - deg, deg));
        }
    }

    private void runTrial(Trial t, boolean returnFirst) {
        curLabel = t.label;
        setWheel(t.wheel);
        if (returnFirst) gotoAngle(t.label, t.freeDir > 0 && CHAIN_TRIALS ? 0.0 : t.freeDir < 0 && CHAIN_TRIALS ? REVERSE_START_DEG : t.startDeg);
        pusher.jog(0.0);
        for (int i = 0; i < LEAD_TICKS && opModeIsActive(); i++) tick("LEAD", i, 0.0, true);
        for (int i = 0; i < LEAD_EXTRA_TICKS && opModeIsActive() && Math.abs(velDps()) > REST_SPEED_DPS; i++) tick("LEAD", LEAD_TICKS + i, 0.0, true);   // the pulse starts from rest
        double start = degNow();
        double peak = 0.0, ampSum = 0.0;
        int ampN = 0, k = 0;
        boolean truncated = false;
        List<double[]> sweepSamples = new ArrayList<>();
        if (t.sweepPower != 0.0) {
            boolean fwd = t.sweepPower > 0.0;
            int blockedTicks = 0;
            for (; k < SWEEP_MAX_TICKS; k++) {
                if (!opModeIsActive()) return;
                double deg = degNow();
                if (fwd ? deg >= SWEEP_END_DEG : deg <= MIN_DEG) break;
                tick("PULSE", k, t.sweepPower, true);
                sweepSamples.add(new double[]{degNow(), velDps()});   // the angle and speed read at the start of this tick
                peak = Math.max(peak, Math.abs(velDps()));
                ampSum += pusher.getCurrentAmps();
                ampN++;
                blockedTicks = k >= 10 && Math.abs(velDps()) < 5.0 ? blockedTicks + 1 : 0;
                if (blockedTicks >= SWEEP_BLOCKED_TICKS) {
                    truncated = true;
                    RunLog.event(String.format(Locale.US, "WARNING %s: the arm is BLOCKED at %.1f deg (speed under 5 deg/s for %d ticks at power %.2f)", t.label, degNow(), SWEEP_BLOCKED_TICKS, t.sweepPower));
                    break;
                }
            }
        }
        outer:
        for (double[] b : t.blocks) {
            int n = (int) b[1];
            for (int i = 0; i < n; i++) {
                if (!opModeIsActive()) return;
                double deg = degNow();
                double ahead = velDps() * LOOP_MS / 1000.0;   // where the arm will be at the next tick: at full power it moves tens of degrees in one window
                if ((b[0] > 0.0 && deg + Math.max(0.0, ahead) >= MAX_DEG) || (b[0] < 0.0 && deg + Math.min(0.0, ahead) <= MIN_DEG)) {
                    truncated = true;
                    break outer;
                }
                tick("PULSE", k++, b[0], true);
                peak = Math.max(peak, Math.abs(velDps()));
                ampSum += pusher.getCurrentAmps();
                ampN++;
            }
        }
        double endPulse = Double.NaN;
        int quiet = 0;
        for (int i = 0; i < REST_MAX_TICKS && opModeIsActive(); i++) {
            tick("REST", i, 0.0, true);
            if (i == 0) endPulse = degNow();
            peak = Math.max(peak, Math.abs(velDps()));
            quiet = Math.abs(velDps()) < REST_SPEED_DPS ? quiet + 1 : 0;
            if (i + 1 >= REST_MIN_TICKS && quiet >= REST_QUIET_TICKS) break;
        }
        if (t.sweepPower != 0.0) logSweepProfile(t, sweepSamples);
        Result r = new Result();
        r.wheel = t.wheel;
        r.label = t.label;
        r.kind = t.label.substring(0, 1);
        r.startDeg = start;
        r.endPulseDeg = endPulse;
        r.restDeg = degNow();
        r.peakVelDps = peak;
        r.meanAmps = ampN == 0 ? 0.0 : ampSum / ampN;
        r.truncated = truncated;
        r.volts = batteryVolts();
        if (t.blocks.size() == 1) {
            r.power = t.blocks.get(0)[0];
            r.loops = t.blocks.get(0)[1];
        } else if (t.sweepPower != 0.0) {
            r.power = t.sweepPower;
            r.loops = Double.NaN;
        } else {
            r.power = Double.NaN;
            r.loops = Double.NaN;
        }
        results.add(r);
        double elapsed = (System.nanoTime() - runStartNs) / 1e9;
        double eta = elapsed / trialNo * (trialCount - trialNo);
        RunLog.event(String.format(Locale.US, "TRIAL %d of %d %s: start %.1f deg, end of pulse %.1f (moved %.1f), at rest %.1f (coast %.1f, total %.1f), peak speed %.0f deg/s, mean current %.2f A, %.2f V%s",
                trialNo, trialCount, t.label, start, endPulse, endPulse - start, r.restDeg, r.restDeg - endPulse, r.restDeg - start, peak, r.meanAmps, r.volts,
                truncated ? ", CUT at the angle limit" : ""));
        telemetry.addData("Trial", trialNo + " of " + trialCount + "  " + t.label);
        telemetry.addData("Moved at rest (deg)", String.format(Locale.US, "%.1f (coast %.1f), peak %.0f deg/s", r.restDeg - start, r.restDeg - endPulse, peak));
        telemetry.addData("Time left", String.format(Locale.US, "about %.0f s", eta));
        telemetry.update();
    }

    /** The mean speed of a sweep in each SWEEP_BIN_DEG bin of arm angle: where the arm slows is where the friction is. */
    private void logSweepProfile(Trial t, List<double[]> samples) {
        double lo = Math.min(t.startDeg, SWEEP_END_DEG), hi = Math.max(t.startDeg, SWEEP_END_DEG);
        int bins = (int) Math.ceil((hi - lo) / SWEEP_BIN_DEG);
        double[] sum = new double[bins];
        int[] cnt = new int[bins];
        for (double[] sm : samples) {
            int b = (int) Math.floor((sm[0] - lo) / SWEEP_BIN_DEG);
            if (b < 0 || b >= bins) continue;
            sum[b] += Math.abs(sm[1]);
            cnt[b]++;
        }
        StringBuilder sb = new StringBuilder(String.format(Locale.US, "SWEEP PROFILE %s (power %.2f, feed wheel %s), mean speed deg/s by arm angle:", t.label, t.sweepPower, t.wheel ? "ON" : "OFF"));
        for (int b = 0; b < bins; b++) sb.append(String.format(Locale.US, " %.0f-%.0f:%s", lo + b * SWEEP_BIN_DEG, lo + (b + 1) * SWEEP_BIN_DEG, cnt[b] == 0 ? "-" : String.format(Locale.US, "%.0f", sum[b] / cnt[b])));
        RunLog.event(sb.toString());
    }

    /** The zone pass: the angle moved per start angle (columns), with the feed wheel off and on (rows), for each power and length. */
    private void logZoneTable() {
        if (!RUN_ZONES) return;
        List<Double> starts = parseList(ZONE_STARTS);
        for (double n : parseList(ZONE_LOOPS)) {
            for (double p : parseList(ZONE_POWERS)) {
                for (int w = 0; w <= 1; w++) {
                    StringBuilder row = new StringBuilder(String.format(Locale.US, "ZONE TABLE power %.2f, %d loops, wheel %s, moved deg at rest by start angle:", p, (int) n, w == 1 ? "ON " : "OFF"));
                    boolean any = false;
                    for (double sd : starts) {
                        double sum = 0.0;
                        int c = 0;
                        for (Result r : results) {
                            if (!r.kind.equals("Z") || (r.wheel ? 1 : 0) != w || Math.abs(r.power - p) > 1e-6 || Math.abs(r.loops - n) > 1e-6 || Math.abs(Math.round(r.startDeg / 45.0) * 45.0 - sd) > 20.0) continue;
                            sum += r.restDeg - r.startDeg;
                            c++;
                        }
                        any |= c > 0;
                        row.append(String.format(Locale.US, " %.0f:%s", sd, c == 0 ? "-" : String.format(Locale.US, "%.0f", sum / c)));
                    }
                    if (any) RunLog.event(row.toString());
                }
            }
        }
    }

    /** The table of the single forward pulses: the mean angle at rest and the mean peak speed per power (rows) and length (columns). */
    private void logTable() {
        List<Double> powers = parseList(POWERS), loops = parseList(LOOPS);
        StringBuilder head = new StringBuilder("TABLE total deg at rest (peak deg/s) | loops:");
        for (double n : loops) head.append(String.format(Locale.US, " %6d", (int) n));
        RunLog.event(head.toString());
        for (double p : powers) {
            StringBuilder row = new StringBuilder(String.format(Locale.US, "TABLE power %.2f:      ", p));
            for (double n : loops) {
                double dSum = 0.0, vSum = 0.0;
                int c = 0;
                boolean cut = false;
                for (Result r : results) {
                    if (!r.kind.equals("F") || Math.abs(r.power - p) > 1e-6 || Math.abs(r.loops - n) > 1e-6) continue;
                    dSum += r.restDeg - r.startDeg;
                    vSum += r.peakVelDps;
                    c++;
                    cut |= r.truncated;
                }
                row.append(c == 0 ? "      -" : String.format(Locale.US, " %4.0f(%3.0f)%s", dSum / c, vSum / c, cut ? "*" : " "));
            }
            RunLog.event(row.toString());
        }
        RunLog.event("TABLE * = at least one of the pulses was cut at the angle limit MAX_DEG");
    }
}
