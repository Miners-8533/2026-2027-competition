package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * THE FEED WHEEL ASSESSMENT (2026-12-05, the user: "a feed wheel assessment auto routine ... control the wheel and see CS1 in various ways to get the data needed to reject it"). Started from the Intake Count
 * Study with the RIGHT TRIGGER (press it again to stop). It BLOCKS the study's loop while it runs (about a minute: the robot, the intake, the flywheel and the counter stand still), drives the wheel by itself, and reads CS1 straight
 * from the sensor as fast as the bus allows (a read of colour and distance, about 100 per second), where the counter reads it about six times a second. Nothing here acts on the robot's behaviour; it only
 * records what CS1 sees, to find a rule that tells the wheel from an element.
 *
 * Phases (the track must be EMPTY; the intake is turned off for the routine):
 *  1. STILL: the wheel stopped for STILL_SEC (wherever it came to rest).
 *  2. PARKED: PARK_POSITIONS times, the wheel is pulsed for PULSE_SEC at PULSE_POWER, stopped, left to settle for PARK_SETTLE_SEC, and CS1 is read for PARK_SEC. A stopped wheel in CS1's view is what failed the Pit Check; this
 *     counts how many of the stopped positions read as an element.
 *  3. RUNNING: the wheel runs toward the hold at each power in RUN_POWERS for RUN_SEC (the paddle passing: how often, how long, how strong), then backwards at REVERSE_POWER for REVERSE_SEC.
 *  4. AFTER STOP: the wheel stopped again for AFTER_STOP_SEC (does it creep?).
 *  5. ELEMENT (ELEMENT_PHASE): the routine asks for ONE pollen to be held (or put) in CS1's view and waits for the B button (right trigger skips): the pollen with the wheel stopped for ELEMENT_STILL_SEC, then with
 *     the wheel running at the middle power for ELEMENT_RUN_SEC. REMOVE THE POLLEN BY HAND when the routine says so: it was not fed, so the study's truth does not know about it.
 *
 * What it logs (RunLog events, "WHEEL ASSESS ..."): a SETUP line; per phase a RESULT line (samples, rate, alpha / distance / colour shares, the element-like stretches by the counter's own presence rule against the EMPTY
 * REFERENCE, which is the median of the clearest 40 % of the stopped readings, and how long they last); a PARKED line (how many stopped positions read as an element); the SEPARATION lines (the wheel's element-like readings
 * against the pollen's, per quantity: overlap or not); and, when LOG_SAMPLES, every sample as "WHEEL ASSESS SAMPLE phase,ms,alpha,r,g,b,dist". Read the stretch lengths against CS1_FULL_DWELL_SEC (1.0 s) and
 * ElementCounter.DEBOUNCE_MS (150 ms): a wheel that is element-like for less than those never reaches the flag.
 */
@Config
public final class FeedWheelAssessment {

    public static String SENSOR_NAME = "CS1";
    public static double STILL_SEC = 3.0;
    public static int PARK_POSITIONS = 12;
    public static double PULSE_SEC = 0.15;
    public static double PULSE_POWER = 0.5;
    public static double PARK_SETTLE_SEC = 0.25;
    public static double PARK_SEC = 0.7;
    /** Wheel powers toward the hold for the running phases, comma separated. */
    public static String RUN_POWERS = "0.25,0.5,1.0";
    public static double RUN_SEC = 6.0;
    public static double REVERSE_POWER = 0.25;
    public static double REVERSE_SEC = 3.0;
    public static double AFTER_STOP_SEC = 3.0;
    public static boolean ELEMENT_PHASE = true;
    public static double ELEMENT_WAIT_SEC = 40.0;
    public static double ELEMENT_STILL_SEC = 3.0;
    public static double ELEMENT_RUN_SEC = 6.0;
    public static boolean LOG_SAMPLES = true;
    /** Element-like readings closer together than this are one stretch. */
    public static double MERGE_GAP_SEC = 0.05;
    public static double TRIGGER_THRESHOLD = 0.3;

    /** One phase's readings: rows of {ms, alpha, red share, green share, blue share, distance cm}. */
    private static final class Phase {
        final String name;
        final String kind;   // still, park, run, reverse, after, element-still, element-run
        final double wheel;
        final List<double[]> rows = new ArrayList<>();
        Phase(String name, String kind, double wheel) {
            this.name = name;
            this.kind = kind;
            this.wheel = wheel;
        }
    }

    private final LinearOpMode op;
    private final FeedWheel wheel;
    private final NormalizedColorSensor color;
    private final DistanceSensor dist;
    private final List<Phase> phases = new ArrayList<>();
    private boolean aborted = false, rtPrev = true;
    private long lastTelNs = 0L;

    private FeedWheelAssessment(LinearOpMode op, FeedWheel wheel, NormalizedColorSensor color, DistanceSensor dist) {
        this.op = op;
        this.wheel = wheel;
        this.color = color;
        this.dist = dist;
    }

    /** Runs the whole routine; true when it finished without being stopped. The caller turns the intake and the flywheel off first and the drive power to zero. */
    public static boolean run(LinearOpMode op, FeedWheel wheel, HardwareMap hardwareMap) {
        NormalizedColorSensor c = hardwareMap.tryGet(NormalizedColorSensor.class, SENSOR_NAME);
        DistanceSensor d = hardwareMap.tryGet(DistanceSensor.class, SENSOR_NAME);
        if (wheel == null || c == null || d == null) {
            RunLog.event("WHEEL ASSESS not started: needs the feed wheel and the colour and distance sensor '" + SENSOR_NAME + "'");
            return false;
        }
        FeedWheelAssessment a = new FeedWheelAssessment(op, wheel, c, d);
        try {
            return a.runAll();
        } finally {
            wheel.stop();
        }
    }

    private boolean runAll() {
        double[] powers = parsePowers(RUN_POWERS);
        RunLog.event(String.format(Locale.US, "WHEEL ASSESS SETUP: sensor %s; still %.1f s; %d parked positions (pulse %.2f s at %.2f, settle %.2f s, read %.2f s); running at %s for %.1f s each, backwards at %.2f for %.1f s; after stop %.1f s; element phase %s; FeedWheel.POWER %.2f, REVERSED %s, intake and flywheel off",
                SENSOR_NAME, STILL_SEC, PARK_POSITIONS, PULSE_SEC, PULSE_POWER, PARK_SETTLE_SEC, PARK_SEC, Arrays.toString(powers), RUN_SEC, REVERSE_POWER, REVERSE_SEC, AFTER_STOP_SEC, ELEMENT_PHASE, FeedWheel.POWER, FeedWheel.REVERSED));
        wheel.runSigned(0.0);   // the study had the wheel running with the intake (12:57 run: the still phase read with the wheel at -0.50)
        op.sleep((long) (PARK_SETTLE_SEC * 1000));
        status("STILL", "wheel stopped");
        Phase still = new Phase("still", "still", 0.0);
        if (!sample(still, STILL_SEC)) return finish(false);

        for (int k = 1; k <= PARK_POSITIONS && !aborted; k++) {
            status("PARKED " + k + " of " + PARK_POSITIONS, "pulse, stop, read");
            wheel.runSigned(PULSE_POWER);
            op.sleep((long) (PULSE_SEC * 1000));
            wheel.runSigned(0.0);
            op.sleep((long) (PARK_SETTLE_SEC * 1000));
            if (!op.opModeIsActive() || pollAbort()) return finish(false);
            Phase park = new Phase("park" + k, "park", 0.0);
            if (!sample(park, PARK_SEC)) return finish(false);
        }
        for (double p : powers) {
            if (aborted) break;
            status(String.format(Locale.US, "RUNNING at %.2f", p), "toward the hold");
            wheel.runSigned(p);
            if (!sample(new Phase(String.format(Locale.US, "run%.2f", p), "run", p), RUN_SEC)) return finish(false);
        }
        status(String.format(Locale.US, "REVERSE at %.2f", REVERSE_POWER), "away from the hold");
        wheel.runSigned(-REVERSE_POWER);
        if (!sample(new Phase("reverse", "reverse", -REVERSE_POWER), REVERSE_SEC)) return finish(false);
        wheel.runSigned(0.0);
        status("AFTER STOP", "wheel stopped again");
        if (!sample(new Phase("after", "after", 0.0), AFTER_STOP_SEC)) return finish(false);

        if (ELEMENT_PHASE && !aborted) {
            op.telemetry.addLine("WHEEL ASSESSMENT: put ONE pollen in CS1's view and press B (right trigger skips this part)");
            op.telemetry.update();
            RunLog.event("WHEEL ASSESS waiting for one pollen at CS1 (B to go on, right trigger to skip)");
            long t0 = System.nanoTime();
            boolean go = false;
            while (op.opModeIsActive() && !pollAbort() && (System.nanoTime() - t0) / 1e9 < ELEMENT_WAIT_SEC) {
                if (op.gamepad1.bWasPressed()) {
                    go = true;
                    break;
                }
                op.sleep(20);
            }
            if (go) {
                status("POLLEN, wheel stopped", "keep the pollen at CS1");
                if (!sample(new Phase("element-still", "element-still", 0.0), ELEMENT_STILL_SEC)) return finish(false);
                double mid = powers.length == 0 ? 0.5 : powers[powers.length / 2];
                status(String.format(Locale.US, "POLLEN, wheel running at %.2f", mid), "keep the pollen at CS1");
                wheel.runSigned(mid);
                if (!sample(new Phase("element-run", "element-run", mid), ELEMENT_RUN_SEC)) return finish(false);
                wheel.runSigned(0.0);
                op.telemetry.addLine("WHEEL ASSESSMENT: REMOVE THE POLLEN by hand now");
                op.telemetry.update();
                RunLog.event("WHEEL ASSESS: REMOVE THE POLLEN by hand (it was not fed; the study's truth does not know about it)");
            } else {
                RunLog.event("WHEEL ASSESS element phase skipped" + (aborted ? " (stopped)" : " (no B press)"));
            }
        }
        return finish(!aborted);
    }

    private boolean finish(boolean completed) {
        wheel.runSigned(0.0);
        analyze();
        RunLog.event("WHEEL ASSESS " + (completed ? "FINISHED" : "STOPPED EARLY") + ": " + phases.size() + " phases");
        op.telemetry.addLine("WHEEL ASSESSMENT " + (completed ? "finished" : "stopped early") + ": read the WHEEL ASSESS lines in the log");
        op.telemetry.update();
        return completed;
    }

    /** True when the right trigger has just been pressed again (the first press, which started the routine, is ignored until it is released). */
    private boolean pollAbort() {
        boolean rt = op.gamepad1.right_trigger > TRIGGER_THRESHOLD;
        if (rt && !rtPrev) aborted = true;
        rtPrev = rt;
        return aborted;
    }

    private void status(String phase, String what) {
        RunLog.event(String.format(Locale.US, "WHEEL ASSESS PHASE %s (wheel power now %.2f)", phase, wheel.power()));
        op.telemetry.addData("WHEEL ASSESSMENT", phase + " | " + what + " | right trigger stops it");
        op.telemetry.update();
    }

    /** Reads CS1 for `sec` seconds into the phase; false when stopped. */
    private boolean sample(Phase ph, double sec) {
        phases.add(ph);
        long t0 = System.nanoTime();
        while (op.opModeIsActive() && !pollAbort()) {
            long now = System.nanoTime();
            double t = (now - t0) / 1e9;
            if (t >= sec) return true;
            NormalizedRGBA c = color.getNormalizedColors();
            double d = dist.getDistance(DistanceUnit.CM);
            double sum = c.red + c.green + c.blue + 1e-9;
            ph.rows.add(new double[]{t * 1000.0, c.alpha, c.red / sum, c.green / sum, c.blue / sum, d});
            if ((now - lastTelNs) / 1e6 > 250.0) {
                lastTelNs = now;
                op.telemetry.addData("WHEEL ASSESSMENT", "%s: %.1f of %.1f s | alpha %.3f, %.1f cm, shares %.2f/%.2f/%.2f | right trigger stops it", ph.name, t, sec, c.alpha, d, c.red / sum, c.green / sum, c.blue / sum);
                op.telemetry.update();
            }
        }
        return false;
    }

    private static double[] parsePowers(String s) {
        List<Double> out = new ArrayList<>();
        for (String part : s.split(",")) {
            try {
                out.add(Double.parseDouble(part.trim()));
            } catch (NumberFormatException ignored) {
            }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a;
    }

    // ---------------- analysis ----------------

    /** What one phase looked like against the empty reference. */
    private static final class Stats {
        int n, episodes, past150, pastDwell;
        double seconds, hz, presentFrac, longestMs, meanMs, medianPeriodS;
        double alphaMed, alphaP95, alphaMax, distMed, distMin;
        final List<double[]> elementRows = new ArrayList<>();   // the rows read as an element
    }

    private void analyze() {
        // the empty reference: the clearest 40 % of every stopped reading, by alpha
        List<double[]> stopped = new ArrayList<>();
        for (Phase p : phases) if (p.kind.equals("still") || p.kind.equals("park") || p.kind.equals("after")) stopped.addAll(p.rows);
        if (stopped.size() < 10) {
            RunLog.event("WHEEL ASSESS: too few stopped readings (" + stopped.size() + ") to analyse");
            return;
        }
        stopped.sort((x, y) -> Double.compare(x[1], y[1]));
        List<double[]> clear = stopped.subList(0, Math.max(5, stopped.size() * 4 / 10));
        double refA = med(clear, 1), refR = med(clear, 2), refG = med(clear, 3), refB = med(clear, 4), refD = med(clear, 5);
        RunLog.event(String.format(Locale.US, "WHEEL ASSESS REFERENCE (the clearest 40%% of %d stopped readings): alpha %.3f, distance %.2f cm, shares %.3f/%.3f/%.3f (ElementCounter baseline for CS1 now: %s)",
                stopped.size(), refA, refD, refR, refG, refB, ElementCounter.describeBaselines()));

        int parkTotal = 0, parkInView = 0;
        List<double[]> wheelRows = new ArrayList<>();
        List<double[]> elementStillRows = new ArrayList<>();
        for (Phase p : phases) {
            Stats s = stats(p, refA, refR, refG, refB, refD);
            if (s == null) continue;
            RunLog.event(String.format(Locale.US, "WHEEL ASSESS RESULT %s (wheel %.2f): %d samples, %.1f s, %.0f Hz | alpha median %.3f, p95 %.3f, max %.3f | distance median %.1f, min %.1f cm | element-like %.0f%% of samples, %d stretches (%d past %.0f ms debounce, %d past the %.1f s dwell), mean %.0f ms, longest %.0f ms, median period %s",
                    p.name, p.wheel, s.n, s.seconds, s.hz, s.alphaMed, s.alphaP95, s.alphaMax, s.distMed, s.distMin, 100.0 * s.presentFrac, s.episodes, s.past150, ElementCounter.DEBOUNCE_MS, s.pastDwell,
                    IntakeCountStudy.CS1_FULL_DWELL_SEC, s.meanMs, s.longestMs, Double.isNaN(s.medianPeriodS) ? "-" : String.format(Locale.US, "%.2f s", s.medianPeriodS)));
            if (LOG_SAMPLES) logSamples(p);
            if (p.kind.equals("park")) {
                parkTotal++;
                if (s.presentFrac > 0.5) parkInView++;
            }
            if (p.kind.equals("park") || p.kind.equals("run") || p.kind.equals("reverse") || p.kind.equals("after")) wheelRows.addAll(s.elementRows);
            if (p.kind.equals("element-still")) elementStillRows.addAll(p.rows);
        }
        RunLog.event(String.format(Locale.US, "WHEEL ASSESS PARKED: %d of %d stopped positions read as an element for most of the reading (a wheel that stops in view is a false element until it moves)", parkInView, parkTotal));
        if (wheelRows.size() >= 5 && elementStillRows.size() >= 5) {
            String[] names = {"alpha", "red share", "green share", "blue share", "distance cm"};
            for (int q = 1; q <= 5; q++) {
                double wLo = pct(wheelRows, q, 0.05), wHi = pct(wheelRows, q, 0.95), eLo = pct(elementStillRows, q, 0.05), eHi = pct(elementStillRows, q, 0.95);
                boolean overlap = wLo <= eHi && eLo <= wHi;
                RunLog.event(String.format(Locale.US, "WHEEL ASSESS SEPARATION %s: wheel (element-like readings, n %d) %.3f to %.3f; pollen (n %d) %.3f to %.3f: %s", names[q - 1], wheelRows.size(), wLo, wHi, elementStillRows.size(), eLo, eHi,
                        overlap ? "OVERLAP" : "SEPARATE (a limit between them tells the wheel from the pollen)"));
            }
        } else {
            RunLog.event(String.format(Locale.US, "WHEEL ASSESS SEPARATION not computed: wheel element-like readings %d, pollen readings %d (needs 5 of each)", wheelRows.size(), elementStillRows.size()));
        }
    }

    private Stats stats(Phase p, double refA, double refR, double refG, double refB, double refD) {
        if (p.rows.size() < 3) return null;
        Stats s = new Stats();
        s.n = p.rows.size();
        double lastMs = p.rows.get(s.n - 1)[0], firstMs = p.rows.get(0)[0];
        s.seconds = (lastMs - firstMs) / 1000.0;
        s.hz = s.seconds > 0 ? (s.n - 1) / s.seconds : 0.0;
        double[] al = new double[s.n], di = new double[s.n];
        for (int i = 0; i < s.n; i++) {
            al[i] = p.rows.get(i)[1];
            di[i] = p.rows.get(i)[5];
        }
        double[] as = al.clone(), ds = di.clone();
        Arrays.sort(as);
        Arrays.sort(ds);
        s.alphaMed = as[s.n / 2];
        s.alphaP95 = as[(int) (0.95 * (s.n - 1))];
        s.alphaMax = as[s.n - 1];
        s.distMed = ds[s.n / 2];
        s.distMin = ds[0];
        boolean present = false;
        int presentN = 0;
        double startMs = 0, lastPresentMs = 0;
        List<Double> lens = new ArrayList<>(), starts = new ArrayList<>();
        for (int i = 0; i < s.n; i++) {
            double[] r = p.rows.get(i);
            boolean was = present;
            present = ElementCounter.presenceNext(present, r[2], r[3], r[4], r[1], r[5], refR, refG, refB, refA, refD);
            if (present) {
                presentN++;
                s.elementRows.add(r);
                lastPresentMs = r[0];
            }
            if (present && !was) {
                if (!lens.isEmpty() && r[0] - (startMs + lens.get(lens.size() - 1)) < MERGE_GAP_SEC * 1000.0) {
                    // merge into the previous stretch
                    startMs = starts.get(starts.size() - 1) * 1000.0;
                    starts.remove(starts.size() - 1);
                    lens.remove(lens.size() - 1);
                } else {
                    startMs = r[0];
                }
                starts.add(startMs / 1000.0);
                lens.add(0.0);
            }
            if (present && !lens.isEmpty()) lens.set(lens.size() - 1, lastPresentMs - startMs);
        }
        s.presentFrac = (double) presentN / s.n;
        s.episodes = lens.size();
        double sum = 0;
        for (double l : lens) {
            sum += l;
            s.longestMs = Math.max(s.longestMs, l);
            if (l >= ElementCounter.DEBOUNCE_MS) s.past150++;
            if (l >= IntakeCountStudy.CS1_FULL_DWELL_SEC * 1000.0) s.pastDwell++;
        }
        s.meanMs = lens.isEmpty() ? 0.0 : sum / lens.size();
        s.medianPeriodS = Double.NaN;
        if (starts.size() >= 3) {
            double[] gaps = new double[starts.size() - 1];
            for (int i = 1; i < starts.size(); i++) gaps[i - 1] = starts.get(i) - starts.get(i - 1);
            Arrays.sort(gaps);
            s.medianPeriodS = gaps[gaps.length / 2];
        }
        return s;
    }

    private void logSamples(Phase p) {
        for (double[] r : p.rows) {
            RunLog.event(String.format(Locale.US, "WHEEL ASSESS SAMPLE %s,%.0f,%.3f,%.3f,%.3f,%.3f,%.1f", p.name, r[0], r[1], r[2], r[3], r[4], r[5]));
        }
    }

    private static double med(List<double[]> rows, int col) {
        return pct(rows, col, 0.5);
    }

    private static double pct(List<double[]> rows, int col, double q) {
        double[] v = new double[rows.size()];
        for (int i = 0; i < v.length; i++) v[i] = rows.get(i)[col];
        Arrays.sort(v);
        return v[(int) Math.round(q * (v.length - 1))];
    }
}
