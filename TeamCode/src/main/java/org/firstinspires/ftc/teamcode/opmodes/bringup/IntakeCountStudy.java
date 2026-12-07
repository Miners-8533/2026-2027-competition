package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.broadcom.BroadcomColorSensorImpl;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetSingleDIOInputCommand;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.subsystems.BeamBreak;
import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.EntryClassifier;
import org.firstinspires.ftc.teamcode.subsystems.EntryCounter;
import org.firstinspires.ftc.teamcode.subsystems.EntryGrouper;
import org.firstinspires.ftc.teamcode.subsystems.EntryPipeline;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.locks.LockSupport;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * INTAKE COUNT STUDY (2026-12-03, the user: the CS Pass Study, shown again and renamed, now also proving the beam break of the reworked intake). Three counts of the same elements go side by side:
 * the operator's B presses (the ground truth), CS5 (a live edge count on the thread's samples, with the same rise and re-arm as the entry counter, measured from the empty level taken in the first
 * second), and the BEAM BREAK in the singulated second stage ({@link BeamBreak}, read once per loop by the mechanisms, its count in the {@code beam_blocked} and {@code beam_count} columns and in
 * the BEAM BREAK lines). Feed a known number of elements (1, 2, 3, 4 singly and in a clump), press B for each, and compare the three in the FED lines and the summary. CS5 is read here on its own
 * thread whatever {@code EntryCounter.CS5_PRESENT} says; the beam break needs {@code BeamBreak.BEAM_BREAK_PRESENT} true and a digital device named {@code BeamBreak.DEVICE_NAME} in the configuration.
 *
 * Earlier name and purpose, kept: CS pass study (2026-11-10 as the CS4 Pass Study; CS5 added 2026-11-12; reworked 2026-11-14): can CS5, a second REV Color Sensor V3 named "CS5" nearer the INTAKE than the
 * counter's sensors (the first sensor an element reaches), see and count the elements that come in, at match loop times, WITHOUT slowing the loop?
 *
 * The robot runs like a match: the real mechanisms (intake IN the whole time, the flywheel spinning at a slow SETPOINT, the pusher, the element counter on CS1 to CS4 for fullness and
 * the pusher check, read EXACTLY as in the TeleOp: one sensor every ElementCounter.READ_PERIOD_MS, cycling, standard SDK reads, no fast rate), the Pinpoint, the drive, the Dashboard and DS
 * telemetry and the run log, padded to LOOP_TARGET_MS per loop (the TeleOp's 28 to 30 ms when this was written, 44 to 50 ms in the TeleOps of 2026-12-05 and 06, LOOP PROFILE lines; 0 runs flat out). The main loop does NOT read CS5 at all, and does not read CS4 on its own either:
 * CS4's data is the counter's (the cs4_ columns repeat the counter's last read of each of CS1 to CS4).
 *
 * CS5 has its own THREAD (2026-11-14), paced at CS5_PERIOD_MS (20 ms as set, 10 ms at first; a Dashboard value read live; 0 or less runs flat out): each cycle is ONE I2C transaction, a 15-byte burst read from
 * MAIN_STATUS that returns the status flags, the proximity count, and the IR, green, blue and red channels together (the SDK's own color + distance read is three transactions, 9.8 ms
 * with nothing else on the hub in the 2026-11-12 runs; the 2026-11-13 flat-out proximity thread took the hub for the whole run and the main loop went from 58 ms to 129 ms). Reading the status
 * register also clears the "new data" flags, so every sample says whether the proximity and the color are NEW since the previous sample (the color updates every 25 ms, the proximity every 6.25 ms).
 * The sensor is set to the same fast preset as before (color 25 ms 16-bit, proximity 6.25 ms 8-bit, set by reflection at INIT). Each sample is stamped on the study clock (nanoTime from the
 * same origin as study_t) in a ring that the main loop drains into the log row, so the main loop only formats text.
 *
 * Log: study_t, cs5_n (samples in this row), cs5f ("prox@ms ..." for every sample since the previous row, ms on the study clock; the same format as before, tools/logs/cs5_counting.py --fast
 * replays it), cs5c ("ms:status:green:blue:red:ir ..." the same samples with the raw 16-bit channel values (blue and red WITHOUT the SDK's x1.55 / x1.07 factors) and the status byte: bit 0 =
 * new proximity, bit 3 = new color), cs1..cs4 alpha, color shift and distance from the counter, then the usual mechanism columns. A CS5 THREAD line every FAST_STATS_SEC says how it really ran: the
 * mean and maximum interval, the intervals over 20 ms, the read time, the thread's share of the time (read time over elapsed: the hub time it takes), the fresh shares and the errors.
 * The empty baseline is the first 1 s of the run (keep the track EMPTY and the arm at HOLD until the first line). CS PASS SUMMARY gives the main loop's mean and maximum, to put next to the thread's.
 * The ground truth is the B presses (below). Since 2026-12-03 CS5 is in the reworked intake's singulated second stage, so its empty level is NOT RECORDED: the
 * first second of the run measures it.
 *
 * THE KIND TEST (2026-12-04, the user: how well do we classify what is in the track, and in what order): press B for each POLLEN fed, A for each RED nectar, X for each BLUE nectar. The study runs the
 * PRODUCTION color pipeline ({@link EntryPipeline#edgeColor}) and classifier ({@link EntryClassifier}, EntryCounter's constants) on its own CS5 samples and matches each entry to a press by time
 * (MATCH_WINDOW_SEC; judged MATCH_SETTLE_SEC after it). Log lines: `KIND OK` / `KIND WRONG` per entry (truth, CS5's kind, its shares and rise), `KIND EXTRA ENTRY`, `KIND MISSED`, `LOAD ORDER` before each
 * salvo (the order fed against the order CS5 gave, and what CS1 to CS4 read), and a `KIND SUMMARY` confusion matrix that singles out NECTAR READ AS POLLEN, the error that jams. The salvos are launched
 * at the flywheel position of the load (POSITION_BY_LOAD, 2026-12-05: the pollen position for a pollen-only load, the nectar position for a nectar-only load; a mixed load, or nothing fed, at LAUNCH_AT_NECTAR_POSITION).
 * 2026-12-05: the beam break is also read right after each CS5 burst, by the CS5 thread (BEAM_THREAD, BEAM_IN_CS5_THREAD; its own thread with BEAM_POLL_MS when that is false): BEAM THREAD lines, beam_thr / beam_thr_n columns.
 *
 * THE FEED WHEEL AND A FULL FLAG FROM CS1 (2026-12-04, the user; a hypothesis under test): a compliant wheel under CS1 ({@link FeedWheel}, the servo `feedWheel`, a prototype; D-pad left turns it on and off)
 * is meant to keep elements from sitting or rolling back under CS1 while the track is not full, so that CS1 seeing an element PERSISTENTLY (CS1_FULL_DWELL_SEC) means FULL, with no need for CS2 to CS4 or
 * for the CS5 count. The study runs and logs ALL the full signals side by side so the data can be analysed afterwards (the CS5 counts, the CS1 flag, the counter's slots, the beam break) against the
 * truth, the B presses since the last salvo (`held_truth`; a salvo resets it). Nothing here acts on the flag; AUTO_CLEAR still fires on the counter alone. The log lines: CS1 OCCUPIED / CS1 CLEAR
 * (every stretch in which CS1's slot read an element, with its length), CS1 FULL on / off (the flag, with the truth, the CS5 colour count and the counter at that moment), and a CS1 FULL SUMMARY per
 * condition (wheel on or off, driving or still): the false-full seconds (the flag up with fewer than CAPACITY elements really in) and the missed fulls are the numbers that matter. CS1 is read by the
 * counter as in the TeleOp (one new reading about every 160 ms), which is slow on purpose: a brief slosh is not what the flag must catch.
 *
 * Feed pollen (by hand or from the floor with the intake IN). The track is cleared by salvos at the slow SETPOINT (500 ticks/s): AUTO_CLEAR fires one when the element counter reads FULL
 * (CLEAR_AT_COUNT), or press Y.
 *
 * Gamepad 1:  left stick / right stick X  drive / turn (robot oriented, RB precision)     Left trigger (hold): outtake (clear a jam)
 *             Y  fire a salvo now      D-pad right  AUTO_CLEAR on / off (turn it OFF to keep four elements in the track for the CS1 full test)
 *             B / A / X  FED: press ONCE for EACH element as it goes into the intake, B for a POLLEN, A for a RED nectar, X for a BLUE nectar (a FED line with the study clock and the kind; the ground truth for the CS5 counts and kinds: your reaction is 0.2 to 0.4 s late, the number is exact)
 *             Left bumper  intake on / off (2026-12-03: off, to hold an element in front of CS5 and the beam break by hand; on again before feeding)
 *             D-pad left  feed wheel on / off      Right trigger  FEED WHEEL ASSESSMENT (FeedWheelAssessment: about a minute, track empty, press again to stop)      D-pad up / down  flywheel setpoint +/- 20 ticks/s     Back  clear a pusher fault
 */
@Config
@Disabled   // hidden from the Driver Station (2026-12-07, user); remove this line and the import to use it again
@TeleOp(name = "Intake Count Study", group = "Bring-up")
public class IntakeCountStudy extends LinearOpMode {

    /** The flywheel's slow speed while the elements come in (ticks/s). */
    public static double SETPOINT = 500.0;
    /**
     * The flywheel's hold power (Flywheel.FEED_FORWARD, 0.35) is used whenever the wheel is ABOVE its setpoint, and it never brakes: at 0.35 the wheel settles near 800 ticks/s, so
     * the slow SETPOINT (500) was never inside the launch band (480 to 520) and no salvo could start (the 2026-11-12 runs: "LAUNCH held ... ABOVE the band", dropped after 3 s). The study
     * therefore runs the hold power at this fraction of the power that holds the setpoint (setpoint / OPEN_LOOP_TOP_SPEED, 500 / 2200 = 0.23), never above the Flywheel's own value, so
     * the wheel decays below the setpoint and the full-power kick brings it back: it hovers around the setpoint. The Flywheel's own value is put back when the opmode ends.
     */
    public static double STUDY_FEED_FORWARD_FRACTION = 0.90;
    /** Loop time to emulate, ms: the loop is padded up to this (the TeleOp ran 27 to 30 ms then, 44 to 50 ms since 2026-12-05). 0 = no padding, as fast as it goes. */
    public static double LOOP_TARGET_MS = 28.0;
    /** CS5's fast preset: color 25 ms 16-bit, proximity 6.25 ms (set by reflection; the SDK default is 100 ms for both). Applied at INIT. */
    public static boolean FAST_RATE = true;
    /**
     * The CS5 thread's period, ms (read live): one burst read starts every this many ms (a read that runs late is not caught up). 20 = 50 Hz (10 until 2026-11-14: the 13:16 run took 7 ms per read, 69 percent of
     * the hub, and the main loop ran 47 ms against the TeleOp's 26). 0 or less: back to back, as fast as it goes (which keeps the hub busy the whole time: the 2026-11-13 run).
     * Set it in the Dashboard before Start to try another value without a rebuild.
     */
    public static double CS5_PERIOD_MS = 20.0;
    /**
     * THE FOUR CS5 COUNTING RULES under test (2026-12-03, the user: "just proximity, just color, and one that is both"), all run on the same samples at the same time:
     * PROXIMITY = a rise of PROX_HI over the empty proximity counts one, re-armed at PROX_LO; COLOR = the same on the SUM of the green, blue and red rises over their empty levels (COLOR_HI, COLOR_LO);
     * EITHER = counts when either rises, re-armed when both are back down; BOTH = counts only when both are up together, re-armed when either is back down. The first numbers come from the hand tests
     * of 2026-12-03 (a quiet sum was at most +30; the elements held in front gave +80 to +870; proximity rose only 5 to 31 over 95).
     */
    public static double PROX_HI = EntryCounter.EDGE_HI;
    public static double PROX_LO = EntryCounter.EDGE_LO;
    public static double COLOR_HI = 60.0;
    public static double COLOR_LO = 30.0;
    /** Seconds between the CS5 THREAD lines in the log. */
    public static double FAST_STATS_SEC = 5.0;
    /**
     * A thread that reads the beam break fast (2026-12-05, the user: the once-per-loop read of about 45 ms misses the short blocks, 6 of 14 CS5 entries had no beam block in the run of 12:15), logged beside the
     * loop's own beam break lines so both can be analysed. False: no thread, as before. Read at Start.
     */
    public static boolean BEAM_THREAD = true;
    /**
     * True (default): no thread of its own; the CS5 thread reads the beam break right after each of its bursts (one more hub command, about 1 to 3 ms, every CS5_PERIOD_MS), so the two signals share one
     * clock and the hub gets no extra traffic from a poller. False: the beam break gets its own thread polling every BEAM_POLL_MS.
     */
    public static boolean BEAM_IN_CS5_THREAD = true;
    /** Milliseconds between the reads of the beam break's own thread (BEAM_IN_CS5_THREAD false; each read is one hub command, about 1 to 3 ms); 0 = back to back. */
    public static double BEAM_POLL_MS = 3.0;
    /** How long at the start of the run the empty baseline is taken from, seconds. */
    public static double BASELINE_SEC = 1.0;
    /** Fire a salvo by itself when the element counter reports CLEAR_AT_COUNT or more. */
    public static boolean AUTO_CLEAR = true;
    public static int CLEAR_AT_COUNT = 4;
    /** Seconds to wait after a salvo before AUTO_CLEAR may fire again (the pusher check runs then). */
    public static double CLEAR_PAUSE_SEC = 2.0;
    /** The CS1 FULL flag: CS1's slot must read an element (not the pusher arm) for this many seconds, without a clear reading, before the flag goes up. A first guess; the CS1 CLEAR lines show how long the transients last. */
    public static double CS1_FULL_DWELL_SEC = 1.0;
    /**
     * THE WHEEL REJECTION (2026-12-05, the user: the feed wheel must be rejected from CS1). CS1 can see the wheel (a paddle passing reads alpha up to 0.27 and 4 cm in an empty track; a wheel that has stopped in
     * view failed the Pit Check at alpha 0.2, 7 cm), and an element-like reading from CS1 that nothing further down the track agrees with is not a full track. With this on, the CS1 full flag only counts the time CS1
     * reads an element AND every sensor in CS1_GATE_MASK reads an element too (not the pusher arm; a full track has them all lit). The flag without the gate is still computed and logged (column cs1_raw_full,
     * CS1 FULL RAW and CS1 FULL REJECTED lines), so the two can be compared against the truth afterwards. False: the flag is the raw one.
     */
    public static boolean CS1_GATE_DOWNSTREAM = true;
    /** The sensors that must read an element for the CS1 flag: a bit per sensor, 1 = CS1, 2 = CS2, 4 = CS3, 8 = CS4. 12 = CS3 and CS4 (the replay of 2026-12-05: false full 5.7 to 0.8 s and 27.7 to 17.2 s); 14 = CS2 to CS4. */
    public static int CS1_GATE_MASK = 12;
    /** CS1 is not judged during a salvo and for this many seconds after it (the arm sweeps past CS1 and the track is emptying). */
    public static double CS1_IGNORE_AFTER_SALVO_SEC = 1.5;
    /**
     * Pick the flywheel position for each salvo from what was fed since the last salvo (the B / A / X presses; 2026-12-05, the user: the nectar position let the last pollen fall back down the track, so
     * pollen-only loads launch at the POLLEN position and nectar-only loads at the NECTAR position). A mixed load, or a salvo with nothing fed, uses {@link #LAUNCH_AT_NECTAR_POSITION}.
     * The launch waits until the servo has settled. False: every salvo at the position of {@link #LAUNCH_AT_NECTAR_POSITION}, set at Start.
     */
    public static boolean POSITION_BY_LOAD = true;
    /** The position for a MIXED load (pollen and nectar together, which one position cannot serve), for a salvo with nothing fed, and for every salvo when POSITION_BY_LOAD is false (2026-12-04, the user: the loads may contain nectar). True: NECTAR. False: POLLEN. */
    public static boolean LAUNCH_AT_NECTAR_POSITION = true;
    /** A CS5 entry and a press of A, B or X belong together when they are within this many seconds of each other (the presses come 0.2 to 0.4 s late). */
    public static double MATCH_WINDOW_SEC = 1.5;
    /** An entry or a press is judged (matched, or called extra / missed) this many seconds after it happened, so its partner has had time to arrive. */
    public static double MATCH_SETTLE_SEC = 2.0;
    /** Stick magnitude above which the robot counts as driving, for the per-condition numbers. */
    public static double DRIVING_STICK = 0.15;
    public static double STEP = 20.0;
    public static double TRIGGER_THRESHOLD = 0.3;
    private static final double TURN_SCALE = 0.5;
    private static final double PRECISION_SCALE = 0.30;

    /** Burst read: MAIN_STATUS (0x07) through LS_DATA_RED's third byte (0x15), 15 bytes. */
    private static final int BURST_BYTES = 15;

    private final ElapsedTime sinceStart = new ElapsedTime();
    private double origFeedForward = Flywheel.FEED_FORWARD;

    /** The hold power that lets the wheel come down to the (slow) setpoint: a fraction of the power that holds it, never more than the Flywheel's own. */
    private void applyStudyFeedForward() {
        double hold = STUDY_FEED_FORWARD_FRACTION * SETPOINT / Flywheel.OPEN_LOOP_TOP_SPEED;
        Flywheel.FEED_FORWARD = Math.max(0.0, Math.min(origFeedForward, hold));
    }

    private static String applyFastRate(RevColorSensorV3 sensor) {
        try {
            Method ps = BroadcomColorSensorImpl.class.getDeclaredMethod("setPSRateAndRes",
                    BroadcomColorSensor.PSResolution.class, BroadcomColorSensor.PSMeasurementRate.class);
            ps.setAccessible(true);
            ps.invoke(sensor, BroadcomColorSensor.PSResolution.R8BIT, BroadcomColorSensor.PSMeasurementRate.R6_25ms);
            Method ls = BroadcomColorSensorImpl.class.getDeclaredMethod("setLSRateAndRes",
                    BroadcomColorSensor.LSResolution.class, BroadcomColorSensor.LSMeasurementRate.class);
            ls.setAccessible(true);
            ls.invoke(sensor, BroadcomColorSensor.LSResolution.R16BIT, BroadcomColorSensor.LSMeasurementRate.R25ms);
            return "fast rate applied (color 25 ms 16-bit, proximity 6.25 ms)";
        } catch (Exception e) {
            return "FAST RATE FAILED (" + e + ")";
        }
    }

    private static int u16(byte[] d, int i) {
        return (d[i] & 0xFF) | ((d[i + 1] & 0xFF) << 8);
    }

    /**
     * The CS5 thread: one burst read per cycle (status, proximity, IR, green, blue, red) into a ring, paced at CS5_PERIOD_MS; the main loop drains the ring into the log rows. The time of each
     * sample is nanoTime at the START of its read, from the same origin as the study clock.
     */
    private final class Cs5Thread implements Runnable {
        static final int RING = 4096;
        final RevColorSensorV3 sensor;
        volatile long originNs;
        final long[] ts = new long[RING];
        final int[] status = new int[RING], prox = new int[RING], ir = new int[RING], g = new int[RING], b = new int[RING], r = new int[RING], readUs = new int[RING];
        volatile long head = 0L;            // samples written (the thread)
        long tail = 0L;                     // samples drained (the OpMode thread)
        volatile boolean running = true;
        volatile long errors = 0L;
        long dropped = 0L;
        Thread thread;
        // statistics of the samples drained: the window since the last stats line, and the whole run
        long winN = 0L, runN = 0L, winOver20 = 0L, runOver20 = 0L, winPsFresh = 0L, runPsFresh = 0L, winLsFresh = 0L, runLsFresh = 0L, winSamples = 0L, runSamples = 0L;
        double winSumMs = 0.0, winMaxMs = 0.0, runSumMs = 0.0, runMaxMs = 0.0, winReadMs = 0.0, runReadMs = 0.0, winReadMax = 0.0, runReadMax = 0.0;
        long lastTs = 0L;
        int lastDrainCount = 0;
        // the live edge count (EntryCounter's rule, 2026-12-03): a rise to EDGE_HI over the empty level counts one, re-armed at EDGE_LO; the empty level is the baseline's proximity median
        final String[] RULES = {"PROX", "COLOR", "EITHER", "BOTH"};
        final int[] ruleCount = new int[4];
        final boolean[] ruleArmed = {true, true, true, true};
        double emptyProx = Double.NaN, emptyG = Double.NaN, emptyB = Double.NaN, emptyR = Double.NaN;
        double peakProxRise = 0.0, peakColorRise = 0.0;   // within the present rise, for the log line

        String countsText() {
            return String.format(Locale.US, "prox %d, color %d, either %d, both %d", ruleCount[0], ruleCount[1], ruleCount[2], ruleCount[3]);
        }
        String colorText = "";
        // THE PRODUCTION PIPELINE AND CLASSIFIER (2026-12-04) on the same samples, built as EntryCounter builds them when it counts by color
        final EntryPipeline prodPipe = EntryPipeline.edgeColor(EntryCounter.COLOR_EDGE_HI, EntryCounter.COLOR_EDGE_LO, EntryCounter.EDGE_CONFIRM, EntryCounter.BASELINE_SEC);
        final EntryClassifier prodClass = new EntryClassifier(EntryCounter.COLOR_EDGE_LO, EntryCounter.CLASS_TAIL_SAMPLES, EntryCounter.CLASS_MAX_SEC, EntryCounter.CLASS_REF_SAMPLES,
                new EntryClassifier.Limits(EntryCounter.CLASS_MIN_SIGNAL, EntryCounter.CLASS_RED_MIN, EntryCounter.CLASS_BLUE_MIN, EntryCounter.CLASS_POLLEN_GREEN_MIN, EntryCounter.CLASS_POLLEN_BLUE_MAX));
        long prodEntries = 0L;
        // the empty baseline: the first BASELINE_SEC of the run
        final List<double[]> baseline = new ArrayList<>();
        boolean baselineDone = false;

        Cs5Thread(RevColorSensorV3 sensor, long originNs) {
            this.sensor = sensor;
            this.originNs = originNs;
        }

        void start() {
            originNs = System.nanoTime();
            thread = new Thread(this, "CS5 burst reader");
            thread.setDaemon(true);
            thread.start();
        }

        @Override
        public void run() {
            long next = System.nanoTime();
            while (running) {
                long t0 = System.nanoTime();
                try {
                    byte[] d = sensor.read(BroadcomColorSensor.Register.MAIN_STATUS, BURST_BYTES);
                    long t1 = System.nanoTime();
                    int i = (int) (head % RING);
                    ts[i] = t0;
                    status[i] = d[0] & 0xFF;
                    prox[i] = u16(d, 1) & 0x7FF;
                    ir[i] = u16(d, 3);
                    g[i] = u16(d, 6);
                    b[i] = u16(d, 9);
                    r[i] = u16(d, 12);
                    readUs[i] = (int) ((t1 - t0) / 1000L);
                    head = head + 1;
                } catch (Throwable e) {
                    errors++;
                    try {
                        Thread.sleep(2);
                    } catch (InterruptedException ie) {
                        return;
                    }
                }
                BeamThread bIn = beamInCs5;
                if (bIn != null) bIn.sampleOnce();   // the beam break on the CS5 clock (BEAM_IN_CS5_THREAD)
                double period = CS5_PERIOD_MS;
                if (period > 0.0) {
                    next += (long) (period * 1e6);
                    long now = System.nanoTime();
                    if (next <= now) next = now;   // late: no catch-up burst
                    else LockSupport.parkNanos(next - now);
                } else {
                    next = System.nanoTime();
                }
            }
        }

        /** Drains the samples since the last call into the cs5f and cs5c texts; updates the statistics and the baseline. */
        String[] drain() {
            long h = head;
            if (h - tail > RING) {
                dropped += h - tail - RING;
                tail = h - RING;
            }
            StringBuilder f = new StringBuilder(), c = new StringBuilder();
            int n = 0;
            for (long k = tail; k < h; k++) {
                int i = (int) (k % RING);
                long t = ts[i];
                long tenths = (t - originNs) / 100_000L;
                if (n > 0) {
                    f.append(' ');
                    c.append(' ');
                }
                String stamp = (tenths / 10) + "." + (tenths % 10);
                f.append(prox[i]).append('@').append(stamp);
                c.append(stamp).append(':').append(status[i]).append(':').append(g[i]).append(':').append(b[i]).append(':').append(r[i]).append(':').append(ir[i]);
                boolean psFresh = (status[i] & 0x01) != 0, lsFresh = (status[i] & 0x08) != 0;
                winSamples++;
                runSamples++;
                if (psFresh) {
                    winPsFresh++;
                    runPsFresh++;
                }
                if (lsFresh) {
                    winLsFresh++;
                    runLsFresh++;
                }
                double rms = readUs[i] / 1000.0;
                winReadMs += rms;
                runReadMs += rms;
                winReadMax = Math.max(winReadMax, rms);
                runReadMax = Math.max(runReadMax, rms);
                if (lastTs != 0L) {
                    double dtMs = (t - lastTs) / 1e6;
                    winN++;
                    runN++;
                    winSumMs += dtMs;
                    runSumMs += dtMs;
                    winMaxMs = Math.max(winMaxMs, dtMs);
                    runMaxMs = Math.max(runMaxMs, dtMs);
                    if (dtMs > 20.0) {
                        winOver20++;
                        runOver20++;
                    }
                }
                lastTs = t;
                double tSec = (t - originNs) / 1e9;
                if (!baselineDone && tSec <= BASELINE_SEC) baseline.add(new double[]{prox[i], g[i], b[i], r[i], ir[i]});
                if (baselineDone && !Double.isNaN(emptyProx)) {
                    double dp = prox[i] - emptyProx;
                    double dc = (g[i] - emptyG) + (b[i] - emptyB) + (r[i] - emptyR);
                    boolean pHi = dp >= PROX_HI, pLo = dp <= PROX_LO, cHi = dc >= COLOR_HI, cLo = dc <= COLOR_LO;
                    boolean[] hi = {pHi, cHi, pHi || cHi, pHi && cHi};
                    boolean[] lo = {pLo, cLo, pLo && cLo, pLo || cLo};
                    for (int q = 0; q < 4; q++) {
                        if (ruleArmed[q] && hi[q]) {
                            ruleArmed[q] = false;
                            ruleCount[q]++;
                            RunLog.event(String.format(Locale.US, "CS5 EDGE %s #%d at study clock %.1f s (proximity %d = %+.0f over empty, color sum %+.0f over empty: green %+.0f blue %+.0f red %+.0f)",
                                    RULES[q], ruleCount[q], tSec, prox[i], dp, dc, g[i] - emptyG, b[i] - emptyB, r[i] - emptyR));
                        } else if (!ruleArmed[q] && lo[q]) {
                            ruleArmed[q] = true;
                        }
                    }
                }
                double signalSum = (double) g[i] + b[i] + r[i];
                long counted = 0L;
                for (EntryGrouper.Entry e : prodPipe.push(tSec, signalSum)) {
                    prodEntries++;
                    counted = prodEntries;
                    onEntry(prodEntries, e.time);
                }
                double above = prodPipe.baselineDone() && !Double.isInfinite(prodPipe.emptyLevel()) ? signalSum - prodPipe.emptyLevel() : Double.NaN;
                EntryClassifier.Result kr = prodClass.push(tSec, above, counted, lsFresh, g[i], b[i], r[i]);
                if (kr != null) onKind(kr);
                String pn = prodPipe.takeNote();
                if (pn != null) RunLog.event("CS5 PRODUCTION PIPELINE: " + pn);
                n++;
            }
            tail = h;
            lastDrainCount = n;
            if (!baselineDone && (lastTs - originNs) / 1e9 > BASELINE_SEC) {
                baselineDone = true;
                logBaseline();
            }
            if (n > 0) {
                int j = (int) ((h - 1) % RING);
                colorText = String.format(Locale.US, "prox %d  green %d  blue %d  red %d  ir %d", prox[j], g[j], b[j], r[j], ir[j]);
            }
            return new String[]{f.toString(), c.toString()};
        }

        private void logBaseline() {
            int m = baseline.size();
            if (m < 5) {
                RunLog.event("CS5 BASELINE: only " + m + " samples in the first " + BASELINE_SEC + " s");
                return;
            }
            double[] med = new double[5];
            for (int k = 0; k < 5; k++) {
                double[] v = new double[m];
                for (int q = 0; q < m; q++) v[q] = baseline.get(q)[k];
                Arrays.sort(v);
                med[k] = m % 2 == 1 ? v[m / 2] : 0.5 * (v[m / 2 - 1] + v[m / 2]);
            }
            emptyProx = med[0];
            emptyG = med[1];
            emptyB = med[2];
            emptyR = med[3];
            RunLog.event(String.format(Locale.US, "CS5 BASELINE (empty, the first %.1f s, %d samples): proximity %.0f, green %.0f, blue %.0f, red %.0f, ir %.0f", BASELINE_SEC, m, med[0], med[1], med[2], med[3], med[4]));
        }

        private String stats(long n, long over20, double sumMs, double maxMs, long samples, double readMs, double readMax, long ps, long ls) {
            if (n == 0) return "no samples";
            double meanMs = sumMs / n;
            return String.format(Locale.US, "%d samples, period %.1f ms asked: interval mean %.1f ms (%.0f Hz), max %.0f ms, %d over 20 ms; read %.1f ms mean (max %.0f), the thread holds the hub %.0f%% of the time; "
                            + "new proximity %.0f%%, new color %.0f%%; errors %d, dropped %d",
                    samples, CS5_PERIOD_MS, meanMs, 1000.0 / Math.max(meanMs, 1e-9), maxMs, over20, readMs / Math.max(1, samples), readMax, 100.0 * readMs / Math.max(sumMs, 1e-9),
                    100.0 * ps / Math.max(1, samples), 100.0 * ls / Math.max(1, samples), errors, dropped);
        }

        String windowStats() {
            String text = stats(winN, winOver20, winSumMs, winMaxMs, winSamples, winReadMs, winReadMax, winPsFresh, winLsFresh);
            winN = winOver20 = winPsFresh = winLsFresh = winSamples = 0L;
            winSumMs = winMaxMs = winReadMs = winReadMax = 0.0;
            return text;
        }

        String runStats() {
            return stats(runN, runOver20, runSumMs, runMaxMs, runSamples, runReadMs, runReadMax, runPsFresh, runLsFresh);
        }

        void stop() {
            running = false;
            try {
                if (thread != null) thread.join(500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
    }

    /**
     * The BEAM THREAD (2026-12-05): reads the beam break's digital input every BEAM_POLL_MS on its own thread and keeps each change of state (with the time of the read) in a ring that the main loop drains into
     * the log as `BEAM THREAD blocked #n at study clock ...` and `BEAM THREAD clear after ... ms` lines. It sends the hub's single digital-input command itself (LynxGetSingleDIOInputCommand to the module and pin
     * named in the channel's connection info), so it never touches the bulk cache the main loop's reads share and every read is a fresh one; if that cannot be set up it falls back to channel.getState(), which
     * the bulk cache answers, and says so in the log. The loop's own BeamBreak keeps counting as before (BEAM BREAK lines and the beam_blocked / beam_count columns).
     */
    private final class BeamThread implements Runnable {
        static final int RING = 4096;
        final DigitalChannel channel;
        final LynxModule module;   // null: the cached channel.getState() fallback
        final int pin;
        final String how;
        volatile long originNs = System.nanoTime();
        final long[] evT = new long[RING];
        final boolean[] evBlocked = new boolean[RING];
        final int[] evN = new int[RING];
        volatile long evHead = 0L;   // events written (the thread)
        long evTail = 0L;            // events drained (the OpMode thread)
        long evDropped = 0L;
        volatile boolean running = true;
        volatile int count = 0;
        volatile boolean blockedNow = false;
        volatile long samples = 0L, errors = 0L, late = 0L;
        volatile double sumGapMs = 0.0, maxGapMs = 0.0, sumReadMs = 0.0, maxReadMs = 0.0;
        // the drain side
        long blockedAtNs = 0L;
        int durations = 0;
        double shortestMs = Double.NaN, longestMs = Double.NaN, sumMs = 0.0;
        Thread thread;

        BeamThread(DigitalChannel channel, HardwareMap hw) {
            this.channel = channel;
            LynxModule m = null;
            int p = -1;
            String info = "";
            try {
                info = channel.getConnectionInfo();
                Matcher mt = Pattern.compile("module (\\d+); digital port (\\d+)").matcher(info);
                if (mt.find()) {
                    int addr = Integer.parseInt(mt.group(1));
                    p = Integer.parseInt(mt.group(2));
                    for (LynxModule lm : hw.getAll(LynxModule.class)) if (lm.getModuleAddress() == addr) m = lm;
                }
            } catch (Throwable ignored) {
                m = null;
            }
            module = m;
            pin = p;
            how = module != null ? String.format(Locale.US, "DIRECT hub command (module %d, digital pin %d)", module.getModuleAddress(), pin)
                    : "CACHED channel.getState() (the module and pin could not be read from '" + info + "'): reads come from the bulk cache, so they are not faster than the loop's";
        }

        boolean readHigh() throws Exception {
            if (module != null) return new LynxGetSingleDIOInputCommand(module, pin).sendReceive().getValue();
            return channel.getState();
        }

        void markOrigin() {
            originNs = System.nanoTime();
        }

        void start() {
            originNs = System.nanoTime();
            thread = new Thread(this, "beam break reader");
            thread.setDaemon(true);
            thread.start();
        }

        private long lastStart = 0L;
        private Boolean prev = null;

        /** One read of the beam: its state, the read's time and statistics, and a ring entry when the state changed. Called by the CS5 thread after each burst, or by this class's own thread. Never throws. */
        void sampleOnce() {
            long t0 = System.nanoTime();
            try {
                boolean high = readHigh();
                long t1 = System.nanoTime();
                boolean blk = high == BeamBreak.BLOCKED_IS_HIGH;
                if (lastStart != 0L) {
                    double gap = (t0 - lastStart) / 1e6;
                    sumGapMs += gap;
                    if (gap > maxGapMs) maxGapMs = gap;
                    double asked = BEAM_IN_CS5_THREAD ? CS5_PERIOD_MS : BEAM_POLL_MS;
                    if (asked > 0.0 && gap > 2.0 * asked + 1.0) late++;
                }
                lastStart = t0;
                double rd = (t1 - t0) / 1e6;
                sumReadMs += rd;
                if (rd > maxReadMs) maxReadMs = rd;
                samples = samples + 1;
                if (prev == null) {
                    prev = blk;
                    blockedNow = blk;
                } else if (blk != prev) {
                    prev = blk;
                    blockedNow = blk;
                    if (blk) count = count + 1;
                    int i = (int) (evHead % RING);
                    evT[i] = t0;
                    evBlocked[i] = blk;
                    evN[i] = count;
                    evHead = evHead + 1;
                }
            } catch (Throwable e) {
                errors = errors + 1;
            }
        }

        @Override
        public void run() {
            long next = System.nanoTime();
            while (running) {
                sampleOnce();
                double period = BEAM_POLL_MS;
                if (period > 0.0) {
                    next += (long) (period * 1e6);
                    long now = System.nanoTime();
                    if (next <= now) next = now;
                    else LockSupport.parkNanos(next - now);
                } else {
                    next = System.nanoTime();
                }
            }
        }

        /** Logs the changes of state since the last call (the OpMode thread). */
        void drainToLog() {
            long h = evHead;
            if (h - evTail > RING) {
                evDropped += h - evTail - RING;
                evTail = h - RING;
            }
            for (long k = evTail; k < h; k++) {
                int i = (int) (k % RING);
                double ts = (evT[i] - originNs) / 1e9;
                if (evBlocked[i]) {
                    blockedAtNs = evT[i];
                    RunLog.event(String.format(Locale.US, "BEAM THREAD blocked #%d at study clock %.4f s", evN[i], ts));
                } else if (blockedAtNs != 0L) {
                    double ms = (evT[i] - blockedAtNs) / 1e6;
                    blockedAtNs = 0L;
                    durations++;
                    sumMs += ms;
                    shortestMs = Double.isNaN(shortestMs) ? ms : Math.min(shortestMs, ms);
                    longestMs = Double.isNaN(longestMs) ? ms : Math.max(longestMs, ms);
                    RunLog.event(String.format(Locale.US, "BEAM THREAD clear after %.1f ms (at study clock %.4f s; shortest %.1f, longest %.1f)", ms, ts, shortestMs, longestMs));
                }
            }
            evTail = h;
        }

        String stats() {
            long n = samples;
            return String.format(Locale.US, "%s: %d reads, interval %.1f ms mean %.1f ms max (%d over twice the period), read %.2f ms mean %.1f ms max, errors %d, blocks %d%s, block lengths %s ms (shortest) to %s ms (longest), %s",
                    how, n, n > 1 ? sumGapMs / (n - 1) : 0.0, maxGapMs, late, n > 0 ? sumReadMs / n : 0.0, maxReadMs, errors, count, evDropped > 0 ? " (events dropped " + evDropped + ")" : "",
                    Double.isNaN(shortestMs) ? "-" : String.format(Locale.US, "%.1f", shortestMs), Double.isNaN(longestMs) ? "-" : String.format(Locale.US, "%.1f", longestMs),
                    BEAM_IN_CS5_THREAD ? "read in the CS5 thread after each burst (CS5 period " + CS5_PERIOD_MS + " ms)" : BEAM_POLL_MS > 0.0 ? "own thread, period asked " + BEAM_POLL_MS + " ms" : "own thread, back to back");
        }

        void stop() {
            running = false;
            try {
                if (thread != null) thread.join(500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
    }

    // ---- THE KIND TEST (2026-12-04, the user: how well do we classify what is in the track, and in what order) ----
    // The PRODUCTION counting pipeline (EntryPipeline.edgeColor) and classifier (EntryClassifier, with EntryCounter's constants) run on this study's own CS5 samples; every entry and its kind is matched to the
    // operator's presses (B pollen, A red nectar, X blue nectar) by time, and the result is a confusion matrix of true kind against CS5's kind, with the extra entries and the missed elements counted apart.

    private static final class Press {
        final double t;
        final char kind;
        boolean matched = false, judged = false;
        Press(double t, char kind) {
            this.t = t;
            this.kind = kind;
        }
    }

    private static final class Seen {
        final long n;
        final double t;
        EntryClassifier.Result res = null;
        boolean judged = false;
        Seen(long n, double t) {
            this.n = n;
            this.t = t;
        }
        char letter() {
            return res == null ? '?' : res.kind.letter;
        }
    }

    private final List<Press> presses = new ArrayList<>();
    private final List<Seen> seen = new ArrayList<>();
    /** Rows: the true kind (P, R, B). Columns: CS5's kind (P, R, B, ?). */
    private final int[][] confusion = new int[3][4];
    private int extraEntries = 0, missedPresses = 0;
    private double salvoDoneT = 0.0;
    private int ordersMatched = 0, ordersDifferent = 0;

    private static int kindRow(char k) {
        return k == 'R' ? 1 : k == 'B' ? 2 : 0;
    }

    private static int kindCol(char k) {
        return k == 'P' ? 0 : k == 'R' ? 1 : k == 'B' ? 2 : 3;
    }

    private void onEntry(long n, double t) {
        seen.add(new Seen(n, t));
    }

    private void onKind(EntryClassifier.Result r) {
        for (int i = seen.size() - 1; i >= 0; i--) {
            if (seen.get(i).n == r.entry) {
                seen.get(i).res = r;
                return;
            }
        }
    }

    /** Matches the entries and the presses that are old enough to have met their partner, in time order, and logs each verdict. */
    private void reconcile(double now) {
        for (Seen s : seen) {
            if (s.judged || now - s.t < MATCH_SETTLE_SEC) continue;
            s.judged = true;
            Press best = null;
            double bestDt = MATCH_WINDOW_SEC;
            for (Press p : presses) {
                if (p.matched) continue;
                double dt = Math.abs(p.t - s.t);
                if (dt <= bestDt) {
                    best = p;
                    bestDt = dt;
                }
            }
            if (best == null) {
                extraEntries++;
                RunLog.event(String.format(Locale.US, "KIND EXTRA ENTRY #%d at %.2f s: CS5 counted it as %s with no press within %.1f s%s", s.n, s.t, s.letter(), MATCH_WINDOW_SEC, s.res == null ? "" : " (" + s.res.text() + ")"));
                continue;
            }
            best.matched = true;
            confusion[kindRow(best.kind)][kindCol(s.letter())]++;
            RunLog.event(String.format(Locale.US, "KIND %s: truth %c, CS5 %c (entry #%d at %.2f s, press %.2f s later)%s", best.kind == s.letter() ? "OK" : "WRONG", best.kind, s.letter(), s.n, s.t, best.t - s.t,
                    s.res == null ? " no result" : " " + s.res.text()));
        }
        for (Press p : presses) {
            if (p.judged || now - p.t < MATCH_SETTLE_SEC) continue;
            p.judged = true;
            if (!p.matched) {
                missedPresses++;
                RunLog.event(String.format(Locale.US, "KIND MISSED: the %c pressed at %.2f s had no CS5 entry within %.1f s", p.kind, p.t, MATCH_WINDOW_SEC));
            }
        }
    }

    /** The load order CS5 gave since the last salvo against the order that was fed, and what CS1 to CS4 read, written just before a salvo. */
    private void logLoadOrder(String why, double now, ElementCounter counter) {
        reconcile(now);
        StringBuilder truth = new StringBuilder(), cs5 = new StringBuilder();
        for (Press p : presses) if (p.t >= salvoDoneT) truth.append(p.kind);
        for (Seen s : seen) if (s.t >= salvoDoneT) cs5.append(s.letter());
        boolean same = truth.toString().contentEquals(cs5);
        if (same) ordersMatched++;
        else ordersDifferent++;
        RunLog.event(String.format(Locale.US, "LOAD ORDER before the salvo (%s): fed %s, CS5 %s, %s | the slots read %s", why, truth.length() == 0 ? "-" : truth, cs5.length() == 0 ? "-" : cs5, same ? "SAME" : "DIFFERENT",
                counter == null ? "-" : counter.stackString().trim()));
    }

    /** Moves the flywheel position servo for the salvo about to start, from the presses since the last salvo (see POSITION_BY_LOAD), and logs the choice. The launch waits until the servo has settled. */
    private void setPositionForLoad(Mechanisms m, String why) {
        if (m.flywheelPosition == null || !m.flywheelPosition.isConfigured()) return;
        int pollen = 0, nectar = 0;
        for (Press p : presses) {
            if (p.t < salvoDoneT) continue;
            if (p.kind == 'P') pollen++;
            else nectar++;
        }
        FlywheelPosition.Element el;
        String reason;
        if (POSITION_BY_LOAD && pollen > 0 && nectar == 0) {
            el = FlywheelPosition.Element.POLLEN;
            reason = "a pollen-only load";
        } else if (POSITION_BY_LOAD && nectar > 0 && pollen == 0) {
            el = FlywheelPosition.Element.NECTAR;
            reason = "a nectar-only load";
        } else {
            el = LAUNCH_AT_NECTAR_POSITION ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN;
            reason = !POSITION_BY_LOAD ? "POSITION_BY_LOAD is off" : (pollen + nectar == 0 ? "nothing was fed by hand" : "a MIXED load, one position cannot serve both: LAUNCH_AT_NECTAR_POSITION");
        }
        if (m.flywheelPosition.target() != el) m.flywheelPosition.set(el);
        RunLog.event(String.format(Locale.US, "LAUNCH POSITION for the salvo (%s): %s (%d pollen, %d nectar fed since the last salvo; %s)", why, el, pollen, nectar, reason));
    }

    private void summarizeKinds() {
        reconcile(Double.MAX_VALUE / 4);
        String[] rows = {"pollen", "red nectar", "blue nectar"};
        int wrong = 0, right = 0, nectarAsPollen = 0;
        for (int r = 0; r < 3; r++) {
            RunLog.event(String.format(Locale.US, "KIND SUMMARY true %s: CS5 said pollen %d, red nectar %d, blue nectar %d, unknown %d", rows[r], confusion[r][0], confusion[r][1], confusion[r][2], confusion[r][3]));
            for (int c = 0; c < 4; c++) {
                if (c == r) right += confusion[r][c];
                else wrong += confusion[r][c];
            }
            if (r > 0) nectarAsPollen += confusion[r][0];
        }
        RunLog.event(String.format(Locale.US, "KIND SUMMARY: %d right, %d wrong (NECTAR READ AS POLLEN %d: the one that jams), %d extra entries, %d presses with no entry; load orders SAME %d, DIFFERENT %d", right, wrong, nectarAsPollen, extraEntries, missedPresses, ordersMatched, ordersDifferent));
    }

    private Cs5Thread cs5Thread;
    /** The beam break read by the CS5 thread after each burst (null when the beam break has a thread of its own, or none). */
    private volatile BeamThread beamInCs5;
    private FeedWheel feedWheel;
    private Cs1Watch cs1w = new Cs1Watch();
    /** B presses since the last salvo: the ground truth for how many elements are in the track (a log column, and what the CS1 flag is judged against). */
    private int heldTruth = 0;
    /** The CS5 colour-rule count since the last salvo, for the log column and the comparison lines. */
    private int cs5HeldNow = 0;
    private double wheelPw = 0.0;

    private static final String[] CONDITIONS = {"wheel off, still", "wheel off, driving", "wheel on, still", "wheel on, driving"};

    /**
     * THE CS1 FULL FLAG (2026-12-04; see the class comment): CS1's slot (the counter's own classification, one new read about every 160 ms) reads an element, not the pusher arm, for
     * CS1_FULL_DWELL_SEC without one clear reading in between. Every stretch in which CS1 read an element is logged (CS1 OCCUPIED, CS1 CLEAR with its length) and counted under the condition it
     * began in (the wheel running or not, the robot driving or still); the flag going up is logged with the truth, the CS5 colour count and the counter at that moment, and judged: FALSE when fewer
     * than ElementCounter.CAPACITY elements were really in (the B presses since the last salvo), TRUE otherwise, with the time since the fourth element was fed. A salvo starting with the truth
     * at CAPACITY and the flag never up since is logged as NOT SEEN. CS1 is not judged during a salvo or just after it. Nothing acts on the flag.
     */
    private final class Cs1Watch {
        boolean occ = false, full = false, flagSinceFull = false, ignoringPrev = false;
        /** The flag as it would be without the gate, and the length of the raw stretch / the gated stretch (CS1 and the gate sensors together). */
        boolean rawFull = false, gateOk = true, rejectedLogged = false;
        double gateSince = Double.NaN, rawFalseSec = 0.0;
        int rejected = 0, rawFalseOn = 0, rawTrueOn = 0;
        /** The colour-confirmed flag (CS1 ONLY, 2026-12-05): the dwell starts at the first POLLEN / RED / BLUE read of the stretch (an OTHER read alone never starts it, an OTHER read after it keeps it going), a clear read ends it. */
        boolean confFull = false, confLogged = false;
        double confSince = Double.NaN, confFalseSec = 0.0;
        int confFalseOn = 0, confTrueOn = 0, confNeverColoured = 0;
        boolean stretchColoured = false;
        double occSince = Double.NaN, lastT = Double.NaN, truthFullT = Double.NaN;
        int lastReads = -1, episodes = 0, epCond = 0, epTruth = 0, missed = 0;
        boolean epFlagged = false;
        final double[] seconds = new double[4], falseFullSec = new double[4], longestShort = new double[4];
        final int[] shortEps = new int[4], flaggedEps = new int[4], falseOn = new int[4], trueOn = new int[4];
        final StringBuilder latencies = new StringBuilder();

        /** The truth just reached CAPACITY (a B press). */
        void truthReached(double t) {
            truthFullT = t;
            flagSinceFull = full;
        }

        /** A salvo finished: the track is empty again. */
        void salvoDone() {
            truthFullT = Double.NaN;
            flagSinceFull = false;
        }

        void update(double t, int cond, int reads, ElementCounter.Slot slot, boolean gate, boolean ignoring, int truth, int cs5Held, int counterCount, int beamCount, double wheelPower) {
            gateOk = gate;
            double dt = Double.isNaN(lastT) ? 0.0 : t - lastT;
            lastT = t;
            seconds[cond] += dt;
            if (ignoring && !ignoringPrev && !Double.isNaN(truthFullT) && !flagSinceFull) {
                missed++;
                RunLog.event(String.format(Locale.US, "CS1 FULL NOT SEEN: the truth reached %d at study clock %.3f s and a salvo began %.1f s later, the flag never went up (CS5 colour count %d, counter %d)",
                        ElementCounter.CAPACITY, truthFullT, t - truthFullT, cs5Held, counterCount));
            }
            ignoringPrev = ignoring;
            if (ignoring) {
                if (occ) endEpisode(t, "a salvo began or has just ended", truth);
                lastReads = reads;
                return;
            }
            if (reads != lastReads) {
                lastReads = reads;
                boolean now = slot != ElementCounter.Slot.EMPTY && slot != ElementCounter.Slot.PUSHER_ARM;
                if (now && !occ) {
                    occ = true;
                    occSince = t;
                    epCond = cond;
                    epTruth = truth;
                    epFlagged = false;
                    rejectedLogged = false;
                    gateSince = Double.NaN;
                    confSince = Double.NaN;
                    stretchColoured = false;
                    episodes++;
                    RunLog.event(String.format(Locale.US, "CS1 OCCUPIED #%d at study clock %.3f s: slot %s, truth %d, CS5 colour count %d, counter %d, %s", episodes, t, slot, truth, cs5Held, counterCount, CONDITIONS[cond]));
                } else if (!now && occ) {
                    endEpisode(t, "CS1 read clear", truth);
                }
            }
            // the colour-confirmed flag (CS1 only)
            if (occ && Double.isNaN(confSince) && (slot == ElementCounter.Slot.POLLEN || slot == ElementCounter.Slot.RED_NECTAR || slot == ElementCounter.Slot.BLUE_NECTAR)) {
                confSince = t;
                stretchColoured = true;
            }
            if (occ && !confFull && !Double.isNaN(confSince) && t - confSince >= CS1_FULL_DWELL_SEC) {
                confFull = true;
                boolean realConf = truth >= ElementCounter.CAPACITY;
                if (realConf) confTrueOn++;
                else confFalseOn++;
                RunLog.event(String.format(Locale.US, "CS1 FULL CONF on at study clock %.3f s: %s (truth %d of %d; the first colour read of the stretch was %.1f s ago), %s", t, realConf ? "TRUE" : "FALSE", truth, ElementCounter.CAPACITY, t - confSince, CONDITIONS[cond]));
            }
            if (confFull && truth < ElementCounter.CAPACITY) confFalseSec += dt;
            // the raw flag: CS1 alone, as before; the gated flag: CS1 and the gate sensors together for the dwell
            if (occ && !rawFull && t - occSince >= CS1_FULL_DWELL_SEC) {
                rawFull = true;
                boolean realRaw = truth >= ElementCounter.CAPACITY;
                if (realRaw) rawTrueOn++;
                else rawFalseOn++;
                RunLog.event(String.format(Locale.US, "CS1 FULL RAW on at study clock %.3f s: %s (truth %d of %d), the gate %s (CS1_GATE_MASK %d), %s", t, realRaw ? "TRUE" : "FALSE", truth, ElementCounter.CAPACITY,
                        gateOk ? "open" : "CLOSED", CS1_GATE_MASK, CONDITIONS[cond]));
            }
            if (occ && gateOk) {
                if (Double.isNaN(gateSince)) gateSince = t;
            } else {
                gateSince = Double.NaN;
            }
            boolean flagReady = CS1_GATE_DOWNSTREAM ? (!Double.isNaN(gateSince) && t - gateSince >= CS1_FULL_DWELL_SEC) : (occ && t - occSince >= CS1_FULL_DWELL_SEC);
            if (rawFull && !flagReady && CS1_GATE_DOWNSTREAM && !rejectedLogged && !full) {
                rejectedLogged = true;
                rejected++;
                RunLog.event(String.format(Locale.US, "CS1 FULL REJECTED by the gate at study clock %.3f s: CS1 has read an element for %.1f s but the sensors in mask %d do not agree (truth %d, CS5 colour count %d, counter %d, wheel power %.2f, %s)",
                        t, t - occSince, CS1_GATE_MASK, truth, cs5Held, counterCount, wheelPower, CONDITIONS[cond]));
            }
            if (occ && !full && flagReady) {
                full = true;
                epFlagged = true;
                flagSinceFull = true;
                boolean really = truth >= ElementCounter.CAPACITY;
                String since = "";
                if (really) {
                    trueOn[epCond]++;
                    if (!Double.isNaN(truthFullT)) {
                        double lat = Math.max(0.0, t - truthFullT);
                        since = String.format(Locale.US, ", %.1f s after the fourth element was fed", lat);
                        latencies.append(String.format(Locale.US, " %.1f", lat));
                    }
                } else {
                    falseOn[epCond]++;
                }
                RunLog.event(String.format(Locale.US, "CS1 FULL on at study clock %.3f s: %s (truth %d of %d%s), CS5 colour count %d, counter %d, beam break %d, wheel power %.2f, %s",
                        t, really ? "TRUE" : "FALSE", truth, ElementCounter.CAPACITY, since, cs5Held, counterCount, beamCount, wheelPower, CONDITIONS[cond]));
            }
            if (rawFull && truth < ElementCounter.CAPACITY) rawFalseSec += dt;
            if (full && truth < ElementCounter.CAPACITY) falseFullSec[cond] += dt;
        }

        private void endEpisode(double t, String why, int truth) {
            double len = t - occSince;
            if (epFlagged) flaggedEps[epCond]++;
            else {
                shortEps[epCond]++;
                longestShort[epCond] = Math.max(longestShort[epCond], len);
            }
            RunLog.event(String.format(Locale.US, "CS1 CLEAR #%d after %.2f s (%s): flag %s, truth %d at the start and %d now, %s", episodes, len, why, epFlagged ? "WAS UP" : "never up", epTruth, truth, CONDITIONS[epCond]));
            if (full) {
                full = false;
                RunLog.event(String.format(Locale.US, "CS1 FULL off at study clock %.3f s (%s)", t, why));
            }
            rawFull = false;
            gateSince = Double.NaN;
            if (!stretchColoured) confNeverColoured++;
            confFull = false;
            confSince = Double.NaN;
            occ = false;
        }

        void summarize() {
            for (int c = 0; c < 4; c++) {
                RunLog.event(String.format(Locale.US, "CS1 FULL SUMMARY (%s): %.0f s; CS1 stretches that never raised the flag %d (longest %.2f s); stretches that raised it %d; flag up with fewer than %d really in: %d times, %.1f s; flag up with %d in: %d times",
                        CONDITIONS[c], seconds[c], shortEps[c], longestShort[c], flaggedEps[c], ElementCounter.CAPACITY, falseOn[c], falseFullSec[c], ElementCounter.CAPACITY, trueOn[c]));
            }
            RunLog.event(String.format(Locale.US, "CS1 FULL GATE SUMMARY: gate %s (mask %d); the raw flag (CS1 alone) went up %d times falsely (%.1f s with fewer than %d really in) and %d times truly; the gate rejected %d stretches that never raised the flag",
                    CS1_GATE_DOWNSTREAM ? "ON" : "off", CS1_GATE_MASK, rawFalseOn, rawFalseSec, ElementCounter.CAPACITY, rawTrueOn, rejected));
            RunLog.event(String.format(Locale.US, "CS1 FULL CONF SUMMARY (colour-confirmed, CS1 only): went up %d times falsely (%.1f s with fewer than %d really in) and %d times truly; %d of the %d CS1 stretches never had a P / R / B read (OTHER only)",
                    confFalseOn, confFalseSec, ElementCounter.CAPACITY, confTrueOn, confNeverColoured, episodes));
            RunLog.event(String.format(Locale.US, "CS1 FULL SUMMARY (all): %d stretches in all; full missed (a salvo began with the truth at %d and no flag) %d times; seconds from the fourth element to the flag:%s", episodes, ElementCounter.CAPACITY, missed,
                    latencies.length() == 0 ? " none" : latencies.toString()));
        }
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Intake Count Study", hardwareMap);
        origFeedForward = Flywheel.FEED_FORWARD;
        try {
            runStudy();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (cs5Thread != null) cs5Thread.stop();
            if (feedWheel != null) feedWheel.stop();
            Flywheel.FEED_FORWARD = origFeedForward;   // a static: left changed it would stay changed for the match TeleOp until the app restarts
            RunLog.close();
        }
    }

    private void runStudy() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE);
        mechanisms.setUseLaunchMap(false);
        mechanisms.setSpeedSetByOpMode(true);
        mechanisms.setAutoStopAfterSalvo(false);
        mechanisms.setBlueAlliance(true);
        mechanisms.setOpenCell(HiveTarget.BLUE_REAR);
        mechanisms.setIntakeAlwaysOn(true);
        if (mechanisms.entries != null) mechanisms.entries.disable();   // this opmode reads CS5 on its own thread

        final BeamBreak beam = mechanisms.beamBreak;   // null when switched off or not in the configuration
        feedWheel = mechanisms.feedWheel;   // since 2026-12-05 the mechanisms create and run the wheel with the intake (null when switched off or no servo named 'feedWheel' in the configuration); this opmode only enables / disables it
        final FeedWheel wheel = feedWheel;

        RevColorSensorV3 s5 = hardwareMap.tryGet(RevColorSensorV3.class, "CS5");
        if (s5 == null) {
            telemetry.addLine("CS5 is not a REV Color Sensor V3 in the configuration: nothing to study");
            telemetry.update();
            waitForStart();
            return;
        }
        String rateText = FAST_RATE ? applyFastRate(s5) : "default rate (100 ms)";

        // INIT: the counter reads as in the TeleOp; CS5 is read once per loop (a burst) to show it works
        while (!isStarted() && !isStopRequested()) {
            drive.updatePoseEstimate();
            if (mechanisms.counter != null) mechanisms.counter.update();
            String cs5Now;
            try {
                byte[] d = s5.read(BroadcomColorSensor.Register.MAIN_STATUS, BURST_BYTES);
                cs5Now = String.format(Locale.US, "proximity %d  green %d  blue %d  red %d  ir %d  status 0x%02X", u16(d, 1) & 0x7FF, u16(d, 6), u16(d, 9), u16(d, 12), u16(d, 3), d[0] & 0xFF);
            } catch (Throwable e) {
                cs5Now = "READ FAILED: " + e;
            }
            telemetry.addData("CS5 rate", rateText);
            telemetry.addData("CS5 now", cs5Now);
            telemetry.addData("Counter", mechanisms.counter == null ? "not configured" : mechanisms.counter.isValid() ? "reading   " + mechanisms.counter.stackString() : "NOT READING");
            if (beam == null) {
                telemetry.addData("Beam break", "NOT THERE (switched off, or no digital device named '%s' in the configuration)", BeamBreak.DEVICE_NAME);
            } else {
                telemetry.addData("Beam break (pin)", "%s, so it reads %s (a broken beam is HIGH: %s). Pass a hand through it: it should show BLOCKED only then.", beam.rawState() ? "HIGH" : "LOW",
                        beam.rawState() == BeamBreak.BLOCKED_IS_HIGH ? "BLOCKED" : "clear", BeamBreak.BLOCKED_IS_HIGH);
            }
            telemetry.addData("Feed wheel", wheel == null ? "NOT THERE (switched off, or no continuous-rotation servo named '" + FeedWheel.DEVICE_NAME + "' in the configuration)" : "configured; D-pad left toggles it once running; POWER " + FeedWheel.POWER + ", REVERSED " + FeedWheel.REVERSED);
            telemetry.addData("CS5 thread period", "%.1f ms (CS5_PERIOD_MS in the Dashboard)", CS5_PERIOD_MS);
            telemetry.addLine("Keep the track EMPTY and the arm at HOLD; keep still while the Pinpoint calibrates (the first " + BASELINE_SEC + " s after Start is the CS5 empty baseline). Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        applyStudyFeedForward();
        mechanisms.setManualSetpoint(SETPOINT);
        mechanisms.setSpinRequested(true);
        if (mechanisms.flywheelPosition != null && mechanisms.flywheelPosition.isConfigured()) {
            mechanisms.flywheelPosition.set(POSITION_BY_LOAD ? FlywheelPosition.Element.POLLEN : LAUNCH_AT_NECTAR_POSITION ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);   // by load: each salvo sets its own position, a launch waits until the servo has settled
        }
        RunLog.started();
        RunLog.event("SETUP intake count study (the CS pass study with the beam break): CS5 (nearest the intake) on its own thread, one 15-byte burst read per cycle, period " + CS5_PERIOD_MS + " ms, " + rateText + "; CS1 to CS4 read by the element counter exactly as in the TeleOp (one every "
                + ElementCounter.READ_PERIOD_MS + " ms), the main loop reads no color sensor; loop target " + LOOP_TARGET_MS + " ms, setpoint " + SETPOINT
                + ", flywheel hold power " + String.format(Locale.US, "%.3f", Math.max(0.0, Math.min(origFeedForward, STUDY_FEED_FORWARD_FRACTION * SETPOINT / Flywheel.OPEN_LOOP_TOP_SPEED))) + " (was " + origFeedForward + ")"
                + ", auto clear " + AUTO_CLEAR + " at " + CLEAR_AT_COUNT + ", " + mechanisms.describe()
                + "; feed wheel " + (wheel == null ? "not there" : String.format(Locale.US, "'%s' power %.2f, out fraction %.2f, reversed %s", FeedWheel.DEVICE_NAME, FeedWheel.POWER, FeedWheel.OUT_FRACTION, FeedWheel.REVERSED))
                + "; CS1 full flag dwell " + CS1_FULL_DWELL_SEC + " s, ignored for " + CS1_IGNORE_AFTER_SALVO_SEC + " s after a salvo");
        long originNs = System.nanoTime();
        cs5Thread = new Cs5Thread(s5, originNs);
        final Cs5Thread cs5 = cs5Thread;
        BeamThread beamThr = null;
        if (BEAM_THREAD && beam != null) {
            DigitalChannel beamChannel = hardwareMap.tryGet(DigitalChannel.class, BeamBreak.DEVICE_NAME);
            if (beamChannel != null) beamThr = new BeamThread(beamChannel, hardwareMap);
        }
        final BeamThread bt = beamThr;
        RunLog.event("BEAM THREAD " + (bt != null ? "on: " + bt.how + (BEAM_IN_CS5_THREAD ? ", read in the CS5 thread after each burst" : ", own thread, period " + BEAM_POLL_MS + " ms") : "off (BEAM_THREAD " + BEAM_THREAD + ", beam break " + (beam == null ? "not there" : "there") + ")"));
        final ElementCounter counter = mechanisms.counter;
        StringBuilder cols = new StringBuilder("study_t,cs5_n,cs5f,cs5c,");
        for (int i = 1; i <= ElementCounter.N; i++) cols.append("cs").append(i).append("_alpha,cs").append(i).append("_shift,cs").append(i).append("_dist,cs").append(i).append("_r,cs").append(i).append("_g,cs").append(i).append("_b,");
        cols.append("auto_clear,wheel_pw,cs1_occ,cs1_full,cs1_raw_full,cs1_conf_full,held_truth,cs5_color_held,beam_thr,beam_thr_n,").append(Mechanisms.SAMPLE_COLUMNS);
        RunLog.setSampler(cols.toString(), 1, () -> {
            StringBuilder sb = new StringBuilder(String.format(Locale.US, "%.3f,", sinceStart.seconds()));
            String[] samples = cs5.drain();
            sb.append(cs5.lastDrainCount).append(',').append(samples[0]).append(',').append(samples[1]).append(',');
            for (int i = 0; i < ElementCounter.N; i++) {
                if (counter != null && counter.isValid()) {
                    sb.append(String.format(Locale.US, "%.3f,%.3f,%.1f,%.3f,%.3f,%.3f,", counter.lastAlpha(i), counter.colorShift(i), counter.lastDistCm(i),
                            counter.lastShare(i, 0), counter.lastShare(i, 1), counter.lastShare(i, 2)));
                } else {
                    sb.append(",,,,,,");
                }
            }
            sb.append(AUTO_CLEAR ? 1 : 0).append(',');
            sb.append(String.format(Locale.US, "%.2f,%d,%d,%d,%d,%d,%d,", wheelPw, cs1w.occ ? 1 : 0, cs1w.full ? 1 : 0, cs1w.rawFull ? 1 : 0, cs1w.confFull ? 1 : 0, heldTruth, cs5HeldNow));
            if (bt == null) sb.append(",,");
            else sb.append(bt.blockedNow ? 1 : 0).append(',').append(bt.count).append(',');
            sb.append(mechanisms.sampleRow());
            return sb.toString();
        });

        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime sinceSalvo = new ElapsedTime();
        int fed = 0;
        int cs5Base = 0;   // the CS5 colour-rule count at the last salvo
        boolean wheelOn = true;
        boolean intakeOn = true;
        boolean assessRtPrev = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        double loopSum = 0, loopMax = 0;
        long loops = 0;
        long slowLoops = 0;
        int lastSalvos = 0;
        sinceStart.reset();
        if (bt != null && BEAM_IN_CS5_THREAD) {
            bt.markOrigin();
            beamInCs5 = bt;
        }
        cs5.start();
        if (bt != null && !BEAM_IN_CS5_THREAD) bt.start();
        double lastStatsT = 0.0;
        double windowLoopSum = 0.0, windowLoopMax = 0.0;
        long windowLoops = 0;

        while (opModeIsActive()) {
            loopTimer.reset();
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPose();

            double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale),
                    -gamepad1.right_stick_x * TURN_SCALE * scale));

            if (gamepad1.backWasPressed()) mechanisms.clearPusherStall();
            if (gamepad1.dpadRightWasPressed()) {
                AUTO_CLEAR = !AUTO_CLEAR;
                RunLog.event("AUTO CLEAR " + (AUTO_CLEAR ? "on" : "off"));
            }
            char pressedKind = gamepad1.bWasPressed() ? 'P' : gamepad1.aWasPressed() ? 'R' : gamepad1.xWasPressed() ? 'B' : ' ';
            if (pressedKind != ' ') {
                fed++;
                heldTruth++;
                presses.add(new Press(sinceStart.seconds(), pressedKind));
                if (heldTruth == ElementCounter.CAPACITY) cs1w.truthReached(sinceStart.seconds());
                RunLog.event(String.format(Locale.US, "FED %d (%c) at study clock %.3f s, in the track now (truth) %d (CS5 edges: %s | beam break %s | counter %d | CS1 full flag %s)", fed, pressedKind, sinceStart.seconds(), heldTruth, cs5.countsText(),
                        beam == null ? "-" : beam.count() + (bt == null ? "" : " (thread " + bt.count + ")"), mechanisms.counter != null ? mechanisms.counter.count() : -1, cs1w.full ? "UP" : "down"));
            }
            if (gamepad1.dpadLeftWasPressed()) {
                wheelOn = !wheelOn;
                RunLog.event("FEED WHEEL " + (wheel == null ? "toggle ignored (not there)" : wheelOn ? "enabled" : "disabled") + " by hand (D-pad left)");
            }
            if (gamepad1.leftBumperWasPressed()) {
                intakeOn = !intakeOn;   // 2026-12-03: intake off so an element can be held in front of CS5 and the beam break by hand
                mechanisms.setIntakeAlwaysOn(intakeOn);
                mechanisms.setIntakeRequested(intakeOn);
                RunLog.event("INTAKE " + (intakeOn ? "ON" : "OFF") + " by hand (left bumper)");
            }
            if (gamepad1.dpadUpWasPressed()) SETPOINT += STEP;
            if (gamepad1.dpadDownWasPressed()) SETPOINT = Math.max(0.0, SETPOINT - STEP);
            mechanisms.setManualOuttake(gamepad1.left_trigger > TRIGGER_THRESHOLD);
            if (gamepad1.yWasPressed()) {
                logLoadOrder("by hand", sinceStart.seconds(), counter);
                RunLog.event("SALVO requested by hand");
                setPositionForLoad(mechanisms, "by hand");
                mechanisms.requestLaunch();
                sinceSalvo.reset();
            }
            boolean assessRt = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (assessRt && !assessRtPrev) {
                // THE FEED WHEEL ASSESSMENT (2026-12-05): blocks this loop for about a minute with the robot standing still and the intake and the flywheel off
                if (wheel == null || mechanisms.counter == null) {
                    RunLog.event("WHEEL ASSESS ignored: needs the feed wheel and the element counter");
                } else if (mechanisms.isLaunchBusy()) {
                    RunLog.event("WHEEL ASSESS ignored: a salvo is under way");
                } else {
                    RunLog.event(String.format(Locale.US, "WHEEL ASSESS started by hand (right trigger) at study clock %.3f s; the track should be empty (truth %d)", sinceStart.seconds(), heldTruth));
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0));
                    mechanisms.setIntakeAlwaysOn(false);
                    mechanisms.setIntakeRequested(false);
                    mechanisms.setSpinRequested(false);
                    mechanisms.update(pose);
                    FeedWheelAssessment.run(this, wheel, hardwareMap);
                    mechanisms.setIntakeAlwaysOn(intakeOn);
                    mechanisms.setIntakeRequested(intakeOn);
                    sinceSalvo.reset();   // the CS1 flag is not judged for a moment
                    RunLog.event("WHEEL ASSESS over: the study goes on (intake " + (intakeOn ? "ON" : "OFF") + ")");
                    assessRt = true;      // the press that stopped it must not start it again
                }
            }
            assessRtPrev = assessRt;
            if (AUTO_CLEAR && mechanisms.counter != null && mechanisms.counter.count() >= CLEAR_AT_COUNT && sinceSalvo.seconds() > CLEAR_PAUSE_SEC
                    && !mechanisms.isLaunchBusy()) {
                logLoadOrder("auto clear", sinceStart.seconds(), counter);
                RunLog.event("AUTO CLEAR: the counter reads " + mechanisms.counter.count() + ", firing a salvo");
                setPositionForLoad(mechanisms, "auto clear");
                mechanisms.requestLaunch();
                sinceSalvo.reset();
            }
            if (mechanisms.getSalvosDone() != lastSalvos) {
                lastSalvos = mechanisms.getSalvosDone();
                sinceSalvo.reset();
                heldTruth = 0;   // a salvo empties the track
                salvoDoneT = sinceStart.seconds();
                cs5Base = cs5.ruleCount[1];
                cs1w.salvoDone();
            }

            applyStudyFeedForward();   // follows the D-pad speed changes
            mechanisms.setManualSetpoint(SETPOINT);
            mechanisms.setSpinRequested(true);
            boolean outtakeNow = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            mechanisms.setFeedWheelEnabled(wheelOn);   // D-pad left; Mechanisms.update runs the wheel with the intake
            mechanisms.update(pose);
            if (wheel != null) wheelPw = wheel.power();
            cs5HeldNow = cs5.ruleCount[1] - cs5Base;
            reconcile(sinceStart.seconds());
            if (bt != null) bt.drainToLog();
            if (counter != null && counter.isValid()) {
                boolean driving = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > DRIVING_STICK || Math.abs(gamepad1.right_stick_x) > DRIVING_STICK;
                int cond = (wheelPw != 0.0 ? 2 : 0) + (driving ? 1 : 0);
                boolean ignoring = mechanisms.isLaunchBusy() || sinceSalvo.seconds() < CS1_IGNORE_AFTER_SALVO_SEC;
                boolean gate = true;
                for (int g = 0; g < ElementCounter.N; g++) {
                    if ((CS1_GATE_MASK & (1 << g)) == 0) continue;
                    ElementCounter.Slot gs = counter.slot(g);
                    if (gs == ElementCounter.Slot.EMPTY || gs == ElementCounter.Slot.PUSHER_ARM) gate = false;
                }
                cs1w.update(sinceStart.seconds(), cond, counter.readCount(0), counter.slot(0), gate, ignoring, heldTruth, cs5HeldNow, counter.count(), beam == null ? -1 : beam.count(), wheelPw);
            }

            telemetry.addData("Elements fed (B pollen, A red nectar, X blue nectar)", fed);
            telemetry.addData("Kinds so far (true vs CS5)", String.format(Locale.US, "P %d/%d/%d/%d  R %d/%d/%d/%d  B %d/%d/%d/%d (CS5 said P/R/B/?), extra %d, missed %d", confusion[0][0], confusion[0][1], confusion[0][2], confusion[0][3], confusion[1][0], confusion[1][1], confusion[1][2], confusion[1][3], confusion[2][0], confusion[2][1], confusion[2][2], confusion[2][3], extraEntries, missedPresses));
            telemetry.addData("In the track (truth: B since the last salvo)", heldTruth);
            telemetry.addData("CS1 full flag", "%s (CS1 %s; dwell %.1f s; gate %s mask %d, %s; raw %s) | CS5 colour count since the salvo %d | counter %d", cs1w.full ? "UP" : "down", cs1w.occ ? "reads an element" : "clear", CS1_FULL_DWELL_SEC,
                    CS1_GATE_DOWNSTREAM ? "ON" : "off", CS1_GATE_MASK, cs1w.gateOk ? "open" : "closed", cs1w.rawFull ? "UP" : "down", cs5HeldNow,
                    counter != null ? counter.count() : -1);
            telemetry.addData("Feed wheel (D-pad left)", wheel == null ? "not there" : String.format(Locale.US, "%s, power now %.2f", wheelOn ? "enabled" : "DISABLED", wheelPw));
            telemetry.addData("CS5 edges", cs5.countsText());
            telemetry.addData("Beam break count", beam == null ? "-" : String.valueOf(beam.count()));
            if (beam != null) telemetry.addData("Beam break", "%s now, shortest block %s ms", beam.isBlocked() ? "BLOCKED" : "clear",
                    Double.isNaN(beam.shortestBlockedMs()) ? "-" : String.format(Locale.US, "%.0f", beam.shortestBlockedMs()));
            telemetry.addData("CS5 (latest sample)", cs5.colorText.isEmpty() ? "-" : cs5.colorText);
            telemetry.addData("CS5 thread", "%d samples; %s", cs5.head, cs5.runStats());
            telemetry.addData("Loop", "%.1f ms mean, %.0f ms max, %d over 80 ms (target %.0f)", loops > 0 ? loopSum / loops : 0.0, loopMax, slowLoops, LOOP_TARGET_MS);
            telemetry.addData("Counter", "%d held, salvos %d, setpoint %.0f", mechanisms.counter != null ? mechanisms.counter.count() : -1,
                    mechanisms.getSalvosDone(), SETPOINT);
            telemetry.addData("Intake (left bumper)", intakeOn ? "ON" : "OFF: hold an element in front of CS5 / the beam break by hand");
            telemetry.addData("Auto clear", "%s at %d", AUTO_CLEAR ? "ON" : "off", CLEAR_AT_COUNT);
            mechanisms.log(telemetry);
            telemetry.addLine("Keep the track EMPTY at Start (the first second is the CS5 empty level). Y salvo, D-pad right auto clear, LB intake on/off, B pollen / A red nectar / X blue nectar = one element fed, D-pad left feed wheel, D-pad up/down speed, LT outtake, RT feed wheel assessment (track empty), Back clear fault");
            telemetry.update();

            if (sinceStart.seconds() - lastStatsT >= FAST_STATS_SEC) {
                lastStatsT = sinceStart.seconds();
                RunLog.event(String.format(Locale.US, "CS5 THREAD: %s | main loop in this window: %.1f ms mean, %.0f ms max over %d loops", cs5.windowStats(),
                        windowLoops > 0 ? windowLoopSum / windowLoops : 0.0, windowLoopMax, windowLoops));
                if (bt != null) RunLog.event("BEAM THREAD (the run so far): " + bt.stats());
                windowLoopSum = 0.0;
                windowLoopMax = 0.0;
                windowLoops = 0;
            }
            // pad the loop to the emulated match loop time
            while (LOOP_TARGET_MS > 0 && loopTimer.milliseconds() < LOOP_TARGET_MS && opModeIsActive()) sleep(1);
            double lastLoopTime = loopTimer.milliseconds();
            loopSum += lastLoopTime;
            loopMax = Math.max(loopMax, lastLoopTime);
            windowLoopSum += lastLoopTime;
            windowLoopMax = Math.max(windowLoopMax, lastLoopTime);
            windowLoops++;
            if (lastLoopTime > 80.0) slowLoops++;
            loops++;
            RunLog.tick();
        }
        cs5.stop();
        if (bt != null) {
            bt.stop();
            bt.drainToLog();
            RunLog.event("BEAM THREAD SUMMARY: " + bt.stats());
        }
        if (wheel != null) wheel.stop();
        cs1w.summarize();
        summarizeKinds();
        RunLog.event("CS5 THREAD SUMMARY: " + cs5.runStats());
        RunLog.event(String.format(Locale.US, "BEAM COUNTS: fed %d, beam break read once per loop %s, beam thread %s, CS5 colour edges %d", fed, beam == null ? "-" : String.valueOf(beam.count()), bt == null ? "-" : String.valueOf(bt.count), cs5.ruleCount[1]));
        RunLog.event(String.format(Locale.US, "COUNT SUMMARY: fed (B) %d, CS5 edges (%s), beam break %s (shortest block %s ms)", fed, cs5.countsText(), beam == null ? "not there" : String.valueOf(beam.count()),
                beam == null || Double.isNaN(beam.shortestBlockedMs()) ? "-" : String.format(Locale.US, "%.0f", beam.shortestBlockedMs())));
        RunLog.event(String.format(Locale.US, "CS PASS SUMMARY: loop %.1f ms mean, %.0f ms max over %d loops (%d over 80 ms), CS5 period %.1f ms; counter %d, salvos %d, elements fed (B) %d", loops > 0 ? loopSum / loops : 0.0, loopMax, loops,
                slowLoops, CS5_PERIOD_MS, mechanisms.counter != null ? mechanisms.counter.count() : -1, mechanisms.getSalvosDone(), fed));
        drive.stop();
        mechanisms.setIntakeAlwaysOn(false);
        mechanisms.setIntakeRequested(false);
        mechanisms.setManualOuttake(false);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }
}
