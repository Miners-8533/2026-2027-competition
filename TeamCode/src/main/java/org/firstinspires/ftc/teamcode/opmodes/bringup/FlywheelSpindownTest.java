package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * FLYWHEEL SPINDOWN TEST (2026-12-12, user, States; built, NOT run): how fast the launcher flywheel slows down under each way of slowing it, to decide how hard to slow it when it is
 * above its speed band. FULLY AUTOMATIC after Start, under 2 minutes (the expected time is shown at INIT; TOTAL_MAX_SEC ends it). The TRACK MUST BE EMPTY; keep clear of the launcher.
 *
 * Like the Flywheel Characterization the opmode drives the flywheel motor ITSELF (no Flywheel class, no control law) and reads the encoder COUNT with the time of that read every loop.
 *
 * TRIALS: every START_SPEEDS speed x every mode x REPEATS. The order is mirrored (the second repeat runs the first one backwards), so a battery that drifts down is spread evenly over the modes.
 *   FLOAT_ZERO   power 0, zero-power behaviour FLOAT (free coast; measured before at about 178 ticks/s per s)
 *   BRAKE_ZERO   power 0, zero-power behaviour BRAKE (the motor leads shorted; the model says about 500 to 530)
 *   DRIVEN_LOW   the model's power for (start - DROP) at the live battery: the wheel keeps being driven, as today's law does above the band (the baseline)
 *   REVERSE_10   power -0.10
 *   REVERSE_20   power -0.20 (the model says about 690; the model was fitted with forward power only)
 * One trial: SPINUP (full power below the start speed less NEAR_BAND, then the model's power + KP x error), STEADY (within STEADY_BAND of the start speed for STEADY_SEC, at most
 * STEADY_MAX_SEC), DECEL (the mode, until the speed is DROP below the start speed or TRIAL_MAX_SEC), RECOVER (RECOVER_SEC at the model's power for start - DROP: how far the wheel
 * goes on below the target after the mode ended), then the next trial's spin-up.
 *
 * SAFETY: gamepad 1 B (or Stop) aborts at any time (power 0, FLOAT). A DECEL ends at once (power 0, FLOAT, line SPINDOWN HARD STOP) when the speed is below MIN_REVERSE_SPEED or the
 * motor current is above MAX_AMPS, and that mode's later trials are skipped. A reverse power is never written below MIN_REVERSE_SPEED. The opmode always ends with power 0 and FLOAT.
 *
 * Log: kind BRINGUP, "Flywheel Spindown Test"; a row every loop: t_rd (the encoder read's time), ticks, speed (the counts over SPEED_WINDOW_SEC), hub_v (the hub's own velocity), power,
 * zpb (F / B), bat_v, fly_amps, trial, mode, start, phase, rd_ms. Lines: SPINDOWN SETUP, SPINDOWN TRIAL (one per trial: the fitted deceleration, the times to -50 / -100 / -150, the peak
 * current, the battery, the model's prediction, the undershoot), SPINDOWN HARD STOP, SPINDOWN ABORT, SPINDOWN SUMMARY (one per mode and start speed), SPINDOWN END.
 *
 * The fit: the counts from PRE_FIT_SEC before the mode to its end against a constant speed that starts to fall at a constant rate when the mode is written (least squares on the counts,
 * so no speed has to be differenced). The times to -50 / -100 / -150 are read from the count speed over DECEL_WINDOW_SEC, against the steady speed just before the mode.
 */
@Config
@Disabled   // ran 2026-12-12 16:41 (all 20 trials, 36 s): hidden again for the States opmode list (user)
@TeleOp(name = "Flywheel Spindown Test", group = "Bringup")
public class FlywheelSpindownTest extends LinearOpMode {

    /** The start speeds, ticks/s. */
    public static String START_SPEEDS = "1400,1550";
    public static int REPEATS = 2;
    /** A DECEL ends when the speed is this far below the start speed (ticks/s), or after TRIAL_MAX_SEC. */
    public static double DROP = 150.0, TRIAL_MAX_SEC = 1.5;
    /** Past this the test stops (a DECEL that has begun is finished first). */
    public static double TOTAL_MAX_SEC = 110.0;
    /** Steady: the speed (over STEADY_WINDOW_SEC) within STEADY_BAND of the start speed for STEADY_SEC; after STEADY_MAX_SEC the trial goes on anyway (logged). */
    public static double STEADY_BAND = 15.0, STEADY_SEC = 0.4, STEADY_MAX_SEC = 3.0;
    /** The spin-up: full power (MAX_POWER) until NEAR_BAND below the start speed, then the model's power + KP x (start - speed). No arrival within SPINUP_MAX_SEC ends the test. */
    public static double NEAR_BAND = 60.0, KP = 0.004, MAX_POWER = 1.0, SPINUP_MAX_SEC = 6.0;
    /** The reverse powers. RUN_REVERSE false leaves both reverse modes out. */
    public static double REVERSE_10_POWER = -0.10, REVERSE_20_POWER = -0.20;
    public static boolean RUN_REVERSE = true;
    /** The hard stop of a DECEL: the speed below this (ticks/s) or the motor current above this (A). */
    public static double MIN_REVERSE_SPEED = 300.0, MAX_AMPS = 9.0;
    /** After the mode: this long at the model's power for (start - DROP); the lowest speed in it gives the undershoot. */
    public static double RECOVER_SEC = 0.25;
    /** The windows of the count-based speeds: the logged one, the spin-up loop's, the steady check's, the DECEL's end and times. The fit takes PRE_FIT_SEC of steady counts before the mode. */
    public static double SPEED_WINDOW_SEC = 0.040, CONTROL_WINDOW_SEC = 0.10, STEADY_WINDOW_SEC = 0.20, DECEL_WINDOW_SEC = 0.060, PRE_FIT_SEC = 0.30;
    /** The free coast measured before (ticks/s per s): the "prediction" of FLOAT_ZERO, which the model does not cover. */
    public static double FLOAT_MEASURED_DECEL = 178.0;
    public static double TELEMETRY_SEC = 0.2;

    private enum Mode { FLOAT_ZERO, BRAKE_ZERO, DRIVEN_LOW, REVERSE_10, REVERSE_20 }

    private enum Phase { SPINUP, STEADY, DECEL, RECOVER, DONE }

    private static final double[] DROPS = {50.0, 100.0, 150.0};

    private DcMotorEx motor;
    private VoltageSensor battery;

    // the newest reads
    private int ticks;
    private double readT, readMs, batV = 12.0, amps = Double.NaN, hubV = Double.NaN, speedNow = 0.0;
    private double power = 0.0, lastWritten = Double.NaN;
    private DcMotor.ZeroPowerBehavior zpb = DcMotor.ZeroPowerBehavior.FLOAT;
    // speed from the counts: a ring of (time, count)
    private final double[] ringT = new double[1024];
    private final int[] ringC = new int[1024];
    private int ringN = 0, ringHead = 0;

    // the trial list and the results
    private double[] speeds;
    private int[] trialSpeed;
    private Mode[] trialMode;
    private int nTrials = 0, trial = 0, done = 0;
    private final boolean[] modeOff = new boolean[Mode.values().length];
    private double[] rDecel, rUnder, rPeak, rModel;
    private double[][] rTimes;
    private boolean[] rDone;

    // the running trial
    private Phase phase = Phase.SPINUP;
    private Mode mode = Mode.FLOAT_ZERO;
    private double startSpeed = 0.0, steadySince = Double.NaN;
    private double v0, batAtStart, batLow, peakAmps, decelPower, tDecel, tEnd, minAfter;
    private boolean wasSteady;
    private DcMotor.ZeroPowerBehavior decelZpb = DcMotor.ZeroPowerBehavior.FLOAT;
    private String endedBy = "", lastLine = "", endReason = "";
    private final ElapsedTime phaseClock = new ElapsedTime(), runClock = new ElapsedTime();
    private final List<String> summary = new ArrayList<>();

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Flywheel Spindown Test", hardwareMap);
        try {
            run();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            if (motor != null) {
                try {
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                } catch (RuntimeException ignored) {
                }
                try {
                    motor.setPower(0.0);
                } catch (RuntimeException ignored) {
                }
            }
            RunLog.close();
        }
    }

    private void run() {
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        motor = hardwareMap.get(DcMotorEx.class, "fly_motor_enc");
        motor.setDirection(profile.flywheelDirection);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        speeds = parse(START_SPEEDS);
        buildTrials();

        while (!isStarted() && !isStopRequested()) {
            readBattery();
            telemetry.addLine("FLYWHEEL SPINDOWN TEST: track EMPTY, keep clear of the launcher; press START");
            telemetry.addLine("It runs by itself (no buttons). Gamepad 1 B or Stop aborts: power 0, FLOAT.");
            telemetry.addData("Trials", String.format(Locale.US, "%d (%d speeds x %d modes x %d)", nTrials, speeds.length, modeCount(), Math.max(1, REPEATS)));
            telemetry.addData("Expected", String.format(Locale.US, "about %.0f s at %.2f V (limit %.0f s)", estimateSec(batV), batV, TOTAL_MAX_SEC));
            telemetry.addData("Battery", battery == null ? "NO voltage sensor (12.0 V assumed)" : String.format(Locale.US, "%.2f V", batV));
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        RunLog.started();
        RunLog.setSampler("t_rd,ticks,speed,hub_v,power,zpb,bat_v,fly_amps,trial,mode,start,phase,rd_ms", 50, () -> String.format(Locale.US,
                "%.4f,%d,%.1f,%s,%.3f,%s,%.3f,%s,%d,%s,%.0f,%s,%.2f", readT, ticks, speedNow, Double.isNaN(hubV) ? "" : String.format(Locale.US, "%.0f", hubV), power,
                zpb == DcMotor.ZeroPowerBehavior.BRAKE ? "B" : "F", batV, Double.isNaN(amps) ? "" : String.format(Locale.US, "%.2f", amps),
                phase == Phase.DONE ? 0 : trial + 1, phase == Phase.DONE ? "-" : mode.toString(), startSpeed, phase, readMs));
        RunLog.event(String.format(Locale.US, "SPINDOWN SETUP: %d trials (speeds %s x %d modes x %d repeats, mirrored order), drop %.0f ticks/s or %.1f s, steady +-%.0f for %.1f s (at most %.1f s), "
                        + "spin-up near band %.0f, KP %.4f, max power %.2f; reverse %.2f and %.2f (%s); hard stop below %.0f ticks/s or above %.1f A; recover %.2f s; total limit %.0f s, expected %.0f s at %.2f V; "
                        + "model kV %.1f, dead %.2f V, tau %.2f s; float measured %.0f ticks/s per s; flywheel ENCODER_SIGN %.0f",
                nTrials, START_SPEEDS, modeCount(), Math.max(1, REPEATS), DROP, TRIAL_MAX_SEC, STEADY_BAND, STEADY_SEC, STEADY_MAX_SEC, NEAR_BAND, KP, MAX_POWER, REVERSE_10_POWER, REVERSE_20_POWER,
                RUN_REVERSE ? "on" : "OFF", MIN_REVERSE_SPEED, MAX_AMPS, RECOVER_SEC, TOTAL_MAX_SEC, estimateSec(batV), batV, Flywheel.V2_KV, Flywheel.V2_DEAD_VOLTS, Flywheel.V2_TAU_SEC,
                FLOAT_MEASURED_DECEL, Flywheel.ENCODER_SIGN));
        RunLog.setBurst(true);
        ElapsedTime telemetryClock = new ElapsedTime();
        runClock.reset();
        trial = 0;
        startTrial();

        while (opModeIsActive()) {
            readAll();
            speedNow = speedOver(SPEED_WINDOW_SEC);
            double ctl = speedOver(CONTROL_WINDOW_SEC), dsp = speedOver(DECEL_WINDOW_SEC);

            if (phase != Phase.DONE && gamepad1.b) {
                stopWheel();
                RunLog.event(String.format(Locale.US, "SPINDOWN ABORT (B) in trial %d mode %s phase %s at %.0f ticks/s: power 0, FLOAT", trial + 1, mode, phase, ctl));
                finish("aborted with B");
            }

            switch (phase) {
                case SPINUP:
                case STEADY: {
                    if (runClock.seconds() > TOTAL_MAX_SEC) {
                        stopWheel();
                        RunLog.event(String.format(Locale.US, "SPINDOWN TIME LIMIT: %.1f s passed before trial %d began its mode: power 0, FLOAT", runClock.seconds(), trial + 1));
                        finish("the time limit");
                        break;
                    }
                    double want = ctl < startSpeed - NEAR_BAND ? MAX_POWER : modelPower(startSpeed) + KP * (startSpeed - ctl);
                    setWheel(Math.max(0.0, Math.min(MAX_POWER, want)), DcMotor.ZeroPowerBehavior.FLOAT, ctl);
                    if (phase == Phase.SPINUP) {
                        if (Math.abs(ctl - startSpeed) <= NEAR_BAND) {
                            phase = Phase.STEADY;
                            phaseClock.reset();
                            steadySince = Double.NaN;
                        } else if ((phaseClock.seconds() > 1.5 && ctl < 100.0 && power > 0.5) || phaseClock.seconds() > SPINUP_MAX_SEC) {
                            stopWheel();
                            RunLog.event(String.format(Locale.US, "SPINDOWN ABORT: trial %d did not reach %.0f ticks/s (%.0f after %.1f s; the encoder?): power 0, FLOAT", trial + 1, startSpeed, ctl, phaseClock.seconds()));
                            finish("no spin-up");
                        }
                    } else {
                        double st = speedOver(STEADY_WINDOW_SEC);
                        boolean in = Math.abs(st - startSpeed) <= STEADY_BAND;
                        if (!in) steadySince = Double.NaN;
                        else if (Double.isNaN(steadySince)) steadySince = phaseClock.seconds();
                        boolean steady = in && phaseClock.seconds() - steadySince >= STEADY_SEC;
                        if (steady || phaseClock.seconds() >= STEADY_MAX_SEC) beginDecel(st, steady, ctl);
                    }
                    break;
                }
                case DECEL: {
                    if (!Double.isNaN(amps)) peakAmps = Math.max(peakAmps, Math.abs(amps));
                    batLow = Math.min(batLow, batV);
                    String hard = dsp < MIN_REVERSE_SPEED ? String.format(Locale.US, "speed %.0f below %.0f ticks/s", dsp, MIN_REVERSE_SPEED)
                            : !Double.isNaN(amps) && Math.abs(amps) > MAX_AMPS ? String.format(Locale.US, "current %.2f above %.1f A", Math.abs(amps), MAX_AMPS) : null;
                    if (hard != null) {
                        stopWheel();
                        tEnd = clock();
                        modeOff[mode.ordinal()] = true;
                        RunLog.event(String.format(Locale.US, "SPINDOWN HARD STOP trial %d mode %s from %.0f after %.2f s: %s; power 0, FLOAT; this mode's later trials are skipped",
                                trial + 1, mode, startSpeed, phaseClock.seconds(), hard));
                        endedBy = "HARD STOP (" + hard + ")";
                        minAfter = Double.NaN;
                        finishTrial();
                        nextTrial();
                    } else if (dsp <= startSpeed - DROP || phaseClock.seconds() >= TRIAL_MAX_SEC) {
                        endedBy = dsp <= startSpeed - DROP ? "the drop" : "the time limit";
                        setWheel(recoverPower(), DcMotor.ZeroPowerBehavior.FLOAT, dsp);
                        tEnd = clock();
                        minAfter = dsp;
                        phase = Phase.RECOVER;
                        phaseClock.reset();
                    } else {
                        setWheel(decelPower, decelZpb, dsp);
                    }
                    break;
                }
                case RECOVER: {
                    minAfter = Math.min(minAfter, dsp);
                    setWheel(recoverPower(), DcMotor.ZeroPowerBehavior.FLOAT, dsp);
                    if (phaseClock.seconds() >= RECOVER_SEC) {
                        finishTrial();
                        nextTrial();
                    }
                    break;
                }
                default:
                    break;
            }
            RunLog.tick();

            if (telemetryClock.seconds() >= TELEMETRY_SEC) {
                telemetryClock.reset();
                if (phase == Phase.DONE) {
                    telemetry.addLine("SPINDOWN DONE (" + endReason + "): wheel off. Press Stop.");
                    for (String s : summary) telemetry.addLine(s);
                } else {
                    telemetry.addLine("SPINDOWN TEST running: KEEP CLEAR. B aborts.");
                    telemetry.addData("Trial", String.format(Locale.US, "%d of %d   %s from %.0f   %s", trial + 1, nTrials, mode, startSpeed, phase));
                    telemetry.addData("Wheel", String.format(Locale.US, "%.0f ticks/s, power %.3f %s, %.2f V, %s A", ctl, power, zpb, batV, fmt(amps, "%.1f")));
                    telemetry.addData("Elapsed", String.format(Locale.US, "%.0f s (limit %.0f s)", runClock.seconds(), TOTAL_MAX_SEC));
                    if (!lastLine.isEmpty()) telemetry.addLine(lastLine);
                }
                telemetry.update();
            }
        }
        if (phase != Phase.DONE) {
            stopWheel();
            RunLog.event(String.format(Locale.US, "SPINDOWN ABORT (Stop) in trial %d mode %s phase %s: power 0, FLOAT", trial + 1, mode, phase));
            finish("stopped");
        }
    }

    // ---- the trials ----

    private int modeCount() {
        return RUN_REVERSE ? Mode.values().length : Mode.values().length - 2;
    }

    /** Repeat 1: every speed, every mode, in order; repeat 2: the same backwards; and so on (a mirrored order spreads a drifting battery evenly). */
    private void buildTrials() {
        int modes = modeCount(), per = speeds.length * modes, reps = Math.max(1, REPEATS);
        nTrials = per * reps;
        trialSpeed = new int[nTrials];
        trialMode = new Mode[nTrials];
        for (int r = 0; r < reps; r++) {
            for (int k = 0; k < per; k++) {
                int kk = r % 2 == 0 ? k : per - 1 - k;
                trialSpeed[r * per + k] = kk / modes;
                trialMode[r * per + k] = Mode.values()[kk % modes];
            }
        }
        rDecel = new double[nTrials];
        rUnder = new double[nTrials];
        rPeak = new double[nTrials];
        rModel = new double[nTrials];
        rTimes = new double[nTrials][DROPS.length];
        rDone = new boolean[nTrials];
    }

    private void startTrial() {
        mode = trialMode[trial];
        startSpeed = speeds[trialSpeed[trial]];
        phase = Phase.SPINUP;
        phaseClock.reset();
        steadySince = Double.NaN;
    }

    private void nextTrial() {
        trial++;
        while (trial < nTrials && modeOff[trialMode[trial].ordinal()]) {
            RunLog.event(String.format(Locale.US, "SPINDOWN TRIAL %d mode %s from %.0f skipped: the mode had a hard stop", trial + 1, trialMode[trial], speeds[trialSpeed[trial]]));
            trial++;
        }
        if (trial >= nTrials) {
            trial = nTrials - 1;
            finish("all trials done");
            return;
        }
        startTrial();
    }

    private void beginDecel(double steadySpeed, boolean steady, double ctl) {
        v0 = steadySpeed;
        wasSteady = steady;
        batAtStart = batLow = batV;
        peakAmps = 0.0;
        decelZpb = mode == Mode.BRAKE_ZERO ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        decelPower = modePower(mode, startSpeed, batV);
        setWheel(decelPower, decelZpb, ctl);
        tDecel = clock();
        phase = Phase.DECEL;
        phaseClock.reset();
    }

    /** The power a mode writes (the reverse powers kept within -1..0, the driven one within 0..MAX_POWER). */
    private static double modePower(Mode m, double start, double volts) {
        switch (m) {
            case DRIVEN_LOW:
                return modelPower(start - DROP, volts);
            case REVERSE_10:
                return Math.max(-1.0, Math.min(0.0, REVERSE_10_POWER));
            case REVERSE_20:
                return Math.max(-1.0, Math.min(0.0, REVERSE_20_POWER));
            default:
                return 0.0;
        }
    }

    private double recoverPower() {
        return modelPower(startSpeed - DROP);
    }

    private double modelPower(double speed) {
        return modelPower(speed, batV);
    }

    /** The model's steady power for a speed: (speed / kV + dead volts) / battery, within 0..MAX_POWER. */
    private static double modelPower(double speed, double volts) {
        return Math.max(0.0, Math.min(Math.min(1.0, MAX_POWER), (speed / Flywheel.V2_KV + Flywheel.V2_DEAD_VOLTS) / Math.max(6.0, volts)));
    }

    /**
     * The model's answer for a mode: {mean deceleration to the target (ticks/s per s), the time it takes (s, at most TRIAL_MAX_SEC), the speed at that time}.
     * v_ss = kV x (power x volts - dead), dv/dt = (v_ss - v) / tau; FLOAT_ZERO is the measured free coast instead.
     */
    private static double[] model(Mode m, double from, double target, double p, double volts) {
        double t, end;
        if (from <= target) return new double[]{Double.NaN, 0.0, from};
        if (m == Mode.FLOAT_ZERO) {
            t = Math.min(TRIAL_MAX_SEC, (from - target) / Math.max(1.0, FLOAT_MEASURED_DECEL));
            end = from - FLOAT_MEASURED_DECEL * t;
        } else {
            double tau = Math.max(0.1, Flywheel.V2_TAU_SEC), vss = Flywheel.V2_KV * (p * volts - Flywheel.V2_DEAD_VOLTS);
            t = vss >= target - 1.0 ? TRIAL_MAX_SEC : Math.min(TRIAL_MAX_SEC, tau * Math.log((from - vss) / (target - vss)));
            end = vss + (from - vss) * Math.exp(-t / tau);
        }
        return new double[]{t > 0.0 ? (from - end) / t : Double.NaN, t, end};
    }

    /** The expected length of the whole run at this battery, from the model (spin-ups at full power, the steady waits, the modes, the recovers). */
    private double estimateSec(double volts) {
        double tau = Math.max(0.1, Flywheel.V2_TAU_SEC), full = Flywheel.V2_KV * (volts * Math.min(1.0, MAX_POWER) - Flywheel.V2_DEAD_VOLTS), at = 0.0, total = 0.0;
        for (int i = 0; i < nTrials; i++) {
            double s = speeds[trialSpeed[i]], to = s - NEAR_BAND;
            if (to > at) total += full > to + 50.0 ? tau * Math.log((full - at) / (full - to)) : SPINUP_MAX_SEC;
            total += 0.6 + STEADY_SEC + STEADY_WINDOW_SEC;   // the last NEAR_BAND under the P term, then the steady wait
            double[] m = model(trialMode[i], s, s - DROP, modePower(trialMode[i], s, volts), volts);
            total += m[1] + RECOVER_SEC;
            at = m[2];
        }
        return total;
    }

    /** The trial's numbers from the ring's counts (the class note: the fit and the times), its SPINDOWN TRIAL line, and its place in the results. */
    private void finishTrial() {
        // the counts from PRE_FIT_SEC before the mode to its end, oldest first
        int n = 0;
        for (int k = 0; k < ringN; k++) {
            double t = ringT[(ringHead - k + ringT.length) % ringT.length];
            if (t > tEnd) continue;
            if (t < tDecel - PRE_FIT_SEC) break;
            n++;
        }
        int skip = 0;
        while (skip < ringN && ringT[(ringHead - skip + ringT.length) % ringT.length] > tEnd) skip++;
        double[] ts = new double[n];
        double[] cs = new double[n];
        for (int k = 0; k < n; k++) {
            int i = (ringHead - skip - (n - 1 - k) + 2 * ringT.length) % ringT.length;
            ts[k] = ringT[i] - tDecel;
            cs[k] = ringC[i] - ringC[(ringHead - skip - (n - 1) + 2 * ringT.length) % ringT.length];
        }
        // least squares: counts = c + v x t - a/2 x max(t, 0)^2
        double decel = Double.NaN, fitV = Double.NaN;
        int inMode = 0;
        double[][] a = new double[3][4];
        for (int k = 0; k < n; k++) {
            double tp = Math.max(0.0, ts[k]);
            if (ts[k] > 0.0) inMode++;
            double[] f = {1.0, ts[k], -0.5 * tp * tp};
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) a[r][c] += f[r] * f[c];
                a[r][3] += f[r] * cs[k];
            }
        }
        if (inMode >= 5 && n - inMode >= 3) {
            double[] x = solve3(a);
            if (x != null) {
                fitV = x[1];
                decel = x[2];
            }
        }
        // the times to -50 / -100 / -150 below the steady speed, from the count speed over DECEL_WINDOW_SEC (placed at the window's middle)
        double[] times = new double[DROPS.length];
        for (int d = 0; d < DROPS.length; d++) times[d] = Double.NaN;
        double prevT = Double.NaN, prevS = Double.NaN;
        for (int k = 0; k < n; k++) {
            if (ts[k] <= 0.0) continue;
            int j = k - 1;
            while (j > 0 && ts[k] - ts[j] < DECEL_WINDOW_SEC) j--;
            if (j < 0 || ts[k] - ts[j] <= 0.0) continue;
            double sp = (cs[k] - cs[j]) / (ts[k] - ts[j]), tm = Math.max(0.0, 0.5 * (ts[k] + ts[j]));
            for (int d = 0; d < DROPS.length; d++) {
                double thr = v0 - DROPS[d];
                if (!Double.isNaN(times[d]) || sp > thr) continue;
                times[d] = !Double.isNaN(prevS) && prevS > thr ? prevT + (prevS - thr) / (prevS - sp) * (tm - prevT) : tm;
            }
            prevT = tm;
            prevS = sp;
        }
        double target = startSpeed - DROP, len = tEnd - tDecel;
        double under = Double.isNaN(minAfter) ? Double.NaN : Math.max(0.0, target - minAfter);
        double predicted = model(mode, v0, v0 - DROP, decelPower, batAtStart)[0];
        rDecel[trial] = decel;
        rUnder[trial] = under;
        rPeak[trial] = peakAmps;
        rModel[trial] = predicted;
        rTimes[trial] = times;
        rDone[trial] = true;
        done++;
        RunLog.event(String.format(Locale.US, "SPINDOWN TRIAL %d mode %s from %.0f: decel %s ticks/s per s (fit over the %.2f s decel window, %d reads, fit start speed %s), time to -50/-100/-150 = %s/%s/%s s, "
                        + "peak amps %.2f, battery %.2f V (lowest %.2f), model prediction %s ticks/s per s, undershoot %s ticks/s below the target %.0f after the mode ended (lowest %s in %.2f s); "
                        + "power %.3f %s, steady speed %.1f%s, ended by %s",
                trial + 1, mode, startSpeed, fmt(decel, "%.0f"), len, inMode, fmt(fitV, "%.1f"), fmt(times[0], "%.3f"), fmt(times[1], "%.3f"), fmt(times[2], "%.3f"),
                peakAmps, batAtStart, batLow, fmt(predicted, "%.0f"), fmt(under, "%.0f"), target, fmt(minAfter, "%.0f"), RECOVER_SEC,
                decelPower, decelZpb, v0, wasSteady ? "" : " (NOT steady after " + STEADY_MAX_SEC + " s)", endedBy));
        lastLine = String.format(Locale.US, "Last: %s from %.0f: %s ticks/s per s (model %s), %.1f A", mode, startSpeed, fmt(decel, "%.0f"), fmt(predicted, "%.0f"), peakAmps);
    }

    /** The end: power 0 and FLOAT, the SPINDOWN SUMMARY lines (one per mode and start speed) and SPINDOWN END. */
    private void finish(String reason) {
        stopWheel();
        phase = Phase.DONE;
        endReason = reason;
        summary.clear();
        for (int s = 0; s < speeds.length; s++) {
            for (Mode m : Mode.values()) {
                int n = 0;
                double peak = 0.0;
                double[] sum = new double[3 + DROPS.length];   // decel, model, undershoot, the times
                int[] cnt = new int[3 + DROPS.length];
                for (int i = 0; i < nTrials; i++) {
                    if (!rDone[i] || trialSpeed[i] != s || trialMode[i] != m) continue;
                    n++;
                    peak = Math.max(peak, rPeak[i]);
                    double[] v = {rDecel[i], rModel[i], rUnder[i], rTimes[i][0], rTimes[i][1], rTimes[i][2]};
                    for (int k = 0; k < v.length; k++) {
                        if (Double.isNaN(v[k])) continue;
                        sum[k] += v[k];
                        cnt[k]++;
                    }
                }
                if (n == 0) continue;
                double[] mean = new double[sum.length];
                for (int k = 0; k < sum.length; k++) mean[k] = cnt[k] > 0 ? sum[k] / cnt[k] : Double.NaN;
                RunLog.event(String.format(Locale.US, "SPINDOWN SUMMARY mode %s from %.0f: %d trials, mean decel %s ticks/s per s (model %s), mean time to -50/-100/-150 = %s/%s/%s s, peak amps %.2f, mean undershoot %s ticks/s%s",
                        m, speeds[s], n, fmt(mean[0], "%.0f"), fmt(mean[1], "%.0f"), fmt(mean[3], "%.3f"), fmt(mean[4], "%.3f"), fmt(mean[5], "%.3f"), peak, fmt(mean[2], "%.0f"),
                        modeOff[m.ordinal()] ? "; HARD STOP in this mode" : ""));
                summary.add(String.format(Locale.US, "%.0f %s: %s /s2 (model %s), -150 in %s s, %.1f A", speeds[s], m, fmt(mean[0], "%.0f"), fmt(mean[1], "%.0f"), fmt(mean[5], "%.2f"), peak));
            }
        }
        RunLog.event(String.format(Locale.US, "SPINDOWN END (%s): %d of %d trials in %.1f s, battery %.2f V; power 0, FLOAT", reason, done, nTrials, runClock.seconds(), batV));
        RunLog.setBurst(false);
    }

    // ---- the motor ----

    /** Writes the zero-power behaviour (before the power, so a power of 0 brakes or floats as asked) and the power, each only at a change. Never a reverse power at or below MIN_REVERSE_SPEED. */
    private void setWheel(double p, DcMotor.ZeroPowerBehavior z, double speed) {
        if (p < 0.0 && speed <= MIN_REVERSE_SPEED) p = 0.0;
        p = Math.round(1000.0 * Math.max(-1.0, Math.min(1.0, p))) / 1000.0;
        if (z != zpb) {
            motor.setZeroPowerBehavior(z);
            zpb = z;
        }
        if (p != lastWritten) {
            motor.setPower(p);
            lastWritten = p;
        }
        power = p;
    }

    /** Power 0 and FLOAT, written whatever was written before. */
    private void stopWheel() {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        zpb = DcMotor.ZeroPowerBehavior.FLOAT;
        motor.setPower(0.0);
        lastWritten = 0.0;
        power = 0.0;
    }

    // ---- the reads ----

    private void readAll() {
        double t0 = clock();
        int c = motor.getCurrentPosition();
        double t1 = clock();
        readMs = 1000.0 * (t1 - t0);
        ticks = (int) Math.round(Flywheel.ENCODER_SIGN * c);
        readT = 0.5 * (t0 + t1);
        ringHead = (ringHead + 1) % ringT.length;
        ringT[ringHead] = readT;
        ringC[ringHead] = ticks;
        ringN = Math.min(ringN + 1, ringT.length);
        readBattery();
        try {
            hubV = Flywheel.ENCODER_SIGN * motor.getVelocity();
        } catch (RuntimeException ignored) {
        }
        try {
            amps = motor.getCurrent(CurrentUnit.AMPS);
        } catch (RuntimeException ignored) {
        }
    }

    private void readBattery() {
        if (battery == null) return;
        try {
            double v = battery.getVoltage();
            if (v > 5.0) batV = v;
        } catch (RuntimeException ignored) {
        }
    }

    /** RunLog's seconds (the log's own time base), or nanoTime seconds when no log is open. */
    private static double clock() {
        double t = RunLog.seconds();
        return Double.isNaN(t) ? System.nanoTime() / 1e9 : t;
    }

    /** The count rate over the last `window` seconds (to the first read at least that old), from the counts and their read times. */
    private double speedOver(double window) {
        if (ringN < 2) return 0.0;
        double tEndRead = ringT[ringHead];
        int j = ringHead;
        for (int k = 1; k < ringN; k++) {
            j = (ringHead - k + ringT.length) % ringT.length;
            if (tEndRead - ringT[j] >= window) break;
        }
        double dt = tEndRead - ringT[j];
        return dt > 0 ? (ringC[ringHead] - ringC[j]) / dt : 0.0;
    }

    /** Gauss elimination of the 3 x 4 normal equations; null when they are singular. */
    private static double[] solve3(double[][] a) {
        for (int i = 0; i < 3; i++) {
            int best = i;
            for (int r = i + 1; r < 3; r++) if (Math.abs(a[r][i]) > Math.abs(a[best][i])) best = r;
            double[] tmp = a[i];
            a[i] = a[best];
            a[best] = tmp;
            if (Math.abs(a[i][i]) < 1e-12) return null;
            for (int r = 0; r < 3; r++) {
                if (r == i) continue;
                double f = a[r][i] / a[i][i];
                for (int c = i; c < 4; c++) a[r][c] -= f * a[i][c];
            }
        }
        return new double[]{a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]};
    }

    private static String fmt(double v, String format) {
        return Double.isNaN(v) || Double.isInfinite(v) ? "-" : String.format(Locale.US, format, v);
    }

    private static double[] parse(String list) {
        List<Double> out = new ArrayList<>();
        for (String p : list.split(",")) {
            try {
                out.add(Double.parseDouble(p.trim()));
            } catch (NumberFormatException ignored) {
            }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a.length > 0 ? a : new double[]{1400.0};
    }
}
