package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

import java.util.Locale;

/**
 * The SEEDED V2 element pulses of one salvo (2026-12-10, user; built, NOT run): a full-power pulse of {@link Flywheel#v2PulseSec} per element, starting where the arm reaches the
 * element's predicted exit plus START_*_DEG. Used by {@link ElementTracker} (the TeleOp, the autos, the tuners) and the Shot Consistency Test.
 *
 * The flywheel's power changes once a loop, so the pulse is scheduled in TIME: the arm's speed (from its last angles) says when it will reach a start angle; the share of the coming
 * loop (the last loop's length) that the pulses cover goes to {@link Flywheel#setPulseFraction}. A pulse that starts or ends inside a loop gives that loop a matching share of the
 * extra power; the wheel (time constant about 3.35 s) only feels the total. A pulse ends early when the raw speed reads the target + Flywheel.V2_PULSE_END_ABOVE.
 */
@Config
public class BoostPulser {
    /** Where each kind's pulse starts, degrees past its predicted exit: the wheel's dips in the TeleOp logs come about 20 deg after the predicted exits (about 195 / 255 / 315 / 360 against 176 / 234 / 291 / 338);
     *  starting earlier pre-charges the wheel and the element meets it high (the simulation). Nectar: the same until its dips are measured (the EXIT lines). */
    public static double START_POLLEN_DEG = 20.0, START_NECTAR_DEG = 20.0;
    /** The arm-speed filter, and the slowest arm speed (deg/s) used to schedule ahead (slower: the pulse starts when the angle is reached). */
    public static double ARM_SPEED_ALPHA = 0.5, MIN_SCHEDULE_DPS = 50.0;

    private final Flywheel fly;
    private double[] startDeg = new double[0], startT = new double[0], lengthSec = new double[0], deliveredSec = new double[0];
    private boolean[] nectar = new boolean[0], skip = new boolean[0];
    private double[] coverSec = new double[0];   // each pulse's share of the last loop's horizon (s), for the delivered-time report only
    private double lastCovered = 0.0, lastHorizon = 0.0;
    private int[] state = new int[0];   // 0 waiting, 1 scheduled or on, 2 done
    private String[] endWhy = new String[0];
    private double lastT = Double.NaN, lastAngle = Double.NaN, armDps = Double.NaN, loopSec = Double.NaN, lastFraction = 0.0;
    private boolean active = false;

    public BoostPulser(Flywheel fly) {
        this.fly = fly;
    }

    /** Starts the pulses of a salvo: the predicted exits (degrees past the HOLD the salvo counts from), the kinds, and the elements that get no pulse. */
    public void begin(double[] exitDeg, boolean[] isNectar, boolean[] noPulse) {
        int n = exitDeg.length;
        startDeg = new double[n];
        startT = new double[n];
        lengthSec = new double[n];
        deliveredSec = new double[n];
        coverSec = new double[n];
        lastCovered = 0.0;
        lastHorizon = 0.0;
        nectar = isNectar.clone();
        skip = noPulse == null ? new boolean[n] : noPulse.clone();
        state = new int[n];
        endWhy = new String[n];
        for (int k = 0; k < n; k++) startDeg[k] = exitDeg[k] + (nectar[k] ? START_NECTAR_DEG : START_POLLEN_DEG);
        lastT = Double.NaN;
        lastAngle = Double.NaN;
        armDps = Double.NaN;
        lastFraction = 0.0;
        active = n > 0;
        fly.setAdaptHold(active);
    }

    public boolean isActive() {
        return active;
    }

    /** Call every loop while the arm moves; allowed false (a WAIT) stops the pulses. Returns the fraction of the coming loop at full power (also given to the flywheel). */
    public double update(double angleDeg) {
        return update(angleDeg, true);
    }

    public double update(double angleDeg, boolean allowed) {
        if (!active) return 0.0;
        double now = System.nanoTime() * 1e-9;
        if (!Double.isNaN(lastT)) {
            double dt = now - lastT;
            if (dt > 0.0 && dt < 0.25) {
                deliverPrevious(dt);
                loopSec = Double.isNaN(loopSec) ? dt : loopSec + 0.5 * (dt - loopSec);
                if (!Double.isNaN(angleDeg) && !Double.isNaN(lastAngle)) {
                    double d = (angleDeg - lastAngle) / dt;
                    armDps = Double.isNaN(armDps) ? d : armDps + ARM_SPEED_ALPHA * (d - armDps);
                }
            }
        }
        lastT = now;
        lastAngle = angleDeg;
        double horizon = Double.isNaN(loopSec) ? 0.04 : loopSec;
        double vel = fly.getVelocity(), target = fly.getTargetVelocity();
        boolean high = target > 0.0 && vel >= target + Flywheel.V2_PULSE_END_ABOVE;
        double covered = 0.0;
        for (int k = 0; k < state.length; k++) coverSec[k] = 0.0;
        for (int k = 0; k < state.length; k++) {
            if (state[k] == 2) continue;
            if (skip[k]) {
                if (!Double.isNaN(angleDeg) && angleDeg >= startDeg[k]) { state[k] = 2; endWhy[k] = "no pulse"; }
                continue;
            }
            if (state[k] == 0 && !Double.isNaN(angleDeg) && allowed) {
                if (angleDeg >= startDeg[k]) {
                    state[k] = 1;
                    startT[k] = now;
                    lengthSec[k] = fly.v2PulseSec(nectar[k]);
                } else if (!Double.isNaN(armDps) && armDps >= MIN_SCHEDULE_DPS) {
                    double tCross = now + (startDeg[k] - angleDeg) / armDps;
                    if (tCross < now + horizon) {
                        state[k] = 1;
                        startT[k] = tCross;
                        lengthSec[k] = fly.v2PulseSec(nectar[k]);
                    }
                }
            }
            if (state[k] != 1) continue;
            if (!allowed) { state[k] = 2; endWhy[k] = "stopped (wait)"; continue; }
            if (high && startT[k] <= now) { state[k] = 2; endWhy[k] = String.format(Locale.US, "speed high (%.0f)", vel); continue; }
            double end = startT[k] + lengthSec[k];
            if (end <= now) { state[k] = 2; endWhy[k] = "full length"; continue; }
            double a = Math.max(now, startT[k]), b = Math.min(now + horizon, end);
            if (b > a) {
                covered += b - a;
                coverSec[k] = b - a;
            }
        }
        lastFraction = Math.min(1.0, covered / horizon);
        lastCovered = covered;
        lastHorizon = horizon;
        fly.setPulseFraction(lastFraction);
        return lastFraction;
    }

    /**
     * Credits the pulse time the last loop's fraction gave to the pulses that were live in it, each by its own share (2026-12-12: it used to fill the elements in order, so a pulse cut early by
     * "speed high" was credited with a later pulse's time, e.g. "113 of 113 ms, speed high" for a pulse that ran about 10 ms). Report only: nothing in the control reads deliveredSec.
     */
    private void deliverPrevious(double dt) {
        if (!(lastCovered > 0.0) || !(lastHorizon > 0.0)) return;
        double scale = lastFraction * dt / lastCovered;   // the delivered time, shared by each pulse's cover
        for (int k = 0; k < state.length; k++) {
            if (coverSec[k] > 0.0) deliveredSec[k] += coverSec[k] * scale;
        }
    }

    /** Ends the pulses (power back to the band, the trim may learn again). */
    public void end() {
        if (!Double.isNaN(lastT)) {
            double dt = System.nanoTime() * 1e-9 - lastT;
            if (dt > 0.0 && dt < 0.25) deliverPrevious(dt);
        }
        active = false;
        lastFraction = 0.0;
        fly.setPulseFraction(0.0);
        fly.setAdaptHold(false);
    }

    /** One line per element: planned and delivered pulse (ms) and why it ended; for the salvo's log line. */
    public String summary() {
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < state.length; k++) {
            if (b.length() > 0) b.append("   ");
            b.append(String.format(Locale.US, "%d %c: ", k + 1, nectar[k] ? 'N' : 'P'));
            if (skip[k]) b.append("no pulse");
            else if (state[k] == 0) b.append("not reached");
            else b.append(String.format(Locale.US, "%.0f of %.0f ms, %s", deliveredSec[k] * 1000.0, lengthSec[k] * 1000.0, endWhy[k] == null ? "running" : endWhy[k]));
        }
        return String.format(Locale.US, "arm %.0f deg/s, loop %.0f ms | ", armDps, loopSec * 1000.0) + b;
    }
}
