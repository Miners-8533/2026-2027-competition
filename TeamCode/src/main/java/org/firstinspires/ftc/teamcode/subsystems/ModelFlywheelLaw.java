package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * THE MODEL FLYWHEEL LAW (2026-12-09, the user's plan; built, NOT run). Plain arithmetic with no hardware: the caller gives it the encoder COUNT with the time it was read, the battery volts
 * and the target, and it returns the motor power. The same object runs in the main loop ({@link Flywheel}, CONTROL_MODE "MODEL") or in its own paced thread ({@link FlywheelThread}).
 *
 * The drive is worked out in VOLTS and divided by the battery at the end, so a sagging battery gets the same volts:
 * <ul>
 *   <li>FEEDFORWARD: the volts the steady map says hold the target, target / KV + DEAD_VOLTS (KV, DEAD_VOLTS: the Flywheel Characterization's steady map, tools/logs/fly_char.py part 1).</li>
 *   <li>SLOW PI on the speed error, in volts (KP, KI; the integral is clamped to +-I_MAX_VOLTS and frozen while an element window is armed or a pulse runs, so an element's loss is not "learned").</li>
 *   <li>THE PULSE: while an element window is armed ({@link #setArmed}; in a salvo, the windows of MixedSalvo's predicted exits), a DROP of the speed by DROP_TRIGGER ticks/s or more below its highest value
 *       of the last DROP_LOOKBACK_SEC fires a pulse that adds the volt-seconds one element of the armed kind takes out (PULSE_VS_POLLEN / PULSE_VS_NECTAR; fly_char.py part 4 gives them as
 *       loss x TAU / KV) as PULSE_VOLTS extra volts for as long as that takes. The pulse is triggered by the wheel's own drop, so no count is needed; a window with no element in it fires nothing.
 *       After a pulse starts no new one fires for REFRACTORY_SEC.</li>
 *   <li>FAR OFF: more than FULL_FRACTION below the target is full power (a spin-up), more than FULL_FRACTION above it is 0 (the wheel coasts down).</li>
 * </ul>
 * The speed is the count difference over at least SPEED_WINDOW_SEC (the newest read against the newest read at least that much older; with a slower caller, the read before), so it is not held
 * to the hub's 20 ticks/s velocity steps. The values below are PLACEHOLDERS until the Flywheel Characterization has run: KV and DEAD_VOLTS are the seeded band's map of 2026-12-05, TAU_SEC
 * the 1.6 s of the TeleOp spin-ups (probably long: the battery sags at a spin-up), the pulse the logged pollen dip (about 50 ticks/s at 1400) x TAU / KV.
 */
@Config
public class ModelFlywheelLaw {

    /** The steady map: speed = KV x (drive volts - DEAD_VOLTS). PLACEHOLDER (the seed of 2026-12-05). */
    /** From the first Flywheel Characterization (2026-12-09 22:09; seeds were 235.2, 1.56, 1.6 s, 50 and 70): kV about 220, dead about 1.25 V, tau 3.25 s at the launch speeds (square wave),
     * about 36 ticks/s lost per pollen and 33 per nectar with the power frozen. Second run (22:29): kV 220, dead 1.18, tau 3.43 s, 42 and 38. The defaults are the two runs pooled
     * (29 pollen and 21 nectar shots): tau 3.35 s, 39 per pollen and 35 per nectar (about 0.59 and 0.53 V s). */
    public static double KV = 220.0, DEAD_VOLTS = 1.25;
    /** The wheel's time constant, s. PLACEHOLDER. Used only to size the pulses when PULSE_VS_* are 0 (then from PULSE_LOSS_*). */
    public static double TAU_SEC = 3.35;
    /** Slow PI, volts per tick/s of error, and volts per (tick/s x s). */
    public static double KP = 0.004, KI = 0.004, I_MAX_VOLTS = 1.5;
    /** Far from the target: full power below, 0 above, by this fraction. */
    public static double FULL_FRACTION = 0.06;
    /** The speed estimate's window, s. */
    public static double SPEED_WINDOW_SEC = 0.05;
    /** The pulse: on or off; the drop that fires it and how far back the highest speed is looked for. */
    public static boolean PULSE_ENABLED = true;
    public static double DROP_TRIGGER = 25.0, DROP_LOOKBACK_SEC = 0.08;
    /**
     * DROP_FROM_TARGET (2026-12-09): the drop is measured below the TARGET (not below the recent peak) and must be seen on DROP_CONFIRM reads in a row. A scratch simulation with whole encoder
     * counts and about 1 ms of uncertainty in the read's time fired about 7 pulses a salvo with NO element using the peak (the peak of noisy readings is always above the newest one). With the
     * defaults (a 50 ms speed window, 45 ticks/s below the target, 3 reads in a row) and a 10 ms thread: 0.05 to 0.25 false pulses a salvo, and four-pollen salvos with 15 of 120 pollen outside
     * +-1.8 % against 47 with no pulse; two-pollen salvos about the same as no pulse (no overspeed). A pulse SCHEDULED at the predicted contact (firePulse) did as well on full rows but overspeeds
     * short ones (28 of 60 outside). At a 40 ms loop the drop trigger barely helps. The encoder gives about 1 count per 0.7 ms at 1400 ticks/s, so a 50 ms window resolves about 20 ticks/s.
     */
    public static boolean DROP_FROM_TARGET = true;
    public static int DROP_CONFIRM = 3;
    /** Volt-seconds per element; 0 = from PULSE_LOSS_* (ticks/s lost per element) x TAU_SEC / KV. PLACEHOLDERS: pollen 50 ticks/s (the TeleOp dips), nectar 70 (a guess). */
    public static double PULSE_VS_POLLEN = 0.0, PULSE_VS_NECTAR = 0.0;
    public static double PULSE_LOSS_POLLEN = 39.0, PULSE_LOSS_NECTAR = 35.0;
    /** The pulse's extra volts (cut to what the battery has above the rest of the drive), and the shortest gap between two pulses. */
    public static double PULSE_VOLTS = 6.0, REFRACTORY_SEC = 0.10;

    private static final int RING = 64;
    private final double[] rt = new double[RING], rv = new double[RING];
    private final double[] ct = new double[RING];
    private final long[] cc = new long[RING];
    private int cHead = -1, cN = 0, vHead = -1, vN = 0;

    private double speed = Double.NaN, integral = 0.0, lastT = Double.NaN;
    private boolean armed = false, nectar = false;
    private double pulseEndT = Double.NEGATIVE_INFINITY, pulseStartT = Double.NEGATIVE_INFINITY, pulseVolts = 0.0;
    private int pulses = 0, below = 0;
    // the last step, for the log
    private double ffVolts, pVolts, driveVolts, power;

    /** Arms the element windows (true inside one), and the kind whose pulse size to use. Safe from another thread (the reads are of plain fields; a stale value costs one step). */
    public synchronized void setArmed(boolean on, boolean nectarKind) {
        armed = on;
        nectar = nectarKind;
    }

    /** Clears the speed history and the integral (a mode change, a jam). */
    public synchronized void reset() {
        cHead = -1;
        cN = 0;
        vHead = -1;
        vN = 0;
        speed = Double.NaN;
        integral = 0.0;
        lastT = Double.NaN;
        pulseEndT = pulseStartT = Double.NEGATIVE_INFINITY;
    }

    /**
     * One step. t = the time of the encoder read (s, any steady clock), ticks = the count then (launching way positive), battery = volts (NaN or under 5: 12), target = ticks/s (0 or less: power 0).
     * Returns the power, 0 to 1.
     */
    private double lastBattery = 12.0, lastTarget = 0.0;
    /** A note per pulse fired (time, speed, size), for the log; drained by {@link #drainPulseNotes} (the thread's law is drained from the main loop). */
    private final java.util.concurrent.ConcurrentLinkedQueue<String> pulseNotes = new java.util.concurrent.ConcurrentLinkedQueue<>();

    private void notePulse(double t, double vs, String how) {
        if (pulseNotes.size() < 200) pulseNotes.add(String.format(java.util.Locale.US, "t %.4f, %s, speed %.0f (%.0f below the target %.0f), %.2f V for %.3f s (%.3f V s), battery %.2f V, %s",
                t, how, speed, lastTarget - speed, lastTarget, pulseVolts, vs / pulseVolts, vs, lastBattery, nectar ? "nectar" : "pollen"));
    }

    /** The pulse notes since the last call, oldest first. */
    public java.util.List<String> drainPulseNotes() {
        java.util.List<String> out = new java.util.ArrayList<>();
        String n;
        while ((n = pulseNotes.poll()) != null) out.add(n);
        return out;
    }

    /** The battery volts the last step used. */
    public synchronized double getBattery() {
        return lastBattery;
    }

    public synchronized double step(double t, long ticks, double battery, double target) {
        double bat = (Double.isNaN(battery) || battery < 5.0) ? 12.0 : battery;
        lastBattery = bat;
        lastTarget = target;
        // the speed from the counts
        cHead = (cHead + 1) % RING;
        ct[cHead] = t;
        cc[cHead] = ticks;
        cN = Math.min(cN + 1, RING);
        if (cN >= 2) {
            int j = (cHead - 1 + RING) % RING;
            for (int k = 1; k < cN; k++) {
                int jj = (cHead - k + RING) % RING;
                j = jj;
                if (t - ct[jj] >= SPEED_WINDOW_SEC) break;
            }
            double dt = t - ct[j];
            if (dt > 1e-4) speed = (cc[cHead] - cc[j]) / dt;
        }
        double dtStep = Double.isNaN(lastT) ? 0.0 : Math.max(0.0, Math.min(0.2, t - lastT));
        lastT = t;
        if (!Double.isNaN(speed)) {
            vHead = (vHead + 1) % RING;
            rt[vHead] = t;
            rv[vHead] = speed;
            vN = Math.min(vN + 1, RING);
        }
        if (target <= 0.0 || Double.isNaN(speed)) {
            integral = 0.0;
            ffVolts = pVolts = driveVolts = 0.0;
            power = target <= 0.0 ? 0.0 : Math.min(1.0, (target / KV + DEAD_VOLTS) / bat);
            return power;
        }
        double err = target - speed;
        ffVolts = target / KV + DEAD_VOLTS;
        // the pulse
        double ref = speed;
        if (DROP_FROM_TARGET) {
            ref = target;
        } else {
            for (int k = 0; k < vN; k++) {
                int i = (vHead - k + RING) % RING;
                if (t - rt[i] > DROP_LOOKBACK_SEC) break;
                ref = Math.max(ref, rv[i]);
            }
        }
        below = ref - speed >= DROP_TRIGGER ? below + 1 : 0;
        if (PULSE_ENABLED && armed && t - pulseStartT >= REFRACTORY_SEC) {
            if (below >= Math.max(1, DROP_CONFIRM)) {
                double vs = nectar ? (PULSE_VS_NECTAR > 0 ? PULSE_VS_NECTAR : PULSE_LOSS_NECTAR * TAU_SEC / KV) : (PULSE_VS_POLLEN > 0 ? PULSE_VS_POLLEN : PULSE_LOSS_POLLEN * TAU_SEC / KV);
                double room = Math.max(0.5, bat - ffVolts - Math.max(0.0, KP * err + integral));
                pulseVolts = Math.min(PULSE_VOLTS, room);
                pulseStartT = t;
                pulseEndT = t + vs / pulseVolts;
                pulses++;
                below = 0;
                notePulse(t, vs, String.format(java.util.Locale.US, "DROP (%d reads %.0f or more below)", Math.max(1, DROP_CONFIRM), DROP_TRIGGER));
            }
        }
        boolean pulsing = t < pulseEndT;
        // the slow PI (frozen in a window or a pulse)
        if (!armed && !pulsing && Math.abs(err) < FULL_FRACTION * target) {
            integral = Math.max(-I_MAX_VOLTS, Math.min(I_MAX_VOLTS, integral + KI * err * dtStep));
        }
        pVolts = KP * err + integral;
        driveVolts = ffVolts + pVolts + (pulsing ? pulseVolts : 0.0);
        if (err > FULL_FRACTION * target) power = 1.0;
        else if (err < -FULL_FRACTION * target) power = 0.0;
        else power = Math.max(0.0, Math.min(1.0, driveVolts / bat));
        return power;
    }

    /**
     * Fires one element's pulse NOW, without waiting for a drop (a SCHEDULED pulse: the caller fires it when the arm reaches an element's predicted wheel contact). The refractory time applies.
     * The next {@link #step} applies it. Returns false when refused (pulse off, or within REFRACTORY_SEC of the last one).
     */
    public synchronized boolean firePulse(double t, boolean nectarKind) {
        if (!PULSE_ENABLED || t - pulseStartT < REFRACTORY_SEC) return false;
        double vs = nectarKind ? (PULSE_VS_NECTAR > 0 ? PULSE_VS_NECTAR : PULSE_LOSS_NECTAR * TAU_SEC / KV) : (PULSE_VS_POLLEN > 0 ? PULSE_VS_POLLEN : PULSE_LOSS_POLLEN * TAU_SEC / KV);
        pulseVolts = Math.max(0.5, Math.min(PULSE_VOLTS, lastBattery - ffVolts - Math.max(0.0, pVolts)));
        pulseStartT = t;
        pulseEndT = t + vs / pulseVolts;
        pulses++;
        notePulse(t, vs, "SCHEDULED");
        return true;
    }

    public synchronized double getSpeed() {
        return speed;
    }

    public synchronized boolean isPulsing(double t) {
        return t < pulseEndT;
    }

    public synchronized int getPulseCount() {
        return pulses;
    }

    /** One short text of the last step, for the log: speed, feedforward, PI, drive volts, power, armed, pulses. */
    public synchronized String describe() {
        return String.format(java.util.Locale.US, "speed %.0f, ff %.2f V, PI %+.2f V (I %+.2f), drive %.2f V, power %.3f, armed %s, pulses %d", speed, ffVolts, pVolts, integral, driveVolts, power, armed, pulses);
    }

    /** The log columns of the last step: speed, ff volts, PI volts, drive volts, power, armed (1/0), pulsing volts. */
    public synchronized String row(double t) {
        return String.format(java.util.Locale.US, "%.1f,%.3f,%.3f,%.3f,%.4f,%d,%.2f", speed, ffVolts, pVolts, driveVolts, power, armed ? 1 : 0, t < pulseEndT ? pulseVolts : 0.0);
    }

    /** A summary of the values in use, for the log's setup line. */
    public static String settings() {
        return String.format(java.util.Locale.US, "KV %.2f, DEAD %.3f V, TAU %.2f s, KP %.4f, KI %.4f, I max %.1f V, full %.2f, window %.3f s, pulse %s (drop %.0f below the %s on %d reads, pollen %.3f V s, nectar %.3f V s, %.1f V, refractory %.2f s)",
                KV, DEAD_VOLTS, TAU_SEC, KP, KI, I_MAX_VOLTS, FULL_FRACTION, SPEED_WINDOW_SEC, PULSE_ENABLED ? "on" : "OFF", DROP_TRIGGER, DROP_FROM_TARGET ? "target" : String.format(java.util.Locale.US, "peak of %.2f s", DROP_LOOKBACK_SEC), Math.max(1, DROP_CONFIRM),
                PULSE_VS_POLLEN > 0 ? PULSE_VS_POLLEN : PULSE_LOSS_POLLEN * TAU_SEC / KV, PULSE_VS_NECTAR > 0 ? PULSE_VS_NECTAR : PULSE_LOSS_NECTAR * TAU_SEC / KV, PULSE_VOLTS, REFRACTORY_SEC);
    }
}
