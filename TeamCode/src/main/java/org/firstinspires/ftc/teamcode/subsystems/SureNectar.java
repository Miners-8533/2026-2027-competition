package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * SURE NECTAR (2026-12-12, user; built, NOT run): a nectar of one colour that the track sensors are SURE of, from the raw colour shares of each read. Made for the TeleOp's auto-eject of an
 * opponent nectar (Mechanisms.AUTO_EJECT_OPPONENT) and the autos' alliance check (Mechanisms.startNectarCheck), where a false "sure" is not acceptable (user: a false auto-eject throws our own
 * elements away; a miss is fine, the operator ejects by hand).
 *
 * The rule (the offline study of 2026-12-12 over 107 logs with raw reads, 2026-12-07 to 12-12, about 3 hours, 207 000 reads; scratch final_rule.py): for each sensor switched on (USE_CS2, USE_CS3; CS2 and CS3 only, user),
 * a STREAK of reads that are all
 *   - at rest: not a sweep read (the counter's mark), no salvo, reject, pusher check or re-home (the owner's {@code busy});
 *   - with the arm still (moved at most ARM_STILL_DEG since the previous read of any sensor and ARM_STILL_DEG2 since the one before) and more than ARM_GUARD_DEG from the sensor;
 *   - strongly the colour (shares, not the counter's letters): blue b >= 0.50, b - g >= 0.15, r <= 0.22; red r >= 0.42, r - g >= 0.05, g <= 0.37, 0.10 <= b <= 0.28; g >= 0.15 for both (a corrupt read);
 *   - steady: r, g and b each within STEADY_SHARE over the streak and the brightest alpha at most STEADY_ALPHA_RATIO x the dimmest (older reads drop out until it is);
 *   - no more than MAX_GAP_S apart.
 * It fires ONCE per streak at N_BLUE reads over T_BLUE s (blue) or N_RED reads over T_RED s (red; red's colour margin to pollen and the empty track is thin, so it needs one more read).
 * Replay on CS2 and CS3: 0 false fires in both colours; opponent red 8 of 44 caught before the launch, opponent blue 3 of 4; the 2026-12-11 18:10 jam's blue nectar caught 1.1 s before the launch press;
 * today's (2026-12-12 09:49) red caught 5.0 s before the launch. CS1 is left out (it can see a nectar that is not on the track: 2026-12-10 23:52), CS4 too (the arm rests at it since 2026-12-11).
 * Change a value only with a new replay: sensor places, the arm's rest, the sensor gain or LED and the read schedule all move the margins.
 */
@Config
public class SureNectar {
    /** The sensors used: CS2 and CS3 only (user, 2026-12-12). */
    public static boolean USE_CS1 = false, USE_CS2 = true, USE_CS3 = true, USE_CS4 = false;
    /** CS1..CS4 in the arm's frame (Pusher.getAngleDeg, the TR lines' arm column; CAD, CS4 measured 326.7). */
    private static final double[] SENSOR_DEG = {106.0, 165.0, 250.0, 327.0};
    public static double BLUE_MIN_BLUE = 0.50, BLUE_MIN_BLUE_OVER_GREEN = 0.15, BLUE_MAX_RED = 0.22;
    public static double RED_MIN_RED = 0.42, RED_MIN_RED_OVER_GREEN = 0.05, RED_MAX_GREEN = 0.37, RED_MAX_BLUE = 0.28, RED_MIN_BLUE = 0.10;
    public static double MIN_GREEN = 0.15;
    public static int N_BLUE = 4, N_RED = 5;
    public static double T_BLUE = 0.55, T_RED = 0.75;
    public static double MAX_GAP_S = 0.45;
    public static double STEADY_SHARE = 0.08, STEADY_ALPHA_RATIO = 2.0;
    public static double ARM_GUARD_DEG = 45.0, ARM_STILL_DEG = 1.5, ARM_STILL_DEG2 = 2.5;

    private static final int CAP = 64;

    private final boolean blue;
    private final double[][] t = new double[4][CAP], r = new double[4][CAP], g = new double[4][CAP], b = new double[4][CAP], a = new double[4][CAP];
    private final int[] n = new int[4];
    private final boolean[] fired = new boolean[4];
    private double prevArm = Double.NaN, prevArm2 = Double.NaN;
    private int lastCount = 0;
    private double lastSpan = 0.0;

    /** blue: the colour this one looks for. */
    public SureNectar(boolean blue) {
        this.blue = blue;
    }

    public boolean isBlue() {
        return blue;
    }

    /** The reads and the time span of the streak that fired last (for the log). */
    public int lastCount() {
        return lastCount;
    }

    public double lastSpan() {
        return lastSpan;
    }

    private static double angDiff(double x, double y) {
        double d = ((x - y + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return Math.abs(d);
    }

    private static boolean used(int s) {
        return s == 0 ? USE_CS1 : s == 1 ? USE_CS2 : s == 2 ? USE_CS3 : s == 3 && USE_CS4;
    }

    private boolean strong(double rr, double gg, double bb) {
        if (gg < MIN_GREEN) return false;
        if (blue) return bb >= BLUE_MIN_BLUE && bb - gg >= BLUE_MIN_BLUE_OVER_GREEN && rr <= BLUE_MAX_RED;
        return rr >= RED_MIN_RED && rr - gg >= RED_MIN_RED_OVER_GREEN && gg <= RED_MAX_GREEN && bb <= RED_MAX_BLUE && bb >= RED_MIN_BLUE;
    }

    private void clear(int s) {
        n[s] = 0;
        fired[s] = false;
    }

    private boolean steady(int s) {
        int k = n[s];
        double rMin = 9, rMax = -9, gMin = 9, gMax = -9, bMin = 9, bMax = -9, aMin = 1e9, aMax = -1e9;
        for (int i = 0; i < k; i++) {
            rMin = Math.min(rMin, r[s][i]); rMax = Math.max(rMax, r[s][i]);
            gMin = Math.min(gMin, g[s][i]); gMax = Math.max(gMax, g[s][i]);
            bMin = Math.min(bMin, b[s][i]); bMax = Math.max(bMax, b[s][i]);
            aMin = Math.min(aMin, a[s][i]); aMax = Math.max(aMax, a[s][i]);
        }
        return rMax - rMin <= STEADY_SHARE && gMax - gMin <= STEADY_SHARE && bMax - bMin <= STEADY_SHARE && aMax <= STEADY_ALPHA_RATIO * Math.max(aMin, 1e-3);
    }

    private void dropOldest(int s) {
        for (int i = 1; i < n[s]; i++) {
            t[s][i - 1] = t[s][i]; r[s][i - 1] = r[s][i]; g[s][i - 1] = g[s][i]; b[s][i - 1] = b[s][i]; a[s][i - 1] = a[s][i];
        }
        n[s]--;
    }

    /**
     * One track sensor read. timeSec: the run clock; sensor: 0..3; rr, gg, bb: the colour shares (0..1); alpha: the alpha (0..1); armDeg: the arm angle (Pusher.getAngleDeg; NaN = unknown);
     * busy: a sweep read or a salvo, reject, check or re-home. Returns true on the read at which the rule fires (once per streak).
     */
    public boolean read(double timeSec, int sensor, double rr, double gg, double bb, double alpha, double armDeg, boolean busy) {
        boolean still = !Double.isNaN(armDeg) && !Double.isNaN(prevArm) && angDiff(armDeg, prevArm) <= ARM_STILL_DEG
                && (Double.isNaN(prevArm2) || angDiff(armDeg, prevArm2) <= ARM_STILL_DEG2);
        prevArm2 = prevArm;
        prevArm = armDeg;
        if (sensor < 0 || sensor > 3) return false;
        boolean ok = !busy && still && used(sensor) && angDiff(armDeg, SENSOR_DEG[sensor]) > ARM_GUARD_DEG && strong(rr, gg, bb);
        if (!ok) {
            clear(sensor);
            return false;
        }
        int s = sensor;
        if (n[s] > 0 && timeSec - t[s][n[s] - 1] > MAX_GAP_S) clear(s);
        if (n[s] >= CAP) dropOldest(s);
        int k = n[s]++;
        t[s][k] = timeSec; r[s][k] = rr; g[s][k] = gg; b[s][k] = bb; a[s][k] = alpha;
        while (n[s] > 1 && !steady(s)) dropOldest(s);
        int need = blue ? N_BLUE : N_RED;
        double span = t[s][n[s] - 1] - t[s][0];
        if (!fired[s] && n[s] >= need && span >= (blue ? T_BLUE : T_RED)) {
            fired[s] = true;
            lastCount = n[s];
            lastSpan = span;
            return true;
        }
        return false;
    }
}
