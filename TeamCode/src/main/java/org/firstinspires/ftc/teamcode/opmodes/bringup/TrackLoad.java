package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * TRACK LOAD (2026-12-09, user: "Auto fire is fine"; built, NOT run): the track sensors CS1 to CS4 for the flywheel test opmodes (Model Flywheel Test, Flywheel Characterization), so the load
 * of each shot comes from the robot and the opmodes can fire by themselves. Every read is logged as a TR line (ElementCounter.readLine, the same as the TeleOp's), so the CS4 sweep check
 * (tools/logs/load_fit.py sweep) can say afterwards what really went through; a `TRACK LOAD a -> b` line when the sensed letters change.
 *
 * AUTO FIRE: {@link #readyToFire} is true once the sensed load has stood unchanged for STEADY_SEC with the wanted number of elements, or (partialSec > 0) with at least one element for
 * partialSec. The opmodes run the intake until the wanted number is held, then fire.
 */
@Config
public class TrackLoad {

    /** The sensed letters must stand unchanged this long before an auto shot (the load settling model: 1.0 s clears the sensors' flicker). */
    public static double STEADY_SEC = 1.0;

    private final ElementCounter counter;
    private long seq = -1;
    private String letters = "";
    private final ElapsedTime clock = new ElapsedTime();
    private double since = 0.0, kindSince = 0.0;
    private char kind = '-';

    private TrackLoad(ElementCounter counter) {
        this.counter = counter;
    }

    /** Null when CS1 to CS4 are not all configured (the opmode then runs without auto fire, with the typed count). */
    public static TrackLoad tryCreate(HardwareMap hardwareMap) {
        ElementCounter c = ElementCounter.tryCreate(hardwareMap);
        return c == null ? null : new TrackLoad(c);
    }

    public void logSetup() {
        RunLog.event("TRACK LOAD SETUP: COUNTER baselines " + ElementCounter.describeBaselines() + " | TR lines " + (Mechanisms.TRACK_READ_LOG ? "ON" : "off")
                + ": TR <sensor> <letter> <red> <green> <blue> <alpha> (thousandths) <distance cm> <arm deg> [s = a read in a sweep, f = CS4 at 25 ms, b = CS4 by its burst read] | auto shots after "
                + STEADY_SEC + " s unchanged");
    }

    /** One update (one sensor read every ElementCounter.READ_PERIOD_MS; CS4 every loop in a sweep). armDeg: the pusher's angle from the HOLD (Pusher.getAngleDeg), NaN when unknown. */
    public void update(double armDeg, boolean sweep) {
        if (!Double.isNaN(armDeg)) counter.setArmNear(armDeg <= Mechanisms.ARM_NEAR_AHEAD_DEG || armDeg >= 360.0 - Mechanisms.ARM_NEAR_BEHIND_DEG);
        counter.setSweep(sweep);
        counter.update();
        if (Mechanisms.TRACK_READ_LOG && counter.readSeq() != seq) {
            seq = counter.readSeq();
            for (String line : counter.readLines(armDeg)) RunLog.event(line);
        }
        String now = counter.isValid() ? counter.sensedLetters() : "?NOT READ";
        if (!now.equals(letters)) {
            RunLog.event("TRACK LOAD " + (letters.isEmpty() ? "-" : letters) + " -> " + (now.isEmpty() ? "-" : now) + " (slots " + counter.slotsCompact() + ", CS1..CS4)");
            letters = now;
            since = clock.seconds();
        }
        char k = kindNow();
        if (k != kind) {
            kind = k;
            kindSince = clock.seconds();
        }
    }

    /**
     * ONE ELEMENT'S KIND (2026-12-09, user: a single element's reading will not be "stable", but nectar against pollen should be easy): 'N' when any sensor reads nectar and none reads pollen (a lone
     * nectar spans two sensors and its edge can read ?), 'P' when only pollen is read, 'M' when both are (more than one element), '?' when only unclear reads, '-' when empty or not read. The
     * element's PLACE is left out: it slides from CS1 towards CS4, so the letters change while the kind does not.
     */
    private char kindNow() {
        if (!counter.isValid()) return '-';
        boolean p = letters.indexOf('P') >= 0, n = letters.indexOf('N') >= 0;
        if (p && n) return 'M';
        if (n) return 'N';
        if (p) return 'P';
        return letters.indexOf('?') >= 0 ? '?' : '-';
    }

    /** The kind of a one-element load (see kindNow): '-', 'P', 'N', 'M' or '?'. */
    public char kind() {
        return kind;
    }

    /** Seconds the kind has stood unchanged. */
    public double kindSteadySec() {
        return clock.seconds() - kindSince;
    }

    /** The sensed load, first out first (P pollen, N nectar, ? unclear); "" when empty; "?NOT READ" while the sensors are stale. */
    public String letters() {
        return letters;
    }

    public boolean isValid() {
        return counter.isValid();
    }

    /** The number of elements in the sensed letters (the arm, A, is not one). */
    public int count() {
        if (!counter.isValid()) return 0;
        int n = 0;
        for (int i = 0; i < letters.length(); i++) if (letters.charAt(i) != 'A') n++;
        return n;
    }

    public boolean anyNectar() {
        return counter.isValid() && letters.indexOf('N') >= 0;
    }

    public boolean unclear() {
        return !counter.isValid() || letters.indexOf('?') >= 0;
    }

    public boolean pollenOnly() {
        return count() > 0 && !anyNectar() && !unclear();
    }

    public boolean nectarOnly() {
        return count() > 0 && letters.replace("A", "").replace("N", "").isEmpty();
    }

    /** Seconds the letters have stood unchanged. */
    public double steadySec() {
        return clock.seconds() - since;
    }

    /** True when the load has stood STEADY_SEC with at least `want` elements, or partialSec (when > 0) with at least one; never with an unclear read. */
    public boolean readyToFire(int want, double partialSec) {
        if (unclear() || count() == 0) return false;
        double s = steadySec();
        return (count() >= want && s >= STEADY_SEC) || (partialSec > 0.0 && s >= Math.max(STEADY_SEC, partialSec));
    }

    public String slots() {
        return counter.slotsCompact();
    }
}
