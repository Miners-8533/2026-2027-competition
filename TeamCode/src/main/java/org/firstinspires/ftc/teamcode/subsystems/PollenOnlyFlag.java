package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Locale;

/**
 * THE POLLEN-ONLY FLAG (2026-12-09, user; built, NOT run on the robot). One question, answered all the time from the track sensors' raw reads: is everything held pollen?
 * Pollen only is the common load, and for it the count does not matter (the one-sweep salvo launches 1 to 4 the same way), so when the flag says ALL-POLLEN at the
 * driver's launch the TeleOp skips the launch gate and the load tracker's answer and starts the one sweep at the pollen position and speed at once
 * (Mechanisms.POLLEN_ONLY_FAST). Any other answer goes to the usual way (the launch gate, the tracker, the mixed salvo), which then also takes the flag's ALL-POLLEN
 * the moment it comes.
 *
 * The rule, from every read of CS1 to CS4 (ElementCounter's raw slot of the read: no presence debounce, no tracker, no count):
 *   - a read is POLLEN evidence, NOT-POLLEN evidence (red or blue nectar, other), EMPTY, or NO EVIDENCE: CS4 seeing the arm, a sensor within ARM_GUARD_DEG of the
 *     arm's face (the arm itself under it), or a read whose colour shift from that sensor's empty track is below FAINT_FLOOR (an element's edge: 86 of the 86 false
 *     not-pollen reads of the tuner's pollen-only loads were such reads before the floor, 7 after);
 *   - VETO_READS not-pollen reads in a row on one sensor (no-evidence reads skipped, an empty read clears the streak) LATCH a veto, which holds until the load has left
 *     (a completed salvo: {@link #reset}). Not an empty track: a nectar can sit between two sensors and the whole track read empty (TeleOp 2026-12-08 19:25);
 *   - ALL-POLLEN: no veto, some sensor's last evidence is pollen, and the load is FRESH: after a beam break block CS1 has given VETO_READS evidence reads (the new
 *     element is seen), or FRESH_TIMEOUT_SEC passed with every sensor read since. Otherwise NOTHING (no pollen seen) or WAIT (an arrival not seen yet).
 *
 * Replayed on the PC first (tools/logs/pollen_flag_replay.py, specs/tools.md 4.3) on the TeleOps of 2026-12-07/08, 321 launches judged by the CS4 sweep check: 215 of
 * 219 pollen-only loads ALL-POLLEN (the 4 others single faint pollens: NOTHING), 0 of 84 loads with a nectar called ALL-POLLEN, no false veto. Without the latch two
 * nectar loads were called ALL-POLLEN (the nectar seen clearly, then between sensors at the press).
 */
public class PollenOnlyFlag {

    /** false: the flag is still worked out and logged, but nothing reads it (Mechanisms.POLLEN_ONLY_FAST also has to be on for the fast launch). */
    public static boolean ENABLED = true;
    /** Not-pollen reads in a row on one sensor that veto (2: a lone odd read never vetoes; the replay's best). */
    public static int VETO_READS = 2;
    /** Colour shift from the sensor's own empty track below which a read is no evidence either way (0 = off). */
    public static double FAINT_FLOOR = 0.07;
    /** After a beam break block that CS1 has not yet seen through: the load counts as it stands once this has passed and every sensor has been read since. */
    public static double FRESH_TIMEOUT_SEC = 0.6;
    /** A sensor this near the arm's face (degrees of arm angle) is reading the arm, not an element: no evidence. */
    public static double ARM_GUARD_DEG = 25.0;
    /** The arm angle (ticks-zero frame, as the TR lines' arm column) at which the arm's face passes each sensor: CS4 measured (PusherCheck.ARM_CENTER_DEG), CS1 to CS3 provisional (tools/logs/load_fit.py POS). */
    private static final double[] SENSOR_ARM_DEG = {142.0, 203.5, 265.0, 326.7};

    public enum State { ALL_POLLEN, VETO, NOTHING, WAIT }

    private static final String[] NAMES = {"CS1", "CS2", "CS3", "CS4"};
    private final char[] last = new char[4];        // last evidence: 'P', 'X' (not pollen), '.' (empty), 0 (none yet)
    private final int[] streak = new int[4];
    private final StringBuilder[] streakText = {new StringBuilder(), new StringBuilder(), new StringBuilder(), new StringBuilder()};
    private boolean latched = false;
    private String vetoWhy = "";
    private boolean beamPending = false;
    private double beamT = 0.0;
    private int cs1After = 0;
    private final boolean[] readAfter = new boolean[4];
    private long reads = 0;
    private int elementReads = 0;   // reads since the last reset that saw an element (pollen or not), past the arm guard and the faint floor: the EMPTY PRESS GUARD's evidence

    public PollenOnlyFlag() {
        reset();
    }

    /** The load has left (a completed salvo): forget everything, the veto included. */
    public void reset() {
        for (int i = 0; i < 4; i++) {
            last[i] = 0;
            streak[i] = 0;
            streakText[i].setLength(0);
            readAfter[i] = false;
        }
        latched = false;
        elementReads = 0;
        vetoWhy = "";
        beamPending = false;
        cs1After = 0;
    }

    /** An element broke the beam (it is on its way to CS1). */
    public void onBeamBlock(double t) {
        beamPending = true;
        beamT = t;
        cs1After = 0;
        for (int i = 0; i < 4; i++) readAfter[i] = false;
    }

    /**
     * One read of a track sensor.
     *
     * @param sensor 0 = CS1 to 3 = CS4
     * @param raw    the read's raw slot (ElementCounter.readSlot: no debounce)
     * @param shift  its colour shift from that sensor's empty track (ElementCounter.colorShift)
     * @param armDeg the arm angle (Pusher.getAngleDeg, the ticks-zero frame), NaN when unknown
     */
    public void feed(int sensor, ElementCounter.Slot raw, double shift, double armDeg) {
        if (sensor < 0 || sensor > 3 || raw == null) return;
        reads++;
        if (beamPending) readAfter[sensor] = true;
        if (raw == ElementCounter.Slot.EMPTY) {
            last[sensor] = '.';
            streak[sensor] = 0;
            streakText[sensor].setLength(0);
            return;
        }
        if (raw == ElementCounter.Slot.PUSHER_ARM) return;
        if (!Double.isNaN(armDeg)) {
            double d = Math.abs(((armDeg - SENSOR_ARM_DEG[sensor]) % 360.0 + 540.0) % 360.0 - 180.0);
            if (d < ARM_GUARD_DEG) return;
        }
        if (FAINT_FLOOR > 0.0 && shift < FAINT_FLOOR) return;
        elementReads++;
        if (raw == ElementCounter.Slot.POLLEN) {
            last[sensor] = 'P';
            streak[sensor] = 0;
            streakText[sensor].setLength(0);
        } else {
            last[sensor] = 'X';
            streak[sensor]++;
            streakText[sensor].append(streakText[sensor].length() == 0 ? "" : " ").append(letter(raw)).append(String.format(Locale.US, "(%.2f)", shift));
            if (streak[sensor] >= Math.max(1, VETO_READS) && !latched) {
                latched = true;
                vetoWhy = String.format(Locale.US, "%s read not-pollen %d times in a row: %s", NAMES[sensor], streak[sensor], streakText[sensor]);
            }
        }
        if (sensor == 0 && beamPending) cs1After++;
    }

    public State state(double t) {
        if (latched) return State.VETO;
        if (beamPending) {
            boolean seen = cs1After >= Math.max(1, VETO_READS);
            boolean all = readAfter[0] && readAfter[1] && readAfter[2] && readAfter[3];
            if (!seen && !(t - beamT >= FRESH_TIMEOUT_SEC && all)) return State.WAIT;
        }
        for (char c : last) if (c == 'P') return State.ALL_POLLEN;
        return State.NOTHING;
    }

    /** The answer with its reason, for the log. */
    public String describe(double t) {
        State s = state(t);
        StringBuilder e = new StringBuilder();
        for (int i = 0; i < 4; i++) e.append(last[i] == 0 ? '-' : last[i]);
        switch (s) {
            case VETO:
                return "VETO (" + vetoWhy + ")";
            case WAIT:
                return String.format(Locale.US, "WAIT (an element broke the beam %.2f s ago; CS1 has seen it %d of %d times)", t - beamT, cs1After, Math.max(1, VETO_READS));
            case NOTHING:
                return "NOTHING (no pollen seen; last evidence CS1..CS4 " + e + ")";
            default:
                return "ALL-POLLEN (last evidence CS1..CS4 " + e + ", no sensor read not-pollen " + Math.max(1, VETO_READS) + " times in a row since the last salvo)";
        }
    }

    public long reads() {
        return reads;
    }

    /** Reads since the last reset (a completed salvo) that saw an element of any kind, clear of the arm and above the faint floor (2026-12-10). */
    public int elementReads() {
        return elementReads;
    }

    private static char letter(ElementCounter.Slot s) {
        switch (s) {
            case RED_NECTAR:
                return 'R';
            case BLUE_NECTAR:
                return 'B';
            case POLLEN:
                return 'P';
            default:
                return 'O';
        }
    }
}
