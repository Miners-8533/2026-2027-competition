package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Knows what the track holds, in order, from CS1 to CS4 only (written 2026-12-05; in the TeleOp since that evening: the launch summaries of the 21:29 run, hub clock, give its kinds). The sensors flicker (CS2 and CS3 read a nectar as OTHER for a moment while the robot drives, which sent a load
 * with a nectar in the middle out as a plain pollen salvo and jammed the flywheel in the 20:13 TeleOp run), but the ORDER of the elements cannot change, so each element keeps a CONFIDENCE:
 *
 * - There is one record per element, first out first, with a signed score: a pollen read adds the elapsed time, a nectar read subtracts it, the score is clamped to +/- CAP_SEC. A read of the other kind pulls the old
 *   score back and builds the new one; an OTHER read changes nothing. The element is POLLEN once the score is at least DECIDE_SEC, NECTAR at minus DECIDE_SEC or less, and UNDECIDED between (counted as nectar: a
 *   nectar launched at the pollen position jams the flywheel, a pollen launched at the nectar position only misses).
 * - The number of elements is the number of occupied sensors (the pusher arm does not count; four letters that are all nectar are three nectars, {@link ElementCounter#normalizeLetters}), changed only after it has read the
 *   same for COUNT_STEADY_SEC. Elements are added at the back (CS1 side); a smaller count takes one from the back (the clear of a fourth element) or from the FRONT when that leaves the better match with the letters read (the arm moved it out of the sensors' sight), no elements at all clears the list. When the sensors show more
 *   letters than elements (a wide nectar over two sensors), adjacent letters of one kind are merged; when they show fewer (an element out of sight in the mouth), the front elements take them.
 * - The owner freezes it ({@code frozen}) while the arm moves, a launch is queued or a salvo runs: the arm itself reads as an element near CS4 (the launch-ready move turned a PNN load into NNN at 449 s of the 20:13 run).
 *
 * Replayed on the 20:13 TeleOp log and the labelled Mixed Salvo Test logs (tools in the temp folder, 2026-12-05): the failed load was called PNP, the ten mixed salvos and the pollen-only ones came out as launched, and 27 of 32
 * hand-labelled loads were right against 21 for the instant reading (never worse).
 */
@Config
public class LoadTracker {
    public static boolean ENABLED = true;
    /** The score is clamped to plus and minus this (seconds of evidence): how long a change of mind takes. */
    public static double CAP_SEC = 1.0;
    /** An element is pollen at +this or more, nectar at -this or less, else undecided. */
    public static double DECIDE_SEC = 0.15;
    /** The number of occupied sensors must read the same this long before the number of elements changes. */
    public static double COUNT_STEADY_SEC = 0.25;
    /** An element is FIRM when its score is at least this far from zero (seconds of one-sided evidence), or it has been in the tracker AGE seconds (a nectar that reads OTHER gains no score). See {@link #isFirm}. */
    public static double FIRM_SEC = 0.30;
    public static double FIRM_AGE_SEC = 0.70;
    /** An element whose sensor letter has read the OPPOSITE kind for this long without a break is turned round: its score is set to FLIP_TO_SEC on the sensors' side (the 21:29 run kept a phantom nectar at element 2 because
     * CS2 read a pollen as nectar for about a second, and the sensors had read pollen for 0.5 s when the load was launched). */
    public static double FLIP_SEC = 0.30;
    public static double FLIP_TO_SEC = 0.30;
    /** The launch gate needs the tracker to have been running (not frozen by an arm move) this long, so its answer is not stale. */
    public static double GATE_ACTIVE_SEC = 0.30;

    private final ArrayList<Double> score = new ArrayList<>();
    private final ArrayList<Double> age = new ArrayList<>();   // seconds each element has been in the tracker while it was not frozen
    private final ArrayList<Double> contra = new ArrayList<>();   // seconds the sensor letter of each element has read the opposite of its kind, without a break
    private double activeSec = 0.0;   // seconds the tracker has run without being frozen
    private boolean mismatch = false;   // the settled sensor letters contradict a decided element
    private int count = 0, pendingCount = 0;
    private double pendingSince = 0.0, lastT = Double.NaN;
    private boolean valid = false, steady = true;
    private String lastLogged = "";

    /** Forgets everything (a salvo starts, the track is taken to be empty until the sensors say otherwise). */
    public void clear() {
        score.clear();
        age.clear();
        contra.clear();
        activeSec = 0.0;
        mismatch = false;
        count = 0;
        pendingCount = 0;
        lastT = Double.NaN;
        steady = true;
        lastLogged = "";   // the next load is logged even when it reads the same as this one (an empty tracker logs nothing, so a count that came back in one step to the same letters left no line; 2026-12-07, code review)
    }

    /** One call per loop. t is the opmode's clock in seconds; frozen holds everything where it is. */
    public void update(ElementCounter counter, double t, boolean frozen) {
        if (counter == null || !counter.isValid() || frozen) {
            lastT = Double.NaN;
            activeSec = 0.0;
            valid = counter != null && counter.isValid();
            return;
        }
        double dt = Double.isNaN(lastT) ? 0.0 : Math.min(0.2, t - lastT);
        if (Double.isNaN(lastT)) {
            pendingCount = count;
            pendingSince = t;
        }
        lastT = t;
        activeSec += dt;
        valid = true;
        List<Character> letters = normalize(counter.rawLetters());
        int m = letters.size();
        if (m != pendingCount) {
            pendingCount = m;
            pendingSince = t;
        } else if (m != count && t - pendingSince >= COUNT_STEADY_SEC) {
            count = m;
        }
        steady = m == count;
        while (score.size() < count) {
            score.add(0.0);
            age.add(0.0);
            contra.add(0.0);
        }
        while (score.size() > count) {
            // which element went? The back one when the intake took it away again, but the FRONT one when the arm moved it out of the sensors' sight (the 21:29 run lost the front pollen
            // of PPNP during the launch-ready move and kept PPN where the sensors read PNP): take the end that leaves the better match with the letters now read.
            int s = score.size();
            int remove = s - 1;
            if (count > 0 && s > 1 && mismatchCount(letters, 1, s) < mismatchCount(letters, 0, s - 1)) remove = 0;
            score.remove(remove);
            age.remove(remove);
            contra.remove(remove);
        }
        for (int i = 0; i < age.size(); i++) age.set(i, age.get(i) + dt);
        int k = score.size();
        mismatch = false;
        if (k == 0 || m == 0) return;
        char[] kind = new char[k];
        if (m <= k) {
            for (int i = 0; i < m; i++) kind[i] = letters.get(i);
            for (int i = m; i < k; i++) kind[i] = '.';
        } else {
            List<StringBuilder> groups = new ArrayList<>();
            for (char c : letters) groups.add(new StringBuilder().append(c));
            while (groups.size() > k) {
                int best = -1, bestCost = 9;
                for (int i = 0; i + 1 < groups.size(); i++) {
                    if (!compatible(groups.get(i), groups.get(i + 1))) continue;
                    int cost = groups.get(i).indexOf("?") < 0 && groups.get(i + 1).indexOf("?") < 0 ? 0 : 1;
                    if (cost < bestCost) {
                        bestCost = cost;
                        best = i;
                    }
                }
                if (best < 0) best = 0;
                groups.get(best).append(groups.get(best + 1));
                groups.remove(best + 1);
            }
            for (int i = 0; i < k; i++) {
                char c = '?';
                StringBuilder g = groups.get(i);
                for (int j = 0; j < g.length(); j++) if (g.charAt(j) != '?') {
                    c = g.charAt(j);
                    break;
                }
                kind[i] = c;
            }
        }
        for (int i = 0; i < k; i++) {
            double v = score.get(i);
            if (kind[i] == 'P') v = Math.min(CAP_SEC, v + dt);
            else if (kind[i] == 'N') v = Math.max(-CAP_SEC, v - dt);
            double c = contra.get(i);
            // one letter per element only (a merged wide nectar is ambiguous): an opposite read that does not stop turns the element round
            boolean opposite = m == k && steady && ((kind[i] == 'P' && v <= -DECIDE_SEC) || (kind[i] == 'N' && v >= DECIDE_SEC));
            c = opposite ? c + dt : 0.0;
            if (opposite) mismatch = true;
            if (c >= FLIP_SEC) {
                v = kind[i] == 'P' ? FLIP_TO_SEC : -FLIP_TO_SEC;
                c = 0.0;
            }
            contra.set(i, c);
            score.set(i, v);
        }
        if (steady) {
            String now = decided();
            if (!now.equals(lastLogged)) {
                lastLogged = now;
                RunLog.event(String.format(Locale.US, "LOAD TRACKER: %s (kinds %s, sensors read %s, stack %s)", now.isEmpty() ? "-" : now, kinds().isEmpty() ? "-" : kinds(), counter.sensedLetters().isEmpty() ? "-" : counter.sensedLetters(), counter.slotsCompact()));
            }
        }
    }

    /** How many of the letters from index `from` on disagree with the tracker's decided elements from..to-1 (an undecided element or an unread letter does not count). */
    private int mismatchCount(List<Character> letters, int from, int to) {
        int n = 0;
        for (int j = 0; j < to - from && j < letters.size(); j++) {
            char c = letters.get(j);
            if (c != 'P' && c != 'N') continue;
            double v = score.get(from + j);
            if ((c == 'P' && v <= -DECIDE_SEC) || (c == 'N' && v >= DECIDE_SEC)) n++;
        }
        return n;
    }

    private static boolean compatible(StringBuilder a, StringBuilder b) {
        char ka = ' ', kb = ' ';
        for (int i = 0; i < a.length(); i++) if (a.charAt(i) != '?') ka = a.charAt(i);
        for (int i = 0; i < b.length(); i++) if (b.charAt(i) != '?') kb = b.charAt(i);
        return ka == ' ' || kb == ' ' || ka == kb;
    }

    /** The occupied sensors, first out first, without the pusher arm; four letters that are all nectar (a ? counts) are three nectars. */
    private static List<Character> normalize(String raw) {
        List<Character> l = new ArrayList<>();
        int n = 0;
        boolean allNectar = true;
        for (int i = 0; i < raw.length(); i++) {
            char c = raw.charAt(i);
            if (c == 'A') continue;
            l.add(c);
            if (c == 'N') n++;
            else if (c != '?') allNectar = false;
        }
        if (l.size() == ElementCounter.N) {
            StringBuilder s = new StringBuilder();
            for (char c : l) s.append(c);
            if (ElementCounter.isPollenThenThreeNectar(s)) {   // PNNN_IS_PNN: a pollen and three nectar letters are a pollen and two nectars
                l.clear();
                l.add('P');
                l.add('N');
                l.add('N');
                return l;
            }
        }
        if (l.size() == ElementCounter.N && allNectar && n >= 2) {
            l.clear();
            l.add('N');
            l.add('N');
            l.add('N');
        }
        return l;
    }

    /** The kind of each element, first out first: P, N, or u (undecided). */
    public String kinds() {
        StringBuilder s = new StringBuilder();
        for (double v : score) s.append(v >= DECIDE_SEC ? 'P' : v <= -DECIDE_SEC ? 'N' : 'u');
        return s.toString();
    }

    /** The load to launch, first out first: P or N, an undecided element counted as nectar (the safe side). */
    public String decided() {
        StringBuilder s = new StringBuilder();
        for (double v : score) s.append(v >= DECIDE_SEC ? 'P' : 'N');
        return s.toString();
    }

    /** True when at least one element is definitely nectar. */
    public boolean hasNectar() {
        for (double v : score) if (v <= -DECIDE_SEC) return true;
        return false;
    }

    /** The number of elements the tracker holds. */
    public int size() {
        return score.size();
    }

    /**
     * True when the load can be launched on what the tracker knows: the count has settled and every element is FIRM (its score at least FIRM_SEC from zero either way, or it has been tracked for FIRM_AGE_SEC).
     * An empty track is firm. The launch gate in Mechanisms waits for this, for a short time at most.
     */
    public boolean isFirm() {
        if (!isSteady()) return false;
        for (int i = 0; i < score.size(); i++) {
            if (Math.abs(score.get(i)) < FIRM_SEC && age.get(i) < FIRM_AGE_SEC) return false;
        }
        return true;
    }

    /** True when the settled sensor letters contradict a decided element right now (the tracker and the sensors disagree). */
    public boolean disagreesWithSensors() {
        return valid && mismatch;
    }

    /** What the launch gate needs: firm, the tracker has been running (not frozen by an arm move) for GATE_ACTIVE_SEC, and the sensors do not contradict it. */
    public boolean isFirmForLaunch() {
        return isFirm() && activeSec >= GATE_ACTIVE_SEC && !mismatch;
    }

    /** The number of elements that are not firm yet (for the log). */
    public int unfirmCount() {
        int n = 0;
        for (int i = 0; i < score.size(); i++) if (Math.abs(score.get(i)) < FIRM_SEC && age.get(i) < FIRM_AGE_SEC) n++;
        return n;
    }

    /** True when the sensors' number of letters agrees with the number of elements (the count has settled). */
    public boolean isSteady() {
        return valid && steady;
    }
}
