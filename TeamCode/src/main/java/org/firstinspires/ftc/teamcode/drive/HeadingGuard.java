package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.Locale;

/**
 * HEADING GUARD (2026-12-12, user: "build the warning and adoption behind a switch, on by default"; built, NOT run). The competition TeleOp only.
 *
 * WHY. The 2026-12-12 Pinpoint study (logs 12-07 to 12-12): on bad sessions the Pinpoint's data freezes for 0.1 to 0.5 s while the robot drives fast, and if the robot is turning then,
 * its heading comes back wrong in one step (up to 26 deg, either sign). The hub IMU stayed within 1 to 3 deg of the walls at the snaps where the Pinpoint was 3 to 23 deg off. This
 * lifts the "do not correct drift in the pose" ruling for the TeleOp's HEADING only (user, 2026-12-12); x and y are never touched (a wall snap still repairs them).
 *
 * HOW (the replay's recommended design):
 * <ul>
 *   <li>ANCHOR: the Pinpoint heading minus the hub's turn (about the fitted axis, {@link HubImu#axisYawDeg}), taken at the first QUIET read and again after every snap, reseed or adoption
 *       ({@link #reanchor}). QUIET = both turn rates under QUIET_DEG_S (the Pinpoint's measured rate, the hub's from its last two reads); no speed or tilt limit (user: the robot is on
 *       the ground).</li>
 *   <li>DIVERGENCE D = Pinpoint heading - (anchor + hub turn), at each quiet hub read (every HubImu.PERIOD_MS, shared with the log).</li>
 *   <li>JUMP: D changed by STEP_DEG or more against the quiet read at least REF_MIN_AGE_SEC old. In replay: all 12 real steps of 5 deg or more caught, no false flag in 60 min of
 *       clean TeleOps and autos (all the false flags of a "while moving" test were the hub read lagging in fast spins, which the quiet test removes).</li>
 *   <li>CONFIRM: a fresh read on the next loop, still quiet, within CONFIRM_DEG of the first (one single read 2.1 deg off caused a wrong adoption in replay).</li>
 *   <li>ADOPT (ADOPT true): the heading becomes anchor + hub turn (the full hub heading since the anchor, not the hub's change since the jump: that variant made things worse); x and y
 *       kept. The remembered aims are kept (they belong to the corrected frame). ADOPT false: the warning and the log only.</li>
 *   <li>LAUNCH GATE ({@link #gate}): at the driver's launch press, a forced read and a second confirming read; a jump found there is adopted at once, and the TeleOp queues the launch
 *       until the lock re-aligns (about 0.3 to 0.5 s, only then).</li>
 * </ul>
 * Replay of the bad sessions (143 salvos): salvos fired 5 deg or more off 33 -> 14, 8 deg or more 13 -> 2; clean sessions and autos: no adoption. Not done: adoption while moving,
 * thresholds under 5 deg, the autos, a position repair, the short-INIT creep (a slow divergence is not a step: keep INIT 10 s hands off).
 */
@Config
public class HeadingGuard {

    /** false: nothing runs (no reads beyond the log's, no warning, no adoption). */
    public static boolean ENABLED = true;
    /** true (user, 2026-12-12: on by default): a confirmed jump is adopted from the hub. false: warning and log only. */
    public static boolean ADOPT = true;
    /** A jump: the divergence changed by this much (deg) between quiet reads. Not under 5 (replay: 3 deg made one run worse). */
    public static double STEP_DEG = 5.0;
    /** Quiet: both turn rates under this (deg/s). */
    public static double QUIET_DEG_S = 15.0;
    /** The reference quiet read is at least this old (s). */
    public static double REF_MIN_AGE_SEC = 0.7;
    /** The confirming read agrees with the first within this (deg). */
    public static double CONFIRM_DEG = 2.0;
    /** The hub's rate needs two reads at most this far apart (s); further apart, no rate, not quiet. */
    public static double RATE_MAX_GAP_SEC = 0.6;
    /** The screen warning stays this long after an adoption (s). */
    public static double SHOW_SEC = 4.0;

    private final MecanumDrive drive;
    private final HubImu hub;
    private double anchorDeg = Double.NaN;
    private boolean forceNext = false;
    private boolean pending = false;
    private double pendingD = Double.NaN, pendingStep = Double.NaN;
    private long pendingNs = 0L;
    private double lastHubYaw = Double.NaN;
    private long lastHubNs = 0L, lastSeq = -1L;
    private double lastD = Double.NaN;
    private final ArrayDeque<double[]> quiet = new ArrayDeque<>();   // {time s, D} of the recent quiet reads
    private String shown = "";
    private long shownNs = 0L;
    private int flags = 0, adoptions = 0;

    public HeadingGuard(MecanumDrive drive) {
        this.drive = drive;
        this.hub = drive == null ? null : drive.hubImu();
        if (!ENABLED) RunLog.event("HEADING GUARD off (HeadingGuard.ENABLED false)");
        else if (hub == null || !hub.isOk()) RunLog.event("HEADING GUARD off: no hub IMU");
        else RunLog.event(String.format(Locale.US, "HEADING GUARD on: a Pinpoint heading jump of %.1f deg or more between quiet hub reads (both turns under %.0f deg/s) is %s; launch gate at the driver's press",
                STEP_DEG, QUIET_DEG_S, ADOPT ? "ADOPTED from the hub (heading only, after a confirming read)" : "flagged only (ADOPT false)"));
    }

    private boolean on() {
        return ENABLED && hub != null && hub.isOk();
    }

    /** The pose was set from outside (a wall snap, a corner square, a reseed): the anchor is taken again at the next quiet read. */
    public void reanchor(String why) {
        if (!on()) return;
        anchorDeg = Double.NaN;
        quiet.clear();
        boolean wasPending = pending;
        pending = false;
        lastD = Double.NaN;
        if (shown.startsWith("HEADING JUMP")) shown = "";
        RunLog.event("HEADING GUARD re-anchors at the next quiet read: " + why + (wasPending ? " (a pending jump dropped)" : ""));
    }

    /** True while a flagged jump waits for its confirming read. */
    public boolean isPending() {
        return on() && pending;
    }

    /** Once per loop, after the pose update (not in backup mode). ppRateRadS: the Pinpoint's measured turn rate (NaN if unknown). True when the heading was adopted this loop. */
    public boolean update(double ppRateRadS) {
        if (!on()) return false;
        boolean fresh = forceNext ? hub.readNow() : hub.readIfDue();
        forceNext = false;
        if (!fresh) return false;
        return process(ppRateRadS, "quiet");
    }

    /**
     * The launch gate (the driver's press): a forced read, and when it flags a jump a second confirming read at once. True when the heading was adopted (the TeleOp then waits for the
     * lock to align again before the salvo).
     */
    public boolean gate(double ppRateRadS) {
        if (!on()) return false;
        if (!hub.readNow()) return false;
        if (process(ppRateRadS, "gate")) return true;
        if (pending && hub.readNow()) return process(ppRateRadS, "gate");
        return false;
    }

    private boolean process(double ppRateRadS, String when) {
        long now = System.nanoTime();
        double t = now / 1e9;
        long seq = hub.readSeq();
        if (seq == lastSeq) return false;
        lastSeq = seq;
        double hubYaw = hub.axisYawDeg();
        double hubRate = Double.NaN;
        if (!Double.isNaN(lastHubYaw) && lastHubNs != 0L) {
            double gap = (hub.lastGoodReadNs() - lastHubNs) / 1e9;
            if (gap > 0.0 && gap <= RATE_MAX_GAP_SEC) hubRate = wrap(hubYaw - lastHubYaw) / gap;
        }
        lastHubYaw = hubYaw;
        lastHubNs = hub.lastGoodReadNs();
        double ppDeg = drive.getPose().heading.toDegrees();
        double ppRate = Double.isNaN(ppRateRadS) ? Double.NaN : Math.toDegrees(ppRateRadS);
        boolean isQuiet = !Double.isNaN(hubRate) && !Double.isNaN(ppRate) && Math.abs(hubRate) < QUIET_DEG_S && Math.abs(ppRate) < QUIET_DEG_S;
        if (Double.isNaN(anchorDeg)) {
            if (isQuiet) {
                anchorDeg = wrap(ppDeg - hubYaw);
                quiet.clear();
                quiet.addLast(new double[]{t, 0.0});
                lastD = 0.0;
                RunLog.event(String.format(Locale.US, "HEADING GUARD anchored: Pinpoint %.2f deg, hub turn %.2f deg (%s)", ppDeg, hubYaw, when));
            }
            return false;
        }
        double d = wrap(ppDeg - (anchorDeg + hubYaw));
        lastD = d;
        if (pending) {
            if (!isQuiet) {
                forceNext = true;   // try again on the next loop
                return false;
            }
            if (Math.abs(wrap(d - pendingD)) <= CONFIRM_DEG) return adopt(ppDeg, hubYaw, d, when);
            pendingD = d;   // not confirmed: this read becomes the first of a new pair
            forceNext = true;
            return false;
        }
        if (!isQuiet) return false;
        double[] ref = null;
        for (Iterator<double[]> it = quiet.descendingIterator(); it.hasNext(); ) {
            double[] q = it.next();
            if (t - q[0] >= REF_MIN_AGE_SEC) {
                ref = q;
                break;
            }
        }
        if (ref != null && Math.abs(wrap(d - ref[1])) >= STEP_DEG) {
            pending = true;
            pendingD = d;
            pendingStep = wrap(d - ref[1]);
            pendingNs = now;
            forceNext = true;
            flags++;
            shown = String.format(Locale.US, "HEADING JUMP %+.0f: SNAP", -pendingStep);
            shownNs = now;
            RunLog.event(String.format(Locale.US, "HEADING JUMP flagged (%s): the Pinpoint moved %+.1f deg against the hub since the quiet read %.1f s ago (divergence %+.1f deg now, %+.1f then); "
                            + "Pinpoint %.2f deg, hub turn %.2f, rates %.1f / %.1f deg/s; pose (%.1f, %.1f); %s", when, pendingStep, t - ref[0], d, ref[1], ppDeg, hubYaw,
                    ppRate, hubRate, drive.getPose().position.x, drive.getPose().position.y, ADOPT ? "a confirming read next" : "ADOPT off: warning only"));
            if (!ADOPT) {
                pending = false;   // flagged only: the new divergence becomes the reference
                quiet.clear();
                quiet.addLast(new double[]{t, d});
            }
            return false;
        }
        quiet.addLast(new double[]{t, d});
        while (quiet.size() > 2 && t - quiet.peekFirst()[0] > 5.0) quiet.removeFirst();
        return false;
    }

    private boolean adopt(double ppDeg, double hubYaw, double d, String when) {
        Pose2d p = drive.getPose();
        double newDeg = wrap(anchorDeg + hubYaw);
        drive.setPose(new Pose2d(p.position.x, p.position.y, Math.toRadians(newDeg)));
        long now = System.nanoTime();
        adoptions++;
        pending = false;
        quiet.clear();
        quiet.addLast(new double[]{now / 1e9, 0.0});
        lastD = 0.0;
        shown = String.format(Locale.US, "HEADING FIXED %+.0f", wrap(newDeg - ppDeg));
        shownNs = now;
        RunLog.event(String.format(Locale.US, "HEADING ADOPTED from the hub (%s, %.2f s after the flag): heading %.2f -> %.2f deg (%+.2f), x and y kept at (%.2f, %.2f); the remembered aims kept; "
                        + "adoption %d", when, (now - pendingNs) / 1e9, ppDeg, newDeg, wrap(newDeg - ppDeg), p.position.x, p.position.y, adoptions));
        return true;
    }

    /** The screen's alert text (empty: none): a jump not fixed (ADOPT off, or waiting), or a fix in the last SHOW_SEC. */
    public String screenText() {
        if (!on() || shown.isEmpty()) return "";
        if (shown.startsWith("HEADING FIXED") && (System.nanoTime() - shownNs) / 1e9 > SHOW_SEC) shown = "";
        return shown;
    }

    /** The divergence at the last hub read (deg; NaN before the anchor), for the log's rows. */
    public double divergenceDeg() {
        return lastD;
    }

    /** The end-of-run summary line. */
    public void logSummary() {
        if (!on()) return;
        RunLog.event(String.format(Locale.US, "HEADING GUARD at the end: %d jump(s) flagged, %d adopted, divergence %s deg now", flags, adoptions,
                Double.isNaN(lastD) ? "-" : String.format(Locale.US, "%+.1f", lastD)));
    }

    private static double wrap(double deg) {
        return ((deg % 360.0) + 540.0) % 360.0 - 180.0;
    }
}
