package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.math.Pose2d;

/**
 * Carries the robot's field pose and alliance from one opmode to the next (an auto hands its final pose to the
 * TeleOp). It is a static, so it lives as long as the robot app does and is empty after an app restart. A saved
 * pose is only trusted while it is fresh: a pose left over from a practice run an hour ago must not become the
 * start of a match, so callers pass the oldest age they will accept.
 *
 * The TeleOp also saves its pose every loop, so a TeleOp that has to be restarted mid-match picks up where the
 * robot is, not where the auto ended.
 *
 * The CS5 HELD COUNT travels the same way (with CS5 switched off, since 2026-12-06, there is none to carry: Mechanisms.getHeldForHandOver gives -1; 2026-11-17, user: the count must be remembered from the auto to the TeleOp and through an unexpected TeleOp restart;
 * specs/element-counting.md, target T3). The autos and the TeleOp save it every loop; a TeleOp starts from it while it is fresh. It has its own save time because the
 * TeleOp stops saving the POSE in backup mode and still knows its count. The operator's REMEMBERED AIMS travel too ({@link #saveAims}). {@link #clear()} drops all three.
 */
public final class PoseStorage {

    private static Pose2d pose = null;
    private static boolean blue = true;
    private static long savedAtNanos = 0L;
    private static int held = -1;                 // the CS5 held count, -1 = none saved (no CS5 in the configuration, or nothing saved yet)
    private static String heldOrder = "";         // the load order that goes with the held count, "" = none
    private static long heldSavedAtNanos = 0L;
    private static double[] aims = null;          // the operator's remembered aim per cell, degrees, by HiveTarget ordinal; null = none saved
    private static long aimsSavedAtNanos = 0L;

    private PoseStorage() {}

    public static void save(Pose2d p, boolean isBlue) {
        pose = p;
        blue = isBlue;
        savedAtNanos = System.nanoTime();
    }

    /** True if a pose was saved no more than {@code maxAgeSec} seconds ago. */
    public static boolean isFresh(double maxAgeSec) {
        return pose != null && ageSec() <= maxAgeSec;
    }

    /** Seconds since the last save, or infinity if nothing was saved. */
    public static double ageSec() {
        return pose == null ? Double.POSITIVE_INFINITY : (System.nanoTime() - savedAtNanos) / 1e9;
    }

    /** The saved pose, or null if nothing is saved. */
    public static Pose2d pose() {
        return pose;
    }

    public static boolean isBlue() {
        return blue;
    }

    // the autos' ALLIANCE CHECK (2026-12-12, user; built, not run): the colour of the nectar a SURE read saw during the auto's own nectar pickup ("R", "B"), or "" = no answer
    private static String nectarCheck = "";
    private static String nectarCheckDetail = "";
    private static long nectarCheckAtNanos = 0L;

    /** The auto's alliance check: colour "R" or "B" of the nectar picked up at the alliance's own spot ("" = none or both colours), with a line for the log. */
    public static void saveNectarCheck(String colour, String detail) {
        nectarCheck = colour == null ? "" : colour;
        nectarCheckDetail = detail == null ? "" : detail;
        nectarCheckAtNanos = System.nanoTime();
    }

    /** The saved alliance check's colour if it was saved no more than maxAgeSec ago, else "". */
    public static String nectarCheck(double maxAgeSec) {
        return nectarCheck.isEmpty() || (System.nanoTime() - nectarCheckAtNanos) / 1e9 > maxAgeSec ? "" : nectarCheck;
    }

    public static String nectarCheckDetail() {
        return nectarCheckDetail;
    }

    public static void clear() {
        nectarCheck = "";
        nectarCheckDetail = "";
        pose = null;
        held = -1;
        heldOrder = "";
        aims = null;
    }

    /**
     * Saves the operator's remembered aim per cell (2026-11-17, user: a TeleOp restarted in a match adopts the drifted pose, so it needs the trims that correct that pose; specs/aiming.md,
     * target T1). The TeleOp saves them every loop beside the pose; null drops them (an auto does that: it reseeds the Pinpoint, and the old trims belonged to the old pose).
     */
    public static void saveAims(double[] byCell) {
        aims = byCell == null ? null : byCell.clone();
        aimsSavedAtNanos = System.nanoTime();
    }

    /** True if remembered aims were saved no more than {@code maxAgeSec} seconds ago. */
    public static boolean isAimsFresh(double maxAgeSec) {
        return aims != null && (System.nanoTime() - aimsSavedAtNanos) / 1e9 <= maxAgeSec;
    }

    /** A copy of the saved remembered aims, or null if none are saved. */
    public static double[] aims() {
        return aims == null ? null : aims.clone();
    }

    /** Saves the CS5 held count (elements entered since the track was last emptied); a negative count means there is none to hand over and clears the saved one. */
    public static void saveHeld(int count) {
        saveHeld(count, "");
    }

    /**
     * Saves the CS5 held count with its load order (2026-11-17: one letter per held element, the first one in first; P pollen, R red nectar, B blue nectar, ? not known; Mechanisms.getLoadOrder),
     * so the next opmode knows what the elements it starts with are.
     */
    public static void saveHeld(int count, String order) {
        held = count < 0 ? -1 : count;
        heldOrder = count < 0 || order == null ? "" : order;
        heldSavedAtNanos = System.nanoTime();
    }

    /** The load order saved with the held count, or "" if none is saved. */
    public static String heldOrder() {
        return heldOrder;
    }

    /** True if a held count was saved no more than {@code maxAgeSec} seconds ago. */
    public static boolean isHeldFresh(double maxAgeSec) {
        return held >= 0 && heldAgeSec() <= maxAgeSec;
    }

    /** Seconds since the held count was last saved, or infinity if none is saved. */
    public static double heldAgeSec() {
        return held < 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - heldSavedAtNanos) / 1e9;
    }

    /** The saved held count, or -1 if none is saved. */
    public static int held() {
        return held;
    }
}
