package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The competition TeleOp's Driver Station screen (robot_design/driver-station-screen.md, 2026-11-06): a few big, colored lines for both drivers, written in the HTML display format (the only format that
 * formats, measured from the photos of the Telemetry Font Test, deleted 2026-12-07, git history). From the top: the alerts (only when something is wrong), the alliance as the largest text, the flywheel state and the
 * element count, what the robot is doing, the target cell and its distance, the pose, and two small conditional lines. Everything fits the roughly 15 lines of about 36 characters the screen
 * shows, and no line should wrap. The tags used are only the ones the photos showed working: big, small, bold, font color, br-free lines. No ramp and no voltage (both are visible elsewhere).
 * The old detailed screen stays behind TeleOpCompetition.TELEMETRY_VERBOSE.
 *
 * {@link State} holds plain facts, so a screen can be drawn without a robot (the Telemetry Font Test did, with sample screens; both deleted 2026-12-07, git history).
 */
public final class CompetitionScreen {

    static final int GREEN = 0, YELLOW = 1, RED = 2, CYAN = 3;

    private CompetitionScreen() {}

    /** What the screen shows. Filled by TeleOpCompetition (and by {@link #fromMechanisms} for the robot's own facts). */
    public static final class State {
        boolean blue = true;
        int count = -1;               // -1: the counter is not reading
        boolean countFirm = true;     // false: shown as ~N in yellow (the tracker is settling, frozen by a salvo, or there is no tracker)
        String load = "";             // the letters of the load the count comes from (P, N, ? undecided), first out first
        boolean full = false;
        String flywheel = "READY";
        int flywheelColor = GREEN;
        String activity = "";         // "" when the driver drives by hand
        int activityColor = CYAN;
        String target = "";           // for example "REAR 36 in"
        double x, y, headingDeg;
        boolean pusherLocked = false;
        boolean poseOffField = false; // the pose is off the field (TeleOpCompetition.OFF_FIELD_MARGIN_IN, 2026-12-11): the very large red warning, above everything
        boolean noShot = false;       // the robot stands in a no-shot zone of the launch grid: a launch is refused (2026-11-19)
        boolean countOnly = false;    // the CS5 FULL actions are off (COUNT ONLY): the count is shown, nothing acts on the CS5 FULL (the load keeper's intake stop on a full track is not part of this)
        double speedTrim = 0.0;
        double aimRearDeg = 0.0, aimAudienceDeg = 0.0;   // the operator's remembered aim of the alliance's two cells, degrees (+ = counterclockwise); shown while either is not zero
        int shot = 0;                 // elements launched since Start (the counter at each salvo; the CS5 entry count only while Mechanisms.COUNT_BY_ENTRIES is true, false since 2026-12-06)
        final List<int[]> alertColors = new ArrayList<>();   // one {color} per alert, in the same order as alertTexts
        final List<String> alertTexts = new ArrayList<>();

        void alert(int color, String text) {
            alertColors.add(new int[]{color});
            alertTexts.add(text);
        }
    }

    private static String hex(int color) {
        switch (color) {
            case GREEN: return "#00cc00";
            case YELLOW: return "#ffff00";
            case RED: return "#ff0000";
            default: return "#00ffff";
        }
    }

    private static String colored(int color, String text) {
        return "<font color=\"" + hex(color) + "\">" + text + "</font>";
    }

    /** Draws the screen: call telemetry.update() afterwards. The display format must be HTML. */
    public static void render(Telemetry t, State s) {
        // the pose is off the field (2026-12-11, user: big and noticeable): the first and largest lines; the launch grid has no shot there, so the blocked line says why
        if (s.poseOffField) {
            t.addLine("<big><big><big><big><b>" + colored(RED, "POSE OFF") + "</b></big></big></big></big>");
            t.addLine("<big><big><big><big><b>" + colored(RED, "THE FIELD") + "</b></big></big></big></big>");
            t.addLine("<big><big><b>" + colored(YELLOW, "CORNER: X   WALL: Y") + "</b></big></big>");
            if (s.noShot) t.addLine("<big><b>" + colored(RED, "LAUNCH BLOCKED: POSE LOST") + "</b></big>");
        } else if (s.noShot) {
            // standing where no shot works: the largest and first line (2026-11-19, user): the launch is refused here
            t.addLine("<big><big><big><big><b>" + colored(RED, "NO SHOT") + "</b></big></big></big></big>");
            t.addLine("<big><big><b>" + colored(RED, "LAUNCH BLOCKED: MOVE") + "</b></big></big>");
        }
        // alerts first, red before yellow, at most three lines
        int shown = 0;
        for (int pass = 0; pass < 2 && shown < 3; pass++) {
            for (int i = 0; i < s.alertTexts.size() && shown < 3; i++) {
                int c = s.alertColors.get(i)[0];
                if ((pass == 0) != (c == RED)) continue;
                t.addLine("<big><b>" + colored(c, s.alertTexts.get(i)) + "</b></big>");
                shown++;
            }
        }
        // the alliance, the largest text on the screen
        t.addLine("<big><big><big><b><font color=\"" + (s.blue ? "#3399ff" : "#ff3333") + "\">" + (s.blue ? "BLUE" : "RED") + "</font></b></big></big></big>");
        // the flywheel and the count
        String count = s.count < 0 ? colored(YELLOW, "? HELD")
                : !s.countFirm ? colored(YELLOW, "~" + s.count + " HELD")
                : (s.full ? colored(GREEN, s.count + " HELD") : s.count + " HELD");
        t.addLine("<big><big><b>" + colored(s.flywheelColor, s.flywheel) + "</b></big></big>  <big><b>" + count + "</b></big>");
        // what the robot is doing
        if (!s.activity.isEmpty()) t.addLine("<big><b>" + colored(s.activityColor, s.activity) + "</b></big>");
        // the target cell and its distance
        if (!s.target.isEmpty()) t.addLine("<big><b>" + s.target + "</b></big>");
        // the pose
        t.addLine(String.format(Locale.US, "%.1f, %.1f, %.0f deg", s.x, s.y, s.headingDeg));
        if (!s.load.isEmpty()) t.addLine("<small>load " + s.load + "</small>");
        if (s.shot > 0) t.addLine("<small>" + s.shot + " SHOT</small>");
        // small and conditional
        if (s.pusherLocked) t.addLine("<small>" + colored(YELLOW, "PUSHER LOCKED") + "</small>");
        if (s.countOnly) t.addLine("<small>" + colored(YELLOW, "COUNT ONLY") + " (no CS5 FULL sequence)</small>");
        if (Math.abs(s.speedTrim) > 0.5) t.addLine(String.format(Locale.US, "<small>speed trim %+.0f</small>", s.speedTrim));
        if (Math.abs(s.aimRearDeg) > 0.05 || Math.abs(s.aimAudienceDeg) > 0.05) {
            t.addLine(String.format(Locale.US, "<small>aim REAR %+.0f  AUD %+.0f deg</small>", s.aimRearDeg, s.aimAudienceDeg));
        }
    }

    /** The robot's own facts: the flywheel, the count, the target cell and the warnings that matter. */
    static void fromMechanisms(State s, Mechanisms m, boolean backupMode, double backupFixedDistanceIn) {
        // the count in use (Mechanisms.COUNT_BY_ENTRIES): from 2026-12-06 the counter on CS1 to CS4 (user: CS5 is dropped as a count); it was CS5's entry count from 2026-11-15. Green when FULL. -1 shows ? HELD.
        s.count = m.getDriverCount();   // since 2026-12-07 (user): the length of the load the tracker holds, not the raw CS1 to CS4 sensor count
        s.countFirm = m.isDriverCountFirm();
        s.load = m.getDriverLoad();
        s.full = (Mechanisms.FULL_BY_FIT ? m.isFullNow() : m.isFull()) || m.isEntryFull();   // full by fit (one more pollen would not fit), the same answer that stops the intake
        if (Mechanisms.COUNT_BY_ENTRIES && m.isEntryCounterDown()) s.alert(YELLOW, "CS5 NOT ANSWERING");   // only while CS5 is the count

        if (m.flywheel == null) {
            s.flywheel = "NO FLY";
            s.flywheelColor = RED;
        } else if (m.flywheel.isInLaunchBand()) {
            s.flywheel = "READY";
            s.flywheelColor = GREEN;
        } else if (m.flywheel.launchBandState().startsWith("BELOW")) {
            s.flywheel = "SPIN UP";
            s.flywheelColor = YELLOW;
        } else {
            s.flywheel = "SLOWING";
            s.flywheelColor = YELLOW;
        }

        HiveTarget cell = m.getOpenCell();
        String name = cell.name().endsWith("REAR") ? "REAR" : "AUDIENCE";
        s.target = backupMode ? String.format(Locale.US, "FIXED %.0f in", backupFixedDistanceIn) : String.format(Locale.US, "%s %.0f in", name, m.getLastDistance());
        s.pusherLocked = m.isPusherLocked();
        s.countOnly = !m.isEntryFullActionsOn();
        s.speedTrim = m.getSpeedTrim();
        s.shot = m.getLaunchedTotal();

        // by the warning's CODE, not its text (2026-11-16): the sentences in Mechanisms can be reworded without changing what this screen shows
        for (Mechanisms.WarningCode w : m.getWarningCodes()) {
            switch (w) {
                case FULL:
                case STOW_WAITING:
                case PUSHER_ZERO_NOT_VERIFIED:
                case BACKUP_MODE:
                    break;   // shown elsewhere or not for a match
                case RAMP_NOT_CONFIGURED:
                    break;   // the ramp is not on this screen
                case FLYWHEEL_ENCODER_LOST: s.alert(RED, "FLYWHEEL LOST"); break;
                case FLYWHEEL_OPEN_LOOP: s.alert(RED, "FLY OPEN LOOP"); break;
                case PUSHER_STALLED: s.alert(RED, "PUSHER STALLED"); break;
                case PUSHER_NOT_CALIBRATED: s.alert(RED, "PUSHER NOT CALIBRATED"); break;
                case PUSHER_JAMMED: s.alert(RED, "PUSHER JAMMED"); break;
                case PUSHER_ZERO_UNCERTAIN: s.alert(YELLOW, "PUSHER ZERO?"); break;
                case OPPONENT_NECTAR: s.alert(YELLOW, "OPPONENT NECTAR: REJECT"); break;
                case AUTO_EJECT: s.alert(RED, "AUTO EJECT: OPPONENT"); break;
                case NECTAR_COLOUR_FROM_AUTO: s.alert(YELLOW, "OUR NECTAR = AUTO'S COLOUR"); break;
                case COUNTER_NOT_READING: s.alert(YELLOW, "COUNTER NOT READING"); break;
                case COUNTER_OVERRIDE: s.alert(YELLOW, "COUNTER OVERRIDE"); break;
                case LAUNCH_MAP_EMPTY: s.alert(YELLOW, "LAUNCH MAP EMPTY"); break;
                default: s.alert(YELLOW, "CHECK ROBOT (verbose)"); break;   // a code added in Mechanisms without a case here
            }
        }
        String notice = m.getNotice();
        if (!notice.isEmpty()) s.alert(YELLOW, notice.length() > 26 ? notice.substring(0, 26) : notice);
    }
}
