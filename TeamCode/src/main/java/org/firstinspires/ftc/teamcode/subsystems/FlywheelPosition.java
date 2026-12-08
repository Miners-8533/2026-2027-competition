package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The servo that moves the FLYWHEEL between two positions, one for launching POLLEN and one for launching NECTAR. Until 2026-12-05 the code on integration only HELD THE POLLEN position (2026-11-16, user): the launch map
 * was tuned there, a nectar jams at the pollen position and a pollen misses from the nectar one, so nothing switched it. Since 2026-12-05 Mechanisms switches it: to NECTAR for a load read as nectar (the nectar mode) and at every change of type in a mixed salvo (MixedSalvo). The switch began as the prototype on the branch flywheel-servo-prototype
 * (the Flywheel Position Test that measured the positions is on integration since 2026-12-04; the notes are now specs/flywheel.md and robot_design/mechanisms.md).
 *
 * Deliberately plain, like the {@link Ramp}: a position servo set straight to one of two positions (0 to 1), no slew, no feedback. The positions are NaN until they are measured (Flywheel Position Test),
 * and until both are set nothing moves (set on 2026-11-15: pollen 0.45, nectar 0.30). With no position feedback "settled" means the travel time of the last command (250 ms to nectar, 100 ms to pollen) since the command, so a launch waits for it (Mechanisms holds a launch while the servo is moving).
 * This class commands nothing when it is built (the servo sags like the ramp's when an opmode ends, and its position is unknown until the first command); the first {@link #set} commands it. Who calls it
 * (Mechanisms): fromHardware commands POLLEN for the autos and the tuners when they are built (INIT), the competition TeleOp commands it at Start (holdFlywheelPollenAtStart; nothing moves in its INIT), and
 * update() commands it on the first update if nothing has.
 * The hardware configuration needs a servo named SERVO_NAME (the servo is on the robot and in its configuration under that name; its hub and port are NOT RECORDED in robot_design/hub-configuration.md).
 */
@Config
public class FlywheelPosition {

    /** The launched element decides the position. */
    public enum Element { POLLEN, NECTAR }

    /** The Robot Configuration name of the servo. Read when this is built (INIT). */
    public static String SERVO_NAME = "fly_pos";
    /** Servo direction: true reverses it (swaps which end the positions are measured from). Read when this is built. */
    public static boolean REVERSED = false;   // the positions below were found with the servo running FORWARD (Flywheel Position Test, 2026-11-15 19:58)
    /** The two positions (0 to 1). NaN: not measured yet, nothing moves. Measured with the Flywheel Position Test on 2026-11-15 (the servo forward): pollen 0.45, nectar 0.30. */
    public static double POLLEN_POSITION = 0.45;
    public static double NECTAR_POSITION = 0.30;
    /**
     * Seconds after a command until the flywheel counts as in place (no servo feedback). 2026-12-07 (user, video of the Ramp and Flywheel Timing, 30 fps): the visible move takes about 0.30 to 0.35 s to NECTAR and
     * 0.22 to 0.27 s to POLLEN, and the button press to first motion adds up to about 0.1 s, so 0.40 and 0.30 (they were 0.25 and 0.10, the user's own estimate of 2026-11-15, which sent the next element in before the
     * servo had arrived). The time depends on the direction of the move, so a launch waits for the one it needs; the first command (the position was unknown) waits for the longer. Built, not run.
     */
    public static double TRAVEL_TO_NECTAR_SEC = 0.40;
    public static double TRAVEL_TO_POLLEN_SEC = 0.30;

    private final Servo servo;
    private final ElapsedTime sinceCommand = new ElapsedTime();
    private Element target = null;      // null until the first command
    private double lastPosition = Double.NaN;
    private double travelSec = 0.0;      // the travel time of the last command

    private FlywheelPosition(Servo servo) {
        this.servo = servo;
        servo.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        sinceCommand.reset();
    }

    /** The servo named SERVO_NAME, or null when the configuration has none (the robot runs without it). */
    public static FlywheelPosition tryCreate(HardwareMap hardwareMap) {
        Servo s = hardwareMap.tryGet(Servo.class, SERVO_NAME);
        return s == null ? null : new FlywheelPosition(s);
    }

    /** True once both positions are known. Nothing moves before that. */
    public boolean isConfigured() {
        return !(Double.isNaN(POLLEN_POSITION) || Double.isNaN(NECTAR_POSITION));
    }

    /** Moves the flywheel to the position for this element. Ignored until both positions are measured. */
    public void set(Element element) {
        if (!isConfigured()) return;
        double pos = Math.max(0.0, Math.min(1.0, element == Element.POLLEN ? POLLEN_POSITION : NECTAR_POSITION));
        if (element == target && pos == lastPosition) return;
        servo.setPosition(pos);
        travelSec = target == null ? Math.max(TRAVEL_TO_NECTAR_SEC, TRAVEL_TO_POLLEN_SEC) : element == Element.NECTAR ? TRAVEL_TO_NECTAR_SEC : TRAVEL_TO_POLLEN_SEC;   // the first command: the position was unknown
        target = element;
        lastPosition = pos;
        sinceCommand.reset();
        RunLog.event(String.format(Locale.US, "FLYWHEEL POSITION -> %s (servo %s at %.3f)", element, SERVO_NAME, pos));
    }

    /** The element the flywheel was last sent to, or null before the first command. */
    public Element target() {
        return target;
    }

    /** Moves the flywheel to the other position (nectar if it was anywhere else, including not commanded yet, pollen if it was at nectar). For the Mixed Launch Study (restored 2026-12-04). */
    public void toggle() {
        set(target == Element.NECTAR ? Element.POLLEN : Element.NECTAR);
    }

    /** The travel time of the last command has passed (true before any command: nothing is moving). */
    public boolean isSettled() {
        return target == null || sinceCommand.seconds() >= travelSec;
    }

    public void log(Telemetry telemetry) {
        telemetry.addData("Flywheel position", !isConfigured() ? "NOT CONFIGURED: positions not measured, it will not move"
                : target == null ? "position UNKNOWN (not commanded yet)"
                : target + " (servo " + SERVO_NAME + " at " + String.format(Locale.US, "%.3f", lastPosition) + ")" + (isSettled() ? " (settled)" : " (moving)"));
    }
}
