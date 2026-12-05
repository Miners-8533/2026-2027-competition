package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The FEED WHEEL (a prototype, 2026-12-04, the user): a highly compliant wheel under CS1 at the start of the rotary transport, driven by a continuous-rotation goBILDA servo. It helps elements into
 * the transport and, above all, biases them on toward the hold, so that nothing sits under or rolls back under CS1 while the track is not full. The hypothesis the Intake Count Study tests: with
 * the wheel running, CS1 seeing an element persistently means the track is full.
 *
 * Nothing but the Intake Count Study drives it yet (the TeleOp and the autos do not know it). The study turns it on whenever the intake runs in, runs it backwards (OUT_FRACTION of the power) while
 * the intake runs out, and stops it while the pusher is locked; the user's wish that it also stop when the count reads full waits until the count to full has been shown reliable.
 *
 * The configuration name is {@link #DEVICE_NAME} (a continuous-rotation servo on a free servo port; the port and the servo model are NOT RECORDED). A name that is not in the hub configuration, or
 * {@link #FEED_WHEEL_PRESENT} false, means "not there": {@link #tryCreate} returns null and the robot runs without it. The speed and direction are Dashboard values, so the servo type does not matter
 * to the code. A continuous-rotation servo has no position or stall feedback.
 */
@Config
public final class FeedWheel {

    /** The switch: false = the robot runs as if the wheel were not there. */
    public static boolean FEED_WHEEL_PRESENT = true;
    /** The name of the continuous-rotation servo in the hub configuration. */
    public static String DEVICE_NAME = "feedWheel";
    /** The power while the intake runs IN (0 to 1); the sign that moves elements toward the hold is set by {@link #REVERSED}. NOT TUNED: a first guess. */
    public static double POWER = 0.5;
    /** The fraction of {@link #POWER} used while the intake runs OUT (the intake itself runs OUT at half power). */
    public static double OUT_FRACTION = 0.5;
    /** True turns the wheel the other way. TRUE since 2026-12-05: the first Pit Check pulse ran it backwards with the default (the user watched it). Not yet re-seen after the flip, and not yet seen with the intake running in and elements present: the wheel's top must move elements toward the hold. */
    public static boolean REVERSED = true;

    private final CRServo servo;
    private double power = 0.0;
    private boolean written = false;

    private FeedWheel(CRServo servo) {
        this.servo = servo;
    }

    /** The wheel on the configuration's {@link #DEVICE_NAME}, or null when the switch is off or there is no such servo. */
    public static FeedWheel tryCreate(HardwareMap hardwareMap) {
        if (!FEED_WHEEL_PRESENT) {
            RunLog.event("FEED WHEEL SWITCHED OFF (FeedWheel.FEED_WHEEL_PRESENT is false)");
            return null;
        }
        CRServo s = hardwareMap.tryGet(CRServo.class, DEVICE_NAME);
        if (s == null) {
            RunLog.event("FEED WHEEL not in the hub configuration (no continuous-rotation servo named '" + DEVICE_NAME + "'): the robot runs without it");
            return null;
        }
        return new FeedWheel(s);
    }

    /**
     * Call once per loop. Runs the wheel in while the intake runs in, backwards while it runs out, and not at all when it is off, the pusher is locked or `enabled` is false.
     * The servo is written only when the power changes (a hub write each).
     */
    public void drive(boolean intakeIn, boolean intakeOut, boolean pusherLocked, boolean enabled) {
        double p = 0.0;
        if (enabled && !pusherLocked) {
            if (intakeOut) p = -OUT_FRACTION * POWER;
            else if (intakeIn) p = POWER;
        }
        if (REVERSED) p = -p;
        if (written && p == power) return;
        boolean wasOn = written && power != 0.0;
        power = p;
        written = true;
        servo.setPower(p);
        if (wasOn != (p != 0.0) || p != 0.0) RunLog.event(String.format(Locale.US, "FEED WHEEL power %.2f (intake in %s, out %s, pusher locked %s, enabled %s)", p, intakeIn, intakeOut, pusherLocked, enabled));
    }

    /**
     * Runs the wheel directly, for the assessment routine (2026-12-05): positive moves elements toward the hold (the direction the intake IN uses), negative the other way; REVERSED is applied here as
     * in {@link #drive}. Written only when the power changes.
     */
    public void runSigned(double towardHold) {
        double p = REVERSED ? -towardHold : towardHold;
        if (written && p == power) return;
        power = p;
        written = true;
        servo.setPower(p);
    }

    /** The power last written (signed, after REVERSED). */
    public double power() {
        return power;
    }

    public void stop() {
        if (written && power == 0.0) return;
        power = 0.0;
        written = true;
        servo.setPower(0.0);
    }
}
