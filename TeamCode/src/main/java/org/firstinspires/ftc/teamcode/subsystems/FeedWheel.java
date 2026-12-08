package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The FEED WHEEL (a prototype, 2026-12-04, the user): a highly compliant wheel under CS1 at the start of the rotary transport, driven by a continuous-rotation goBILDA servo. It helps elements into
 * the transport and, above all, biases them on toward the hold, so that nothing sits under or rolls back under CS1 while the track is not full. The hypothesis the Intake Count Study tests: with
 * the wheel running, CS1 seeing an element persistently means the track is full.
 *
 * Since 2026-12-05 (user) Mechanisms creates it and runs it in every opmode that uses the mechanisms (the Intake Count Study only enables and disables it). It runs toward the hold whenever the intake
 * is IN or STOPPED ({@link #RUN_WHEN_INTAKE_STOPPED}), runs backwards (OUT_FRACTION of the power) while the intake is set OUT, and runs through a locked pusher too (STOP_WHEN_PUSHER_LOCKED false since 2026-12-05; true stops it there).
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
    /**
     * THE PULSE RANGE, microseconds (2026-12-08, user; built, NOT run): the servo is a goBILDA 2000 Series Super Speed in continuous mode, whose speed is proportional to the pulse over 1000 to 2000 us
     * (goBILDA's spec: full speed at +-500 us from 1500). The SDK's default for a continuous-rotation servo is 600 to 2400 us, where power 0.5 was already about 90 % of full speed and 0.56 and up all
     * full speed. With this range a power IS the fraction of full speed (no speed feedback: load and battery still change it).
     */
    public static double PWM_MIN_US = 1000.0, PWM_MAX_US = 2000.0;
    /** The power while the intake runs IN (0 to 1, the fraction of full speed with the pulse range above); the sign that moves elements toward the hold is set by {@link #REVERSED}. 0.9 since 2026-12-08: the same
     * speed as the 0.5 that ran up to then on the SDK's default range (1950 us either way). */
    public static double POWER = 0.9;
    /** The SLOW power toward the hold: since 2026-12-08 late only while the arm moves to the ready position (Mechanisms.FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE; before, while the track was FULL): a gentle forward bias, not enough to push the first element up the feed ramp. 0.05 (5 % of full speed,
     * 2026-12-08 late, user: slower still after the Solo autos of 01:47 and 01:50 ran 0.10; not run): the 0.25 of the 01:34 TeleOp was about 45 % of full speed on the old range and still too hard. 0 = stand still.
     * Near 1500 us a servo has a small dead band; if the wheel does not turn at all at 0.05 (1525 us), that is the dead band. */
    public static double FULL_POWER = 0.05;
    /**
     * The power while the arm moves FORWARD to the ready position on a full track (Mechanisms.FEED_WHEEL_SLOW_ONLY_IN_READY_MOVE; 2026-12-08 late, user: "run the feed wheel at full speed when the pusher is moving
     * to ready"; built, NOT run). 0.9 is the normal speed. Why: at 0.05 the last pollen stayed at CS1 when the arm carried the stack to the ready angle in the TeleOp of 2026-12-08 02:13 (37.9 s) and the salvo
     * launched three; the operator launched the fourth by itself later. The wheel stands still again when the move ends.
     */
    public static double READY_MOVE_POWER = 0.9;
    /** The fraction of {@link #POWER} used while the intake runs OUT (the intake itself runs OUT at half power). */
    public static double OUT_FRACTION = 0.5;
    /** True (since 2026-12-05, user): the wheel runs toward the hold even while the intake is stopped, and backwards only while the intake runs OUT. False: it runs only while the intake runs IN. A locked pusher stops it only when STOP_WHEN_PUSHER_LOCKED is true. */
    public static boolean RUN_WHEN_INTAKE_STOPPED = true;

    /** false (2026-12-05, user: the feed wheel needs to run all the time): the wheel keeps running while the pusher is locked. true: it stops while the lock holds the arm (the behaviour before). */
    public static boolean STOP_WHEN_PUSHER_LOCKED = false;
    /** True turns the wheel the other way. TRUE since 2026-12-05: the first Pit Check pulse ran it backwards with the default (the user watched it). Not yet re-seen after the flip, and not yet seen with the intake running in and elements present: the wheel's top must move elements toward the hold. */
    public static boolean REVERSED = true;

    private final CRServo servo;
    private double power = 0.0;
    private boolean written = false;

    private FeedWheel(CRServo servo) {
        this.servo = servo;
        applyPulseRange(servo);
    }

    /** Sets {@link #PWM_MIN_US} to {@link #PWM_MAX_US} on the servo (any opmode that drives the wheel by its own CRServo calls this too, so a power means the same everywhere). */
    public static void applyPulseRange(CRServo s) {
        if (s instanceof PwmControl) {
            ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            RunLog.event(String.format(Locale.US, "FEED WHEEL pulse range %.0f to %.0f us (power = the fraction of full speed); power %.2f, full-track %.2f, ready move %.2f, out %.2f of it", PWM_MIN_US, PWM_MAX_US, POWER, FULL_POWER, READY_MOVE_POWER, OUT_FRACTION));
        } else {
            RunLog.event("FEED WHEEL pulse range NOT set (the servo has no PWM control): the SDK's 600 to 2400 us, where powers run about 1.8 times faster");
        }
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
     * Call once per loop. Runs the wheel toward the hold while the intake runs in (and, with RUN_WHEN_INTAKE_STOPPED, while it is stopped), backwards while it runs out, and (since 2026-12-05, user: it runs all the time) through a locked pusher too unless STOP_WHEN_PUSHER_LOCKED is set; only `enabled` false stops it.
     * The servo is written only when the power changes (a hub write each).
     */
    public void drive(boolean intakeIn, boolean intakeOut, boolean pusherLocked, boolean enabled) {
        drive(intakeIn, intakeOut, pusherLocked, enabled, false);
    }

    /**
     * The same, with `holdStill` (2026-12-07, user: the track is FULL): the wheel does not run toward the hold. On a full stack of four it squeezed the first element forward, partway up the feed ramp, where it
     * touched the flywheel and was launched by itself (TeleOp 2026-12-07 22:36 and 23:5x). It stands still while the intake runs OUT too (since 2026-12-07, user): a reversing wheel would pull the load out with the fifth element.
     */
    public void drive(boolean intakeIn, boolean intakeOut, boolean pusherLocked, boolean enabled, boolean holdStill) {
        drive(intakeIn, intakeOut, pusherLocked, enabled, holdStill, false);
    }

    /**
     * The same, with `fullBias` (2026-12-08, user; built, NOT run): the track is FULL, and instead of standing still the wheel runs gently toward the hold at {@link #FULL_POWER}, a forward bias that keeps the stack
     * together without driving the first element up the feed ramp. Standing still left one element at CS1 behind the salvo's sweep in about 1 of 4 four-pollen salvos at 00:30 and 9 of 16 at 01:11 on 2026-12-08
     * (none in the about 24 earlier ones, when the wheel still ran while full). With the intake running OUT the wheel stands still as before. holdStill wins over fullBias.
     */
    public void drive(boolean intakeIn, boolean intakeOut, boolean pusherLocked, boolean enabled, boolean holdStill, boolean fullBias) {
        drive(intakeIn, intakeOut, pusherLocked, enabled, holdStill, fullBias, FULL_POWER);
    }

    /** The same, with the power of the full-track bias given (FULL_POWER, or READY_MOVE_POWER while the arm moves to the ready position). */
    public void drive(boolean intakeIn, boolean intakeOut, boolean pusherLocked, boolean enabled, boolean holdStill, boolean fullBias, double biasPower) {
        double p = 0.0;
        if (enabled && !(STOP_WHEN_PUSHER_LOCKED && pusherLocked)) {
            if (holdStill) p = 0.0;
            else if (fullBias) p = intakeOut ? 0.0 : biasPower;
            else if (intakeOut) p = -OUT_FRACTION * POWER;
            else if (intakeIn || RUN_WHEN_INTAKE_STOPPED) p = POWER;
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
