package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.InstantAction;

/**
 * The launcher flywheel: one encoder motor "fly_motor_enc", hood fixed. (The optional second motor "fly_follow"
 * is commented out for now; search for "fly_follow" to restore it.) Design notes: specs/flywheel.md.
 *
 * Control is last season's bang-bang plus feedforward: full power while below the setpoint, a single
 * FEED_FORWARD motor command (0 to 1) at or above it, nothing when the target is 0. Plain on purpose;
 * add compensation only after this has been tried. (Since 2026-12-05 there is a second law, the SEEDED BAND with the element boost, CONTROL_MODE: the default stays the bang-bang, and the
 * competition TeleOp selects the seeded band since 2026-12-06, Mechanisms.SEEDED_BAND_IN_TELEOP. A wedged element is freed by the jam release, 2026-12-05.) It does NOT wait for recovery between balls: the
 * pusher sets the ball spacing, and {@link #isReady()} is meant to be checked before the
 * FIRST ball of a salvo only.
 *
 * The motor runs WITHOUT the hub's closed-loop encoder modes, so a power is a plain duty cycle (a closed-loop mode
 * would turn the same number into a speed target, and runs away if the encoder counts opposite to its motor). The
 * encoder is only a sensor:
 * ENCODER_SIGN makes the speed positive when the wheel turns the launching way. A dead or reversed encoder is a
 * wiring problem for the pit check to find. If the speed sensor DIES in a match this class notices (see
 * {@link #isEncoderLost}): the motor commanded at 0.9 or more for LOST_DETECT_SEC while the speed never reaches
 * LOST_SPEED_MAX. It then switches to an open-loop mode at a fixed power for
 * LOST_BASE_SETPOINT ticks/s (LOST_BASE_POWER, a plain power with no battery compensation: the voltage is too noisy and sags with
 * the other motors) that the speed trim can adjust. Since 2026-11-16 it goes back to the closed loop when the speed reads again (a hub that
 * stopped answering for a moment looks the same as a dead encoder; see LOST_RECOVER_ENABLED), at most LOST_MAX_RECOVERIES times a run; after that,
 * or with the recovery off, it stays in the fixed-power mode for the rest of the run.
 * {@link #setOpenLoop} is the older manual open-loop switch (power = target / OPEN_LOOP_TOP_SPEED).
 *
 * Call {@link #update()} once per loop (autos pass it to Actions.runBlocking). Velocity is in encoder ticks
 * per second.
 */
@Config
public class Flywheel {

    /**
     * Motor command (0 to 1) applied once the speed is at or above the setpoint. It must not exceed the power that HOLDS the slowest launch-map speed
     * (1325 ticks/s): the 2026-11-02 logs put that at about 0.38 on average, 0.37 on a battery above 12.3 V, and 0.29 to 0.35 for some warm stretches, so
     * 0.35 (the user's choice, 2026-11-03; 0.2 before) is at the edge: if the speed creeps above the setpoint at the slowest entry on a fresh battery, lower it.
     */
    public static double FEED_FORWARD = 0.35;
    /**
     * LAUNCH BAND (2026-11-04): a salvo may only START while the filtered speed is between these fractions of the setpoint (checked once, at the start; a salvo that has started
     * goes on whatever the speed does). 0.96 / 1.04 from the 268 salvos of 11-02 and 11-03: the speed at the start was within about -2 to +4 percent in 96 percent of them,
     * the other 12 were -5 to -7 (a first salvo after the spin-up) and +5 to +16 (after the setpoint dropped when the driver moved in: the wheel only coasts down, and READY_FRACTION has no upper limit).
     */
    public static double LAUNCH_BAND_LOW_FRACTION = 0.96;
    public static double LAUNCH_BAND_HIGH_FRACTION = 1.04;
    /** Filtered speed, as a fraction of the setpoint, that counts as ready. */
    public static double READY_FRACTION = 0.95;
    /** +1 if the SDK encoder count rises when the wheel turns the launching way, -1 if it falls. */
    public static double ENCODER_SIGN = 1.0;
    /** Open-loop override: power = target / this (about the speed at full power, measured on the bench). */
    public static double OPEN_LOOP_TOP_SPEED = 2200.0;
    /** Open-loop override: seconds after the flywheel is turned on until it counts as ready (there is no speed to check). */
    public static double OPEN_LOOP_READY_SEC = 1.5;
    /** Encoder-lost detection: on or off. */
    public static boolean LOST_DETECT_ENABLED = true;
    /** The encoder counts as lost when the motor has been commanded at LOST_POWER_MIN or more for this long with the speed always under LOST_SPEED_MAX. */
    public static double LOST_DETECT_SEC = 1.0;
    public static double LOST_POWER_MIN = 0.9;
    public static double LOST_SPEED_MAX = 50.0;
    /** Encoder-lost mode: the speed (ticks/s) the base power is for, and the base power itself. 0.40 is the average fly_power of the bang-bang at a steady 1350 (14,709 log rows, 12 TeleOp runs of 2026-11-02, speed within 1.5 % of the setpoint, no salvo): 0.38 to 0.42 per run, 0.41 below 12 V and 0.375 above, drifting down as the wheel warms. The old placeholder 0.61 (1350 / 2200) would have spun about 50 % too fast. */
    public static double LOST_BASE_SETPOINT = 1350.0;
    public static double LOST_BASE_POWER = 0.40;
    /** Encoder-lost mode: seconds after the switch until the flywheel counts as ready (it must slow from full power to the base power first). */
    public static double LOST_READY_SEC = 2.0;
    /**
     * RECOVERY from the encoder-lost mode (2026-11-16; ran in the TeleOp of 2026-12-05 20:48, hub clock: "FLYWHEEL ENCODER BACK ... closed loop again (recovery 1 of at most 2)"): full power with no speed is also what a hub that stopped answering for a moment looks like (the 7.4 V sag of
     * 2026-11-06 lost the expansion hub and gave a false ENCODER LOST), and then the encoder is fine once the hub is back. The speed is still read in the encoder-lost mode; when it has stayed at
     * LOST_RECOVER_FRACTION of the target or more for LOST_RECOVER_SEC, the closed loop is used again. At most LOST_MAX_RECOVERIES times a run, so an encoder that comes and goes (a loose cable)
     * ends in the fixed-power mode instead of switching back and forth (each time the speed goes again it costs LOST_DETECT_SEC at full power). False: latched for the rest of the run, as before.
     */
    public static boolean LOST_RECOVER_ENABLED = true;
    public static double LOST_RECOVER_SEC = 1.0;
    public static double LOST_RECOVER_FRACTION = 0.5;
    public static int LOST_MAX_RECOVERIES = 2;
    /** The jam release (2026-12-05, {@link #startJamRelease}): the power is taken off for JAM_COAST_SEC, then the wheel is driven BACKWARD for the given time, then the closed loop resumes. */
    public static double JAM_COAST_SEC = 0.4;
    /**
     * The encoder is NOT judged lost while the motor draws this many amps or more (0 = no such condition; built 2026-12-07, not run). A wheel held by a jam draws the stall current (9 to 10 A in the logs of 2026-12-05
     * and 2026-12-07) and reads no speed, which looks like a dead encoder; the TeleOp of 2026-12-07 22:36 went to ENCODER LOST and an open loop at 0.40 power on a wheel that was only jammed. A free wheel with a dead
     * encoder draws less once it is up to speed (6.9 A at most while it accelerates).
     */
    public static double LOST_NOT_WITH_AMPS = 8.0;
    /** How often (ms) the motor currents are refreshed for the display. */
    public static double CURRENT_REFRESH_MS = 250.0;

    private static final int FILTER_SAMPLES = 5;

    private final DcMotorEx motor;
    // The optional second motor "fly_follow" is commented out for now (removed from the robot); the lines below
    // marked "fly_follow" put it back.
    // private final DcMotorEx follower;   // null when there is no "fly_follow" motor
    private final double[] window = new double[FILTER_SAMPLES];
    private final ElapsedTime openLoopTimer = new ElapsedTime();
    private int windowIndex = 0;
    private double windowSum = 0.0;
    private double targetVelocity = 0.0;
    private boolean openLoop = false;
    private boolean openLoopSpinning = false;
    private boolean encoderLost = false;
    private String lostReason = "";
    private boolean lostWindowActive = false;
    private final ElapsedTime lostTimer = new ElapsedTime();
    private boolean recoverWindowActive = false;
    private final ElapsedTime recoverTimer = new ElapsedTime();
    private int recoveries = 0;
    private String recoveredNote = null;
    private int jamPhase = 0;   // 0 none, 1 coast, 2 reverse
    private double jamReversePower = 0.0, jamReverseSec = 0.0, jamCoastSec = 0.4;
    private boolean jamHold = false;   // a jam that could not be freed: the wheel stays off and is not ready (setJamHold)
    private final ElapsedTime jamClock = new ElapsedTime();

    // Hub calls are blocking round trips, so the hub is read in one place (the velocity and the encoder count, one bulk read at the top of update(), and the
    // currents a few times a second for the display, every loop during a salvo) and written only when the power changes.
    private final ElapsedTime currentTimer = new ElapsedTime();
    private double velocity = 0.0;
    private double currentA = 0.0;
    private boolean currentWanted = false;   // requestCurrentRead(): read the current with the next update
    private boolean currentEveryLoop = false;   // setCurrentEveryLoop(): the coordinator asks for it during a salvo (the exit check's load signal)
    private int positionTicks = 0;   // the encoder's count (after ENCODER_SIGN), for the log: speed over any window on the PC
    // private double followerCurrentA = 0.0;   // fly_follow
    private double lastPower = 0.0;

    public Flywheel(HardwareMap hardwareMap) {
        ChassisProfile profile = ChassisProfile.detect(hardwareMap);
        motor = hardwareMap.get(DcMotorEx.class, "fly_motor_enc");
        motor.setDirection(profile.flywheelDirection);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);

        // fly_follow
        // follower = hardwareMap.tryGet(DcMotorEx.class, "fly_follow");
        // if (follower != null) {
        //     follower.setDirection(profile.flywheelFollowerDirection);
        //     follower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        //     follower.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //     follower.setPower(0.0);
        // }
    }

    // fly_follow
    // public boolean hasFollower() {
    //     return follower != null;
    // }

    /** Write the power only when it changed (each write is a blocking round trip), unless forced. */
    private void setPower(double power, boolean force) {
        if (force || power != lastPower) {
            motor.setPower(power);
            // if (follower != null) follower.setPower(power);   // fly_follow
            lastPower = power;
        }
    }

    private void setPower(double power) {
        setPower(power, false);
    }

    /**
     * BRAKE WHILE A LAUNCH WAITS ABOVE THE BAND (user, 2026-12-12 at States; built, NOT run): SEEDED_V2 only. While the opmode allows it (setBrakeAllowed: Mechanisms, a launch queued and no salvo
     * running) and the speed is more than V2_BRAKE_RELEASE_ABOVE ticks/s over the band's top, the motor is set to BRAKE at power 0; below that it goes back to FLOAT and the law. The Flywheel
     * Spindown Test of 2026-12-12 16:41: the law's driven power above the band slowed the wheel only 31-35 ticks/s per s, a free coast 165-175, BRAKE 916-1028 (about 0.1 s per 100 ticks/s),
     * and the brake overran about 45-65 below where it let go (loop lag): so it lets go 50 above the band's top and lands near the top. Tuners, TeleOp and autos alike. false: as before.
     */
    public static boolean V2_BRAKE_WHEN_HIGH = true;
    public static double V2_BRAKE_RELEASE_ABOVE = 50.0;
    private boolean brakeAllowed = false, braking = false;
    private int brakeCount = 0;

    /** Mechanisms sets this every loop: true while a launch waits for the band (queued, no salvo running). */
    public void setBrakeAllowed(boolean allowed) {
        brakeAllowed = allowed;
    }

    public boolean isBraking() {
        return braking;
    }

    private void setBraking(boolean on, double v) {
        if (on == braking) return;
        braking = on;
        motor.setZeroPowerBehavior(on ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        if (on) brakeCount++;
        org.firstinspires.ftc.teamcode.util.RunLog.event(String.format(java.util.Locale.US, "FLYWHEEL BRAKE %s at %.0f ticks/s (target %.0f, band top %.0f, lets go at %.0f)%s", on ? "ON" : "off", v, targetVelocity,
                targetVelocity * LAUNCH_BAND_HIGH_FRACTION, targetVelocity * LAUNCH_BAND_HIGH_FRACTION + V2_BRAKE_RELEASE_ABOVE, on ? " #" + brakeCount : ""));
    }

    // COAST ON REQUEST (2026-12-12 at States, user; MixedSalvo.COAST_WHEN_HIGH; built, not run): a request for one loop (set after this loop's update, used and cleared by the next) to put the
    // motor at power 0 in FLOAT while the raw speed is above the given limit; SEEDED_V2 only. A free coast slows 165-175 ticks/s per s and overruns about 5-15 (Spindown Test 16:41).
    private double coastAboveRequest = Double.NaN;
    private boolean coasting = false;
    private int coastCount = 0;
    private double coastFrom = 0.0;
    private final com.qualcomm.robotcore.util.ElapsedTime coastClock = new com.qualcomm.robotcore.util.ElapsedTime();

    /** For the next update only: coast (power 0, FLOAT) while the raw speed is above limit (NaN = no request). */
    public void requestCoastAbove(double limit) {
        coastAboveRequest = limit;
    }

    public boolean isCoasting() {
        return coasting;
    }

    private void setCoasting(boolean on, double v, double limit, String why) {
        if (on == coasting) return;
        coasting = on;
        if (on) {
            coastCount++;
            coastFrom = v;
            coastClock.reset();
            org.firstinspires.ftc.teamcode.util.RunLog.event(String.format(java.util.Locale.US, "FLYWHEEL COAST ON at %.0f ticks/s (target %.0f, until under %.0f) #%d", v, targetVelocity, limit, coastCount));
        } else {
            org.firstinspires.ftc.teamcode.util.RunLog.event(String.format(java.util.Locale.US, "FLYWHEEL COAST off at %.0f ticks/s (target %.0f) after %.2f s from %.0f (%s)", v, targetVelocity, coastClock.seconds(), coastFrom, why));
        }
    }

    /** Ticks per second; 0 or less turns the flywheel off. */
    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = Math.max(0.0, ticksPerSecond);
    }

    public void stop() {
        targetVelocity = 0.0;
        setPower(0.0, true);
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** Speed in ticks per second, positive when the wheel turns the launching way (after ENCODER_SIGN). */
    public double getVelocity() {
        return velocity;
    }

    public double getFilteredVelocity() {
        return windowSum / FILTER_SAMPLES;
    }

    /** True once the filtered speed has reached READY_FRACTION of a nonzero setpoint. */
    public boolean isReady() {
        if (jamHold) return false;
        if (manualPower >= 0.0) return manualSteady();
        if (openLoop) {
            return targetVelocity > 0.0 && openLoopSpinning
                    && openLoopTimer.seconds() >= (encoderLost ? LOST_READY_SEC : OPEN_LOOP_READY_SEC);
        }
        return targetVelocity > 0.0 && getFilteredVelocity() >= targetVelocity * READY_FRACTION;
    }

    /**
     * True when a salvo may start: the filtered speed is inside the launch band (LAUNCH_BAND_LOW_FRACTION to LAUNCH_BAND_HIGH_FRACTION of the setpoint). With the speed sensor
     * overridden or lost there is no speed to check, so it is the same as {@link #isReady}.
     */
    public boolean isInLaunchBand() {
        if (jamHold) return false;
        if (manualPower >= 0.0) return manualSteady();
        if (openLoop) return isReady();
        double v = getFilteredVelocity();
        return targetVelocity > 0.0 && v >= targetVelocity * LAUNCH_BAND_LOW_FRACTION && v <= targetVelocity * LAUNCH_BAND_HIGH_FRACTION;
    }

    /** "in the band", "BELOW the band" or "ABOVE the band", for the log and the notices. */
    public String launchBandState() {
        if (openLoop || manualPower >= 0.0 || targetVelocity <= 0.0) return isReady() ? "in the band" : "BELOW the band";
        double v = getFilteredVelocity();
        return v < targetVelocity * LAUNCH_BAND_LOW_FRACTION ? "BELOW the band" : v > targetVelocity * LAUNCH_BAND_HIGH_FRACTION ? "ABOVE the band" : "in the band";
    }

    /**
     * The override for a failed speed sensor: run at a power set from the target (target / OPEN_LOOP_TOP_SPEED) and treat the
     * flywheel as ready OPEN_LOOP_READY_SEC after it is turned on, ignoring the measured speed.
     */
    public void setOpenLoop(boolean on) {
        if (on != openLoop) {
            openLoop = on;
            openLoopSpinning = false;
        }
    }

    public boolean isOpenLoop() {
        return openLoop;
    }

    /**
     * MANUAL POWER (2026-12-05, the Shot Consistency Test): a negative power is off (the normal speed control); 0 or more writes exactly that power every update, with no speed control, no encoder-lost check
     * (the encoder is still read and filtered, for the log) and the setpoint ignored. isReady and isInLaunchBand are then true when the power has not changed for MANUAL_STEADY_SEC (the wheel has had time to
     * come to its speed) and the filtered speed is above MANUAL_MIN_SPEED: an open-loop wheel has no setpoint to be in a band of, and the speed readout is too coarse to judge "steady" from (2026-12-05: the first
     * version judged it from the speed and also restarted its clock on every call, so it was never ready). A jam release still takes over the power while it runs.
     */
    public static double MANUAL_STEADY_SEC = 2.5, MANUAL_MIN_SPEED = 200.0;
    private double manualPower = -1.0;
    private final ElapsedTime steadyClock = new ElapsedTime();

    /** Safe to call every loop: the settle clock restarts only when the power changes (or the mode is switched on or off). */
    public void setManualPower(double power) {
        double p = power < 0.0 ? -1.0 : Math.min(1.0, power);
        if (Math.abs(p - manualPower) > 1e-4) steadyClock.reset();
        manualPower = p;
    }

    public boolean isManualPower() {
        return manualPower >= 0.0;
    }

    public double getManualPower() {
        return manualPower;
    }

    /** Seconds since the manual power last changed. */
    public double getSteadySeconds() {
        return steadyClock.seconds();
    }

    private boolean manualSteady() {
        return manualPower > 0.0 && getFilteredVelocity() >= MANUAL_MIN_SPEED && steadyClock.seconds() >= MANUAL_STEADY_SEC;
    }

    /**
     * SEEDED BAND (2026-12-05): an alternative to the bang-bang, chosen by CONTROL_MODE ("BANG_BANG" is the default and unchanged; the Shot Consistency Test can switch a run with
     * setControlModeOverride). The motor command is a band around a SEED, the power the open-loop map says holds the setpoint at the battery voltage now:
     * seed = (target / SEED_TICKS_PER_VOLT + SEED_DEAD_VOLTS) / volts (the 2026-12-05 power map at 12.1 to 12.3 V: speed = 235.2 x (power x volts - 1.56 V); the first map, 230.9 and 1.44, agreed within 1 percent in the launch range). center = seed + trim, where the
     * trim slowly follows the duty of the upper state (to 50 percent) so a hot motor or a wrong map is absorbed. At or below the setpoint the command is center + UPPER_MARGIN, above it center -
     * LOWER_MARGIN; more than FULL_AUTH_FRACTION below it is full power (spin-up, a big dip) and more than FULL_AUTH_FRACTION above it is zero. Margins are small so the wheel is never driven
     * hard and the lagged speed readout cannot make it overshoot as far as the bang-bang's 1.0 does. setBoost(true) (the element-boost window of the shot test) raises the upper command to
     * center + BOOST_MARGIN, to catch the dip as an element enters the wheel.
     */
    public static String CONTROL_MODE = "BANG_BANG";
    public static double SEED_TICKS_PER_VOLT = 235.2, SEED_DEAD_VOLTS = 1.56;   // the power map run of 2026-12-05 23:54 (11 points, 0.40 to 0.90, 12.1 to 12.3 V): straight from 0.55 to 0.80, the 0.40 point unsettled and 0.90 flattening
    public static double UPPER_MARGIN = 0.10, LOWER_MARGIN = 0.06, BOOST_MARGIN = 0.30, FULL_AUTH_FRACTION = 0.06;
    public static boolean ADAPT_ENABLED = true;
    /** Trim change per second at a 100 percent duty error (the duty is 0 to 1, the error duty - 0.5), and the limit of the trim. */
    public static double ADAPT_GAIN = 0.10, TRIM_MAX = 0.15, DUTY_TAU_SEC = 0.6;
    private String modeOverride = null;
    private double batteryVolts = Double.NaN;
    private boolean boost = false;
    private double trim = 0.0, upperDuty = 0.5;
    private final ElapsedTime seedClock = new ElapsedTime();
    private boolean seedClockStarted = false;
    private double lastSeed = 0.0;
    /** A change of the target by more than this holds the trim's adaptation for ADAPT_HOLD_SEC (a step between pollen and nectar speeds in a mixed salvo would drag the duty and the trim with it). */
    public static double ADAPT_HOLD_STEP = 20.0, ADAPT_HOLD_SEC = 1.0;
    private double lastSeedTarget = Double.NaN;
    private final ElapsedTime adaptHoldClock = new ElapsedTime();

    /** Battery volts for the seed (the log's once-a-second reading); ignored while NaN or below 5 V (12 V is used then). */
    public void setBatteryVolts(double volts) {
        batteryVolts = volts;
    }

    /** null clears the override (CONTROL_MODE is used). */
    public void setControlModeOverride(String mode) {
        modeOverride = mode;
    }

    /** The override set by setControlModeOverride, or null. */
    public String getControlModeOverride() {
        return modeOverride;
    }

    public String getControlMode() {
        return modeOverride != null ? modeOverride : CONTROL_MODE;
    }

    public boolean isSeededBand() {
        return "SEEDED_BAND".equals(getControlMode());
    }

    /**
     * MODEL (2026-12-09, user; built, NOT run): CONTROL_MODE "MODEL" runs {@link ModelFlywheelLaw} in this class's update (the main loop): feedforward from the battery, a slow PI and an energy pulse
     * per element, from the encoder COUNT and the time of its read. The element windows are the boost windows (setBoost: armed; setBoostKind: the kind of the element whose window it is).
     * No opmode selects it yet but the Model Flywheel Test.
     */
    /** The battery volts the controller last used (set by setBatteryVolts; NaN before the first). */
    public double getBatteryVolts() {
        return batteryVolts;
    }

    public boolean isModel() {
        return "MODEL".equals(getControlMode());
    }

    private final ModelFlywheelLaw model = new ModelFlywheelLaw();
    private boolean boostNectar = false;
    private double readSeconds = Double.NaN;

    /** The law of the MODEL mode, for the log (its row and describe). */
    public ModelFlywheelLaw getModel() {
        return model;
    }

    /** The kind of element whose window the boost is (true = nectar), for the MODEL mode's pulse size. */
    public void setBoostKind(boolean nectar) {
        boostNectar = nectar;
    }

    /** How long ago this loop's encoder read was (ms), from now (2026-12-10, logging: the sample rows' fly_read_ms). */
    public double getReadAgeMs() {
        return Double.isNaN(readSeconds) ? Double.NaN : (System.nanoTime() * 1e-9 - readSeconds) * 1000.0;
    }

    /** The time of this loop's encoder read, System.nanoTime seconds (the midpoint of the call). */
    public double getReadSeconds() {
        return readSeconds;
    }

    public void setBoost(boolean on) {
        boost = on;
    }

    /** The boost (element window) as last set, and its kind: for a caller that runs the law elsewhere (FlywheelThread). */
    public boolean isBoost() {
        return boost;
    }

    public boolean isBoostNectar() {
        return boostNectar;
    }

    /** The motor, for a FlywheelThread that drives it while this class's update is NOT called. */
    public DcMotorEx getMotor() {
        return motor;
    }

    private double boostMarginOverride = Double.NaN;

    /** The boost margin to use instead of BOOST_MARGIN (per kind of element); NaN clears it. */
    public void setBoostMargin(double margin) {
        boostMarginOverride = margin;
    }

    public double getTrim() {
        return trim;
    }

    public void resetTrim() {
        trim = 0.0;
        upperDuty = 0.5;
        v2Trim = 0.0;
        v2AvgErr = 0.0;
    }

    public double getSeedPower() {
        return lastSeed;
    }

    private double seededPower(double v) {
        double volts = (Double.isNaN(batteryVolts) || batteryVolts < 5.0) ? 12.0 : batteryVolts;
        double dt = seedClockStarted ? Math.min(0.2, seedClock.seconds()) : 0.0;
        seedClock.reset();
        seedClockStarted = true;
        if (Double.isNaN(lastSeedTarget) || Math.abs(targetVelocity - lastSeedTarget) > ADAPT_HOLD_STEP) {
            if (!Double.isNaN(lastSeedTarget)) adaptHoldClock.reset();
            lastSeedTarget = targetVelocity;
        }
        double seed = (targetVelocity / SEED_TICKS_PER_VOLT + SEED_DEAD_VOLTS) / volts;
        seed = Math.max(0.0, Math.min(1.0, seed));
        lastSeed = seed;
        double center = Math.max(0.0, Math.min(1.0, seed + trim));
        double err = (targetVelocity - v) / targetVelocity;   // positive = below the setpoint
        double p;
        if (err > FULL_AUTH_FRACTION) {
            p = 1.0;
        } else if (err < -FULL_AUTH_FRACTION) {
            p = 0.0;
        } else {
            boolean upper = err >= 0.0;
            p = upper ? center + (boost ? (Double.isNaN(boostMarginOverride) ? BOOST_MARGIN : boostMarginOverride) : UPPER_MARGIN) : center - LOWER_MARGIN;
            if (ADAPT_ENABLED && !boost && dt > 0.0 && adaptHoldClock.seconds() >= ADAPT_HOLD_SEC) {
                double a = Math.min(1.0, dt / Math.max(0.05, DUTY_TAU_SEC));
                upperDuty += a * ((upper ? 1.0 : 0.0) - upperDuty);
                trim = Math.max(-TRIM_MAX, Math.min(TRIM_MAX, trim + ADAPT_GAIN * (upperDuty - 0.5) * dt));
            }
        }
        return Math.max(0.0, Math.min(1.0, p));
    }

    /**
     * SEEDED V2 (2026-12-10, user; built, NOT run): the seeded band rebuilt from the flywheel characterization of 2026-12-09 and the jitter study of 2026-12-10. Chosen by
     * {@link LaunchLaw} (the tuners, the TeleOp and the autos together) or a bring-up test's override. Three changes from SEEDED_BAND:
     * <ol>
     *   <li>The SEED from the measured map, speed = V2_KV x (power x volts - V2_DEAD_VOLTS) (both characterization runs: about 220 and 1.2 to 1.3 V; the seeded band still uses the 12-05 map, 235.2 and 1.56).</li>
     *   <li>The TRIM follows the AVERAGED speed error (time constant V2_AVG_TAU_SEC), not the band's duty to 50 %. The hub reads in steps of 20 ticks/s, and steering the duty to 50 %
     *       holds the wheel about 10 above the step below the target whatever the target is (the stair); the average of the stepped readings is unbiased, so the trim brings the
     *       true speed to the target. It learns only in the band, settled for V2_SETTLE_SEC, outside a salvo and a pulse, and not for ADAPT_HOLD_SEC after a target step.</li>
     *   <li>PULSES instead of the boost margin: {@link BoostPulser} (through {@link ElementTracker}) gives each element a full-power pulse of {@link #v2PulseSec} from its predicted exit,
     *       sized from the measured loss per element (V2_LOSS_*: 39 pollen and 35 nectar in the characterization, the same within its scatter, so one size) over the extra
     *       acceleration full power gives at this speed and battery (the model: tau V2_TAU_SEC). The scheduler passes the FRACTION of the coming loop the pulse covers
     *       ({@link #setPulseFraction}), so a pulse edge inside a loop gets a matching share of the extra power. setBoost and its margins do nothing in this mode.</li>
     * </ol>
     * The band itself (upper / lower margin, full power or zero beyond V2_FULL_AUTH_FRACTION) is the seeded band's.
     */
    public static final String MODE_SEEDED_V2 = "SEEDED_V2";
    public static double V2_KV = 220.0, V2_DEAD_VOLTS = 1.25, V2_TAU_SEC = 3.35;
    public static double V2_UPPER_MARGIN = 0.10, V2_LOWER_MARGIN = 0.06, V2_FULL_AUTH_FRACTION = 0.06;
    /** The averaged error's time constant, the trim's time constant (the trim moves the power for the averaged error in about this long) and its limit; the settle time in the band before it learns. */
    public static double V2_AVG_TAU_SEC = 0.5, V2_TRIM_TAU_SEC = 2.0, V2_TRIM_MAX = 0.15, V2_SETTLE_SEC = 0.6;
    /**
     * The speed one element takes (ticks/s, at frozen power), the pulse's gain on the computed length, its longest length; a pulse ends early when the raw speed reads V2_PULSE_END_ABOVE above the target.
     * GAIN 0.85: the model (tau 3.35 s) gives about 117 ms at 1420 and 12.4 V, but the TeleOp logs show the wheel gaining about 450 ticks/s per second at full power near 1420 where the model says 315,
     * which would make it about 82 ms; the offline simulation of 2026-12-10 brackets the answer between 0.7 and 1.0, so the robot test sets it. END_ABOVE 30, not 20: a stepped reading of 20 above the
     * target comes often with the wheel AT the target, and ended most pulses at once in the simulation.
     */
    /**
     * The V2 pulses of a salvo are sized from a FRESH battery read at the salvo's start (user, 2026-12-12; built, NOT run): the once-a-second log reading was often taken during the spin-up at
     * full power (sagged: 11.71 V in the 14:50 Supremo preload, the longest pulses of the day, pollens 2 to 4 met +25 to +41). false: the once-a-second reading, as before.
     */
    public static boolean V2_PULSE_FRESH_VOLTS = true;
    private double pulseVolts = Double.NaN;

    /** The volts this salvo's pulses are sized from (NaN = the once-a-second reading); set at each salvo's start. */
    public void setPulseVolts(double volts) {
        pulseVolts = volts;
    }

    public double getPulseVolts() {
        return pulseVolts;
    }

    public static double V2_LOSS_POLLEN = 37.0, V2_LOSS_NECTAR = 37.0, V2_PULSE_GAIN = 0.85, V2_PULSE_MAX_SEC = 0.25, V2_PULSE_END_ABOVE = 30.0;
    private double v2Trim = 0.0, v2AvgErr = 0.0, pulseFraction = 0.0;
    private boolean v2Hold = false, salvoHold = false;
    private final ElapsedTime v2SettleClock = new ElapsedTime();

    public boolean isSeededV2() {
        return MODE_SEEDED_V2.equals(getControlMode());
    }

    /** V2: the fraction (0 to 1) of the coming loop to run at full power (the element pulses); 0 = none. */
    public void setPulseFraction(double f) {
        pulseFraction = Double.isNaN(f) ? 0.0 : Math.max(0.0, Math.min(1.0, f));
    }

    public double getPulseFraction() {
        return pulseFraction;
    }

    /** V2: true while a salvo runs (the trim and the averaged error do not learn from the dips). */
    public void setAdaptHold(boolean hold) {
        v2Hold = hold;
    }

    /** V2: true while any salvo runs (Mechanisms, every loop), whether or not it pulses. */
    public void setSalvoHold(boolean hold) {
        salvoHold = hold;
    }

    public double getV2Trim() {
        return v2Trim;
    }

    /** V2: the averaged speed error, target less speed (ticks/s). */
    public double getV2AvgError() {
        return v2AvgErr;
    }

    private double voltsNow() {
        return (Double.isNaN(batteryVolts) || batteryVolts < 5.0) ? 12.0 : batteryVolts;
    }

    /** V2: the length of one element's full-power pulse (s) at the target and battery now: the loss over the extra acceleration full power gives (the characterized model). */
    public double v2PulseSec(boolean nectar) {
        double loss = nectar ? V2_LOSS_NECTAR : V2_LOSS_POLLEN;
        double volts = (V2_PULSE_FRESH_VOLTS && pulseVolts >= 5.0) ? pulseVolts : voltsNow();
        double headroom = V2_KV * (volts - V2_DEAD_VOLTS) - targetVelocity;   // the full-power speed less the target
        if (!(headroom > 1.0)) return V2_PULSE_MAX_SEC;
        return Math.max(0.0, Math.min(V2_PULSE_MAX_SEC, V2_PULSE_GAIN * loss * V2_TAU_SEC / headroom));
    }

    private double seededV2Power(double v) {
        double volts = voltsNow();
        double dt = seedClockStarted ? Math.min(0.2, seedClock.seconds()) : 0.0;
        seedClock.reset();
        seedClockStarted = true;
        if (Double.isNaN(lastSeedTarget) || Math.abs(targetVelocity - lastSeedTarget) > ADAPT_HOLD_STEP) {
            if (!Double.isNaN(lastSeedTarget)) adaptHoldClock.reset();
            lastSeedTarget = targetVelocity;
            v2AvgErr = 0.0;
        }
        double seed = Math.max(0.0, Math.min(1.0, (targetVelocity / V2_KV + V2_DEAD_VOLTS) / volts));
        lastSeed = seed;
        double center = Math.max(0.0, Math.min(1.0, seed + v2Trim));
        double errTicks = targetVelocity - v;   // positive = below the target
        double err = errTicks / targetVelocity;
        double p;
        boolean inBand = Math.abs(err) <= V2_FULL_AUTH_FRACTION;
        if (err > V2_FULL_AUTH_FRACTION) p = 1.0;
        else if (err < -V2_FULL_AUTH_FRACTION) p = 0.0;
        else p = err >= 0.0 ? center + V2_UPPER_MARGIN : center - V2_LOWER_MARGIN;
        if (!inBand || v2Hold || salvoHold || pulseFraction > 0.0 || adaptHoldClock.seconds() < ADAPT_HOLD_SEC) v2SettleClock.reset();
        if (ADAPT_ENABLED && dt > 0.0 && v2SettleClock.seconds() >= V2_SETTLE_SEC) {
            v2AvgErr += Math.min(1.0, dt / Math.max(0.05, V2_AVG_TAU_SEC)) * (errTicks - v2AvgErr);
            v2Trim = Math.max(-V2_TRIM_MAX, Math.min(V2_TRIM_MAX, v2Trim + v2AvgErr / (V2_KV * volts) * dt / Math.max(0.1, V2_TRIM_TAU_SEC)));
        }
        if (pulseFraction > 0.0) p = p + pulseFraction * (1.0 - Math.max(0.0, p));
        return Math.max(0.0, Math.min(1.0, p));
    }

    /** True once the speed sensor has been judged dead (latched for the rest of the run): the flywheel then runs open loop at a fixed power. */
    public boolean isEncoderLost() {
        return encoderLost;
    }

    public String getLostReason() {
        return lostReason;
    }

    /** The power for the lost-encoder mode: the base power, moved by the difference from the base speed. No battery compensation. */
    private double lostPower() {
        double p = LOST_BASE_POWER + (targetVelocity - LOST_BASE_SETPOINT) / OPEN_LOOP_TOP_SPEED;
        return p;
    }

    /** Judges the speed sensor dead: commanded hard for LOST_DETECT_SEC with the speed never reaching LOST_SPEED_MAX (an unplugged or reversed encoder). */
    private void detectEncoderLost() {
        boolean commanded = targetVelocity > 0.0 && lastPower >= LOST_POWER_MIN;
        if (!commanded || velocity >= LOST_SPEED_MAX || (LOST_NOT_WITH_AMPS > 0.0 && currentA >= LOST_NOT_WITH_AMPS)) {
            lostWindowActive = false;
            return;
        }
        if (!lostWindowActive) {
            lostWindowActive = true;
            lostTimer.reset();
        } else if (lostTimer.seconds() >= LOST_DETECT_SEC) {
            encoderLost = true;
            openLoop = true;
            openLoopSpinning = false;
            lostReason = String.format(java.util.Locale.US, "commanded %.2f for %.1f s with the speed under %.0f ticks/s (now %.0f)",
                    lastPower, lostTimer.seconds(), LOST_SPEED_MAX, velocity);
        }
    }

    /** In the encoder-lost mode: the speed reads again (LOST_RECOVER_FRACTION of the target or more for LOST_RECOVER_SEC), so the closed loop is used again. See LOST_RECOVER_ENABLED. */
    private void detectRecovery() {
        if (targetVelocity <= 0.0 || velocity < targetVelocity * LOST_RECOVER_FRACTION) {
            recoverWindowActive = false;
            return;
        }
        if (!recoverWindowActive) {
            recoverWindowActive = true;
            recoverTimer.reset();
        } else if (recoverTimer.seconds() >= LOST_RECOVER_SEC) {
            recoveries++;
            encoderLost = false;
            openLoop = false;
            openLoopSpinning = false;
            lostWindowActive = false;
            recoverWindowActive = false;
            recoveredNote = String.format(java.util.Locale.US, "the speed has read %.0f ticks/s or more for %.1f s (now %.0f of %.0f): closed loop again (recovery %d of at most %d this run)",
                    targetVelocity * LOST_RECOVER_FRACTION, recoverTimer.seconds(), velocity, targetVelocity, recoveries, LOST_MAX_RECOVERIES);
        }
    }

    /** One line when the flywheel has just left the encoder-lost mode (else null); returns it once. For the run log. */
    public String takeRecoveredNote() {
        String n = recoveredNote;
        recoveredNote = null;
        return n;
    }

    /**
     * Frees an element wedged in the wheel: no power for JAM_COAST_SEC, then reversePower (negative = backward) for reverseSec, then the normal control again. The stall of a jam is also what the
     * encoder-lost detector looks for, and this ends the full power before it can say so. Built 2026-12-05; its first release on the robot was in the TeleOp of 2026-12-05 21:29 (hub clock).
     */
    public void startJamRelease(double reversePower, double reverseSec) {
        startJamRelease(reversePower, reverseSec, JAM_COAST_SEC);
    }

    /** The same with its own coast time (the power off while the pusher arm backs away from the element, 2026-12-07). */
    public void startJamRelease(double reversePower, double reverseSec, double coastSec) {
        jamPhase = 1;
        jamReversePower = Math.max(-1.0, Math.min(0.0, reversePower));
        jamReverseSec = Math.max(0.0, reverseSec);
        jamCoastSec = Math.max(0.0, coastSec);
        jamClock.reset();
        lostWindowActive = false;
    }

    /**
     * A jam that could not be freed (2026-12-07, built, not run): true keeps the wheel OFF (power 0 whatever the setpoint), not ready, and the encoder-lost test silent, so a wheel that is only wedged is not
     * driven against the element at full power (the 22:36 run) and is not called a dead encoder. False returns control to the normal loop.
     */
    public void setJamHold(boolean on) {
        if (on == jamHold) return;
        jamHold = on;
        lostWindowActive = false;
    }

    public boolean isJamHold() {
        return jamHold;
    }

    /** True while a jam release (the coast and the reverse) is running. */
    public boolean isJamRelease() {
        return jamPhase != 0;
    }

    /** Call once per loop. Reads the encoder once, up front; getVelocity() and the filter use that reading. */
    public void update() {
        final double coastLimit = coastAboveRequest;   // a one-loop request: used by this update only, the caller asks again every loop
        coastAboveRequest = Double.NaN;
        long readStart = System.nanoTime();
        velocity = ENCODER_SIGN * motor.getVelocity();
        readSeconds = 0.5e-9 * (readStart + System.nanoTime());
        positionTicks = (int) Math.round(ENCODER_SIGN * motor.getCurrentPosition());   // the same bulk read as the speed (AUTO bulk caching): no extra hub call
        if (jamPhase != 0) {
            lostWindowActive = false;
            if (jamPhase == 1 && jamClock.seconds() >= jamCoastSec) {
                jamPhase = 2;
                jamClock.reset();
            } else if (jamPhase == 2 && jamClock.seconds() >= jamReverseSec) {
                jamPhase = 0;
            }
        }
        if (jamPhase == 0 && !jamHold && LOST_DETECT_ENABLED && !encoderLost && !openLoop && manualPower < 0.0) detectEncoderLost();
        else if (LOST_RECOVER_ENABLED && encoderLost && recoveries < LOST_MAX_RECOVERIES) detectRecovery();
        if (currentWanted || currentEveryLoop || currentTimer.milliseconds() > CURRENT_REFRESH_MS) {
            currentWanted = false;
            currentA = motor.getCurrent(CurrentUnit.AMPS);
            // followerCurrentA = follower != null ? follower.getCurrent(CurrentUnit.AMPS) : 0.0;   // fly_follow
            currentTimer.reset();
        }
        windowSum += velocity - window[windowIndex];
        window[windowIndex] = velocity;
        windowIndex = (windowIndex + 1) % FILTER_SAMPLES;

        if (jamPhase != 0) {
            setPower(jamPhase == 1 ? 0.0 : jamReversePower);
            return;
        }
        if (jamHold) {
            setPower(0.0);
            return;
        }
        if (manualPower >= 0.0) {
            setPower(manualPower);
            return;
        }
        if (targetVelocity <= 0.0) {
            openLoopSpinning = false;
        } else if (openLoop && !openLoopSpinning) {
            openLoopSpinning = true;
            openLoopTimer.reset();
        }

        if (braking && !(isSeededV2() && targetVelocity > 0.0 && !openLoop)) setBraking(false, velocity);   // never left in BRAKE outside the V2 law
        if (coasting && !(isSeededV2() && targetVelocity > 0.0 && !openLoop)) setCoasting(false, velocity, Double.NaN, "outside the V2 law");
        if (targetVelocity <= 0.0) {
            setPower(0.0);
        } else if (openLoop) {
            setPower(Math.max(0.0, Math.min(1.0, encoderLost ? lostPower() : targetVelocity / OPEN_LOOP_TOP_SPEED)));
        } else if (isSeededBand()) {
            setPower(seededPower(velocity));
        } else if (isSeededV2()) {
            boolean coast = !Double.isNaN(coastLimit) && !encoderLost && velocity > coastLimit;
            setCoasting(coast, velocity, coastLimit, Double.isNaN(coastLimit) ? "no longer asked" : "under the limit");
            boolean high = !coast && V2_BRAKE_WHEN_HIGH && brakeAllowed && velocity > targetVelocity * LAUNCH_BAND_HIGH_FRACTION + V2_BRAKE_RELEASE_ABOVE;
            setBraking(high, velocity);   // a coast is never a brake: FLOAT
            double p = seededV2Power(velocity);   // run every loop (its trim and clocks) even while braking or coasting
            setPower(high || coast ? 0.0 : p);
        } else if (isModel()) {
            model.setArmed(boost, boostNectar);
            setPower(model.step(readSeconds, positionTicks, batteryVolts, targetVelocity));
        } else if (velocity > targetVelocity) {
            setPower(Math.max(0.0, Math.min(1.0, FEED_FORWARD)));
        } else {
            setPower(1.0);
        }
    }

    /** The motor command last written, 0 to 1 (the bang-bang switches it between 1.0 and FEED_FORWARD, so average it over time). */
    public double getLastPower() {
        return lastPower;
    }

    /** Motor current as of the last refresh (a few times a second for the display; with the next update after {@link #requestCurrentRead}). */
    public double getCurrentAmps() {
        return currentA;
    }

    /**
     * The next update() reads the motor current whatever the display's refresh time says (one more hub read in that loop). For the coordinator's flywheel jam test, which tells a stopped wheel (stall
     * current) from a spinning wheel whose encoder has stopped reading (2026-12-07); asked only while the speed reads near 0 at full power.
     */
    public void requestCurrentRead() {
        currentWanted = true;
    }

    /**
     * Read the motor current on every update while on (one more blocking hub call a loop), instead of every CURRENT_REFRESH_MS. The coordinator turns it on for the length of a salvo
     * (Mechanisms.CURRENT_EVERY_LOOP_IN_SALVO, 2026-12-08), so the log's fly_amps shows each element entering the wheel (specs/logging.md, the exit check).
     */
    public void setCurrentEveryLoop(boolean on) {
        currentEveryLoop = on;
    }

    /** The encoder's count as read with the speed this loop (after ENCODER_SIGN), for the log. */
    public int getPositionTicks() {
        return positionTicks;
    }

    public void log(Telemetry telemetry) {
        telemetry.addData("Flywheel target (ticks/s)", "%.0f", targetVelocity);
        telemetry.addData("Flywheel velocity (ticks/s)", "%.0f   filtered %.0f", getVelocity(), getFilteredVelocity());
        telemetry.addData("Flywheel ready", isReady());
        telemetry.addData("Flywheel power (+/-%FS)", "%.2f", lastPower);
        telemetry.addData("Flywheel current (A)", "%.2f", getCurrentAmps());
        // fly_follow
        // telemetry.addData("Flywheel power (+/-%FS)", "%.2f   (%s)", lastPower, follower != null ? "2 motors" : "1 motor");
        // telemetry.addData("Flywheel current (A)", "%.2f%s", getCurrentAmps(), follower != null
        //         ? String.format("   follower %.2f", followerCurrentA) : "");
        if (encoderLost) {
            telemetry.addLine("FLYWHEEL ENCODER LOST: open loop at a fixed power (" + lostReason + ")");
        } else if (openLoop) {
            telemetry.addLine("FLYWHEEL OPEN LOOP (override): the speed sensor is ignored");
        }
    }

    /** Action: set the target and finish as soon as the flywheel is ready, or after the timeout. */
    public Action spinUp(double ticksPerSecond, double timeoutSeconds) {
        return new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                    setTargetVelocity(ticksPerSecond);
                }
                packet.put("flywheel/velocity", getFilteredVelocity());
                packet.put("flywheel/target", targetVelocity);
                return !isReady() && timer.seconds() < timeoutSeconds;
            }
        };
    }

    /** Action: set the target and finish in the same loop (does not wait for speed). */
    public Action setTarget(double ticksPerSecond) {
        return new InstantAction(() -> setTargetVelocity(ticksPerSecond));
    }

    /** Action: stop the flywheel. */
    public Action stopAction() {
        return new InstantAction(this::stop);
    }
}
