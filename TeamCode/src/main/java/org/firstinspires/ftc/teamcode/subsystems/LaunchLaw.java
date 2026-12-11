package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * THE LAUNCH LAW: ONE switch for the flywheel law and the map's meaning in the tuners, the competition TeleOp and the autos together (2026-12-10, user's hard rule: how a shot is
 * tuned must be how it is launched, both ways). Every opmode that launches through {@link Mechanisms} follows it; a bring-up test that sets its own law on the flywheel
 * (Shot Consistency Test, Mixed Salvo Test, Model Flywheel Test) keeps its own.
 *
 * <ul>
 *   <li>LEGACY (the default until 2026-12-10 evening): the old behaviour, unchanged. The tuners and the autos run the bang-bang, the competition TeleOp the seeded band
 *       ({@link Mechanisms#SEEDED_BAND_IN_TELEOP}); the map's speeds are used as tuned. (This is the known mismatch: the TeleOp runs about 11.5 ticks/s below the tuner.)</li>
 *   <li>SEEDED_V2: everything runs {@link Flywheel}'s SEEDED_V2 law (the characterized seed, a trim steered by the AVERAGED speed error so the hub's 20 ticks/s steps leave no
 *       stair, full-power pulses sized from the per-element loss at each predicted exit). The speeds are TRUE wheel speeds: a map tuned under the bang-bang is converted with
 *       {@link #bangToTrue} (where the bang-bang actually held the wheel: the step below the setpoint plus BANG_ABOVE_FLOOR), a map tuned under V2 is used as it is.</li>
 * </ul>
 * Built 2026-12-10, NOT run.
 */
@Config
public final class LaunchLaw {
    private LaunchLaw() {}

    public static final String LEGACY = "LEGACY", SEEDED_V2 = "SEEDED_V2";
    /** The flywheel mode names a map can be tuned under (LaunchGridData.TUNED_LAW). */
    public static final String TUNED_BANG = "BANG_BANG";

    /** LEGACY or SEEDED_V2. Change it here (the user does not use the dashboard). SEEDED_V2 from 2026-12-10 evening (user: "I want teleOp to be using the V2 algo along with auto as well",
     *  after the pollen Shot Consistency Test 191730: V2 flew highest and most repeatable salvo to salvo); LEGACY before. Not run in the competition opmodes. */
    public static String LAW = SEEDED_V2;

    /** The bang-bang's stair (jitter study 2026-12-10, 19 logs): the hub reads in steps of BANG_STEP and the bang-bang held the wheel at the step below its setpoint plus BANG_ABOVE_FLOOR. */
    public static double BANG_STEP = 20.0, BANG_ABOVE_FLOOR = 21.5;
    /** False uses a bang-bang map's speeds as they are under V2. OFF since 2026-12-10 evening (user: "yes, turn off the conversion"): TeleOp shots under V2 looked too hot. The
     *  conversion put the target 1.5 to 21.5 (about 11) above the map, and V2 also holds pollen 2 to 4 at the target where the old TeleOp law (seeded band) let them sag 10 to 35
     *  below it; the video study had V2 shots 2.4 in higher at the cell than the seeded band. Spot checks in the tuner under V2 follow. Built, not run. */
    public static boolean CONVERT_BANG_MAP = false;
    /** Added to every map speed, pollen and nectar, in the TeleOp, the autos and the Launch Grid Tuner alike (user, 2026-12-10 late: "the salvos are still looking a little hot, can we move them all
     *  down by 5 ticks per second"). The tuner writes its table values WITHOUT it (shot speed minus the offset), so tuned data never carries it twice. Built, not run. */
    public static double SPEED_OFFSET = -5.0;

    public static boolean isV2() {
        return SEEDED_V2.equals(LAW);
    }

    /**
     * The flywheel mode an opmode that launches through Mechanisms runs: null = the Flywheel's own CONTROL_MODE (the bang-bang). teleop = the opmode asked for the seeded band
     * ({@link Mechanisms#setSeededBandAllowed}, the competition TeleOp).
     */
    public static String flywheelMode(boolean teleop) {
        if (isV2()) return Flywheel.MODE_SEEDED_V2;
        return teleop && Mechanisms.SEEDED_BAND_IN_TELEOP ? "SEEDED_BAND" : null;
    }

    /** True when the element boost (or V2's pulses) runs in a one-sweep salvo. */
    public static boolean boostInSweep(boolean teleop) {
        return isV2() || (teleop && Mechanisms.SEEDED_BAND_IN_TELEOP);
    }

    /** The true wheel speed the bang-bang held for this setpoint. */
    public static double bangToTrue(double setpoint) {
        if (!(setpoint > 0.0)) return setpoint;
        return Math.floor(setpoint / BANG_STEP) * BANG_STEP + BANG_ABOVE_FLOOR;
    }

    /** A map speed for the launch law in force: converted when the map was tuned under the bang-bang and V2 runs; as tuned otherwise. */
    public static double mapSpeed(double tableSpeed, String tunedLaw) {
        return isV2() ? v2MapSpeed(tableSpeed, tunedLaw) : tableSpeed + SPEED_OFFSET;
    }

    /** The map speed SEEDED_V2 uses, whatever law is in force (converted when the map was tuned under the bang-bang): the Shot Consistency Test seeds its V2 mode with it (2026-12-10). */
    public static double v2MapSpeed(double tableSpeed, String tunedLaw) {
        if (CONVERT_BANG_MAP && TUNED_BANG.equals(tunedLaw)) return bangToTrue(tableSpeed) + SPEED_OFFSET;
        return tableSpeed + SPEED_OFFSET;
    }

    /** True when the map and the law do not belong together and nothing converts them (a V2-tuned map under LEGACY): logged as a warning. */
    public static boolean mismatch(String tunedLaw) {
        return !isV2() && !TUNED_BANG.equals(tunedLaw);
    }

    public static String describe() {
        return (isV2() ? String.format(java.util.Locale.US, "SEEDED_V2 everywhere (bang-bang maps converted: step %.0f + %.1f%s)", BANG_STEP, BANG_ABOVE_FLOOR, CONVERT_BANG_MAP ? "" : ", OFF")
                : "LEGACY (tuners and autos bang-bang, the TeleOp seeded band; maps as tuned)")
                + String.format(java.util.Locale.US, ", speed offset %+.0f", SPEED_OFFSET);   // tools/launchgrid/log_to_csv.py takes it back out of a tuner run's speeds
    }
}
