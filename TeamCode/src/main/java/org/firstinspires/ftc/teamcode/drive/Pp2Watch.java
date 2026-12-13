package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * PP2, A SECOND PINPOINT AS A HEADING WITNESS (2026-12-13, the user; TeleOp only, LOG ONLY, built, NOT run). An old Pinpoint with no pods, hub config name "pp2", on its own I2C bus,
 * read every loop with the heading-only read (ReadData.ONLY_UPDATE_HEADING). Nothing acts on it: it is there to see WHEN the main Pinpoint (or pp2 itself) jumps.
 *
 * Logged: the sample columns {@link #SAMPLE_COLUMNS}; an event PP2 STEP when the main Pinpoint's heading minus pp2's changes by STEP_DEG or more within STEP_WINDOW_SEC (one of them
 * jumped; the hub IMU column tells which); PP2 FROZEN when pp2 returns the same heading for FROZEN_READS reads or more while the main Pinpoint turns faster than FROZEN_TURN_DPS;
 * a PP2 HEALTH line every minute (read time, steps, freezes, its status and device loop time from one full read). A missing or failing pp2 is logged once and then skipped.
 * reanchor() after every deliberate heading set of the main Pinpoint (wall snap, corner square, reseed, HEADING ADOPTED), so those are not counted as steps.
 */
@Config
public final class Pp2Watch {

    public static boolean ENABLED = true;
    public static double STEP_DEG = 3.0;
    /** 2026-12-13 (user, after Q47): the step threshold grows with the main turn rate: STEP_DEG + |turn| x STEP_LAG_SEC (the two devices are read a few ms apart, so a fast turn alone
     *  makes 3-5 deg; Q47 had about 14 such lines at 63-244 deg/s). 0.025 s: 6 deg at 120 deg/s, 9 at 240; Q47's two real jumps (-9.8 at 87 deg/s, -6.4 then -3.2 at 123) still show. */
    public static double STEP_LAG_SEC = 0.025;
    /** 2026-12-13 (user, after Q47: pp2 drifted a steady -21 deg over the TeleOp against the hub, about 0.18 deg/s, an uncalibrated gyro): recalibrate pp2's IMU in INIT, when it is
     *  built (the robot cannot move in INIT); its heading is not trusted until IMU_CAL_SEC later. The main Pinpoint is not touched. */
    public static boolean RECALIBRATE_AT_INIT = true;
    public static double IMU_CAL_SEC = 0.5;
    public static double STEP_WINDOW_SEC = 0.5;
    public static int FROZEN_READS = 4;
    public static double FROZEN_TURN_DPS = 30.0;
    public static double STATUS_EVERY_SEC = 1.0;   // one full read (status, device loop time) this often; the heading-only read every other loop

    public static final String SAMPLE_COLUMNS = "pp2_hdg_deg,pp2_minus_pp_deg,pp2_read_us,pp2_same_reads";

    private GoBildaPinpointDriver pp2 = null;
    private boolean failed = false;
    private String status = "-";
    private double loopUs = Double.NaN;
    private double headingDeg = Double.NaN, lastRawDeg = Double.NaN;
    private int sameReads = 0;
    private double readUs = Double.NaN;
    // the step watch: the difference main - pp2 a little while ago
    private double refDiffDeg = Double.NaN;
    private long refNs = 0L, lastStatusNs = 0L, minuteNs = 0L;
    private boolean frozenLogged = false;
    private int steps = 0, freezes = 0, reads = 0, minuteReads = 0;
    private double minuteReadUsSum = 0.0, minuteReadUsMax = 0.0;
    private long calUntilNs = 0L;

    public Pp2Watch(HardwareMap hardwareMap) {
        if (!ENABLED) {
            RunLog.event("PP2 off (Pp2Watch.ENABLED false)");
            failed = true;
            return;
        }
        try {
            pp2 = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pp2");
        } catch (RuntimeException e) {
            pp2 = null;
        }
        if (pp2 == null) {
            RunLog.event("PP2 not in the hub config (no device named pp2): nothing logged");
            failed = true;
            return;
        }
        try {
            pp2.update();
            status = String.valueOf(pp2.getDeviceStatus());
            loopUs = pp2.getLoopTime();
            RunLog.event(String.format(Locale.US, "PP2 found: status %s, heading %.2f deg, device loop %.0f us, firmware %d (LOG ONLY, heading read every loop)",
                    status, pp2.getHeading(AngleUnit.DEGREES), loopUs, pp2.getDeviceVersion()));
            if (RECALIBRATE_AT_INIT) {
                pp2.recalibrateIMU();
                calUntilNs = System.nanoTime() + (long) (IMU_CAL_SEC * 1e9);
                RunLog.event(String.format(Locale.US, "PP2 IMU RECALIBRATION started in INIT (the robot must be still; the main Pinpoint is not touched); pp2 not compared for %.1f s", IMU_CAL_SEC));
            }
        } catch (RuntimeException e) {
            fail("the first read", e);
        }
        minuteNs = System.nanoTime();
    }

    private void fail(String when, RuntimeException e) {
        failed = true;
        RunLog.event("PP2 FAILED at " + when + " (" + e.getClass().getSimpleName() + ": " + e.getMessage() + "): no more pp2 reads this run");
    }

    /** True while pp2 is being read. */
    public boolean active() {
        return !failed;
    }

    /** Once per loop, after the main pose update. mainHeadingDeg: the main Pinpoint's heading; mainTurnDps: its turn rate (NaN if unknown). */
    public void update(double mainHeadingDeg, double mainTurnDps) {
        if (failed) return;
        long now = System.nanoTime();
        if (now < calUntilNs) return;   // pp2's IMU is still calibrating
        double raw;
        try {
            long t0 = System.nanoTime();
            if (now - lastStatusNs >= (long) (STATUS_EVERY_SEC * 1e9)) {
                pp2.update();
                status = String.valueOf(pp2.getDeviceStatus());
                loopUs = pp2.getLoopTime();
                lastStatusNs = now;
            } else {
                pp2.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);
            }
            raw = pp2.getHeading(AngleUnit.DEGREES);
            readUs = (System.nanoTime() - t0) / 1e3;
        } catch (RuntimeException e) {
            fail("a loop read", e);
            return;
        }
        reads++;
        minuteReads++;
        minuteReadUsSum += readUs;
        minuteReadUsMax = Math.max(minuteReadUsMax, readUs);

        // frozen: the same value read after read while the main Pinpoint turns
        if (raw == lastRawDeg) sameReads++;
        else {
            if (frozenLogged) RunLog.event(String.format(Locale.US, "PP2 unfrozen after %d identical reads", sameReads + 1));
            sameReads = 0;
            frozenLogged = false;
        }
        lastRawDeg = raw;
        headingDeg = raw;
        if (!frozenLogged && sameReads + 1 >= FROZEN_READS && !Double.isNaN(mainTurnDps) && Math.abs(mainTurnDps) >= FROZEN_TURN_DPS) {
            frozenLogged = true;
            freezes++;
            RunLog.event(String.format(Locale.US, "PP2 FROZEN: %d identical reads (%.2f deg) while the main Pinpoint turns %.0f deg/s", sameReads + 1, raw, mainTurnDps));
        }

        // a step in main - pp2 within the window
        if (Double.isNaN(mainHeadingDeg)) return;
        double diff = wrap(mainHeadingDeg - raw);
        if (Double.isNaN(refDiffDeg)) {
            refDiffDeg = diff;
            refNs = now;
        } else {
            double change = wrap(diff - refDiffDeg);
            double stepDeg = STEP_DEG + (Double.isNaN(mainTurnDps) ? 0.0 : Math.abs(mainTurnDps) * STEP_LAG_SEC);
            if (Math.abs(change) >= stepDeg) {
                steps++;
                RunLog.event(String.format(Locale.US, "PP2 STEP: main Pinpoint minus pp2 changed %+.1f deg in %.2f s (now %+.1f); main %.2f deg, pp2 %.2f deg, main turn %.0f deg/s (threshold %.1f)",
                        change, (now - refNs) / 1e9, diff, mainHeadingDeg, raw, mainTurnDps, stepDeg));
                refDiffDeg = diff;
                refNs = now;
            } else if (now - refNs >= (long) (STEP_WINDOW_SEC * 1e9)) {
                refDiffDeg = diff;   // slow drift between the two is not a step
                refNs = now;
            }
        }

        if (now - minuteNs >= 60_000_000_000L) logHealth("last minute");
    }

    /** After a deliberate heading set of the main Pinpoint (snap, square, reseed, adoption): not a step. */
    public void reanchor(String why) {
        refDiffDeg = Double.NaN;
    }

    private void logHealth(String what) {
        RunLog.event(String.format(Locale.US, "PP2 HEALTH %s: %d reads, read %.2f ms mean, %.2f ms longest; %d step(s), %d freeze(s) in all; status %s, device loop %.0f us",
                what, minuteReads, minuteReads == 0 ? 0.0 : minuteReadUsSum / minuteReads / 1e3, minuteReadUsMax / 1e3, steps, freezes, status, loopUs));
        minuteReads = 0;
        minuteReadUsSum = 0.0;
        minuteReadUsMax = 0.0;
        minuteNs = System.nanoTime();
    }

    /** At the end of the run. */
    public void logSummary() {
        if (pp2 == null) return;
        logHealth("at the end (" + reads + " reads in all)");
    }

    /** One sample row of {@link #SAMPLE_COLUMNS} (empty fields while pp2 is missing). */
    public String sampleRow(double mainHeadingDeg) {
        if (failed || Double.isNaN(headingDeg)) return ",,,";
        return String.format(Locale.US, "%.2f,%.2f,%.0f,%d", headingDeg, Double.isNaN(mainHeadingDeg) ? Double.NaN : wrap(mainHeadingDeg - headingDeg), readUs, sameReads);
    }

    private static double wrap(double deg) {
        deg = (deg + 180.0) % 360.0;
        if (deg < 0) deg += 360.0;
        return deg - 180.0;
    }
}
