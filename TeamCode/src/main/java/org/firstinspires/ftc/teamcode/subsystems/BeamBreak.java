package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Clock;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The digital BEAM BREAK in the reworked intake's singulated second stage (added 2026-12-03, user): it counts the elements that go through that stage. It is READ and COUNTED here and recorded in the log
 * (the {@code beam_blocked} and {@code beam_count} columns and one line per salvo, next to CS5's entry count); NOTHING in the match code acts on it yet (user, 2026-12-03: it counts the elements through the
 * stage, and CS5 stays the count the robot uses until the logs say otherwise; since 2026-12-06 the count in use is the counter on CS1 to CS4 and CS5 is off).
 *
 * The configuration name is {@link #DEVICE_NAME}: a Digital Device on the Control Hub's digital input 3 (the user, 2026-12-03; robot_design/hub-configuration.md). The polarity is NOT VERIFIED:
 * {@link #BLOCKED_IS_HIGH} says whether a broken beam reads HIGH; the Pit Check reports what the beam reads with the intake empty, and refuses a "blocked" reading there.
 *
 * It is read once per loop (a digital input comes with the hub's bulk read, so it costs no extra hub traffic), so a block shorter than one loop (about 25 to 30 ms when this was written, 33 to 45 ms in the TeleOps of 2026-12-05 and 06) can be missed; the shortest block seen is
 * kept ({@link #shortestBlockedMs}) so the logs show whether that happens. They do (2026-12-05), so a thread reads it faster: BeamThread, in the studies since 2026-12-05 and, logged only, in the match opmodes since 2026-12-06 (Mechanisms.BEAM_THREAD_ENABLED).
 */
@Config
public final class BeamBreak {

    /** The switch: false = the robot runs as if the beam break were not there (nothing is read). On by default: a name that is not in the hub configuration also means "not there", with a log line. */
    public static boolean BEAM_BREAK_PRESENT = true;
    /** The name of the digital device in the hub configuration (a digital channel); on the Control Hub's digital input 3. */
    public static String DEVICE_NAME = "beamBreak";
    /** True if a broken beam (an element in it) reads HIGH. NOT VERIFIED on the robot. */
    public static boolean BLOCKED_IS_HIGH = false;
    /**
     * The BEAM THREAD's count (BeamThread, 2026-12-06; built, NOT run in the TeleOp): a block that starts less than this many milliseconds after the last one ended is the SAME element (the beam flickers at an element's
     * edge: 3 to 7 ms blocks right beside a real 30 to 45 ms pass). Measured on the 29 labelled loads of the Mixed Salvo Tests of 2026-12-05 (109 elements, hand fed, robot standing): every block counted gave 16 loads right,
     * 11 high, 2 low; merged at 60 ms 21 right, 6 high, 2 low. 0 = every block counts.
     */
    public static double THREAD_MERGE_GAP_MS = 60.0;

    private final DigitalChannel channel;
    private boolean initialized = false;
    private boolean blocked = false;
    private int count = 0;
    private long blockedSinceNs = 0L;
    private double lastBlockedMs = Double.NaN;
    private double shortestBlockedMs = Double.NaN;

    private BeamBreak(DigitalChannel channel) {
        this.channel = channel;
        channel.setMode(DigitalChannel.Mode.INPUT);
    }

    /** The beam break on the configuration's {@link #DEVICE_NAME}, or null when the switch is off or there is no such device (the robot runs without it). */
    public static BeamBreak tryCreate(HardwareMap hardwareMap) {
        if (!BEAM_BREAK_PRESENT) {
            RunLog.event("BEAM BREAK SWITCHED OFF (BeamBreak.BEAM_BREAK_PRESENT is false): nothing is read");
            return null;
        }
        DigitalChannel c = hardwareMap.tryGet(DigitalChannel.class, DEVICE_NAME);
        if (c == null) {
            RunLog.event("BEAM BREAK not in the hub configuration (no digital device named '" + DEVICE_NAME + "'): the robot runs without it");
            return null;
        }
        return new BeamBreak(c);
    }

    /** Call once per loop: reads the beam and counts each time it goes from clear to blocked. */
    public void update() {
        boolean b = channel.getState() == BLOCKED_IS_HIGH;
        long now = Clock.nanoTime();
        if (!initialized) {
            initialized = true;
            blocked = b;
            blockedSinceNs = now;
            RunLog.event(String.format(Locale.US, "BEAM BREAK first reading: %s (the pin reads %s; a broken beam is HIGH: %s)", b ? "BLOCKED" : "clear", channel.getState() ? "HIGH" : "LOW", BLOCKED_IS_HIGH));
            return;
        }
        if (b && !blocked) {
            count++;
            blockedSinceNs = now;
            RunLog.event(String.format(Locale.US, "BEAM BREAK blocked #%d", count));
        } else if (!b && blocked) {
            lastBlockedMs = (now - blockedSinceNs) / 1e6;
            shortestBlockedMs = Double.isNaN(shortestBlockedMs) ? lastBlockedMs : Math.min(shortestBlockedMs, lastBlockedMs);
            RunLog.event(String.format(Locale.US, "BEAM BREAK clear after %.0f ms (shortest so far %.0f ms)", lastBlockedMs, shortestBlockedMs));
        }
        blocked = b;
    }

    /** True while the beam is broken. */
    public boolean isBlocked() {
        return blocked;
    }

    /** How many times the beam went from clear to blocked since the opmode started. */
    public int count() {
        return count;
    }

    public double shortestBlockedMs() {
        return shortestBlockedMs;
    }

    /** What the pin reads right now (true = HIGH), for the Pit Check. */
    public boolean rawState() {
        return channel.getState();
    }
}
