package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetSingleDIOInputCommand;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;
import java.util.concurrent.locks.LockSupport;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The BEAM THREAD of the Intake Count Study (2026-12-05), as a class of its own so the Mixed Salvo Test reads the beam break the same way (written 2026-12-05; in the Mixed Salvo Test runs from 20:03 that evening, hub clock): it reads the beam break's digital input every pollMs on its own thread and
 * keeps each change of state (with the time of the read) in a ring that the main loop drains into the log as `BEAM THREAD blocked #n at clock ...` and `BEAM THREAD clear after ... ms` lines. It sends the hub's single digital-input command itself
 * (LynxGetSingleDIOInputCommand to the module and pin named in the channel's connection info), so it never touches the bulk cache the main loop's reads share and every read is a fresh one; if that cannot be set up it falls back to channel.getState(), which
 * the bulk cache answers, and says so. The once-per-loop {@link BeamBreak} keeps counting beside it, so the two can be compared. The study's own copy (IntakeCountStudy.BeamThread) is unchanged.
 * Each read is one hub command (1 to 3 ms): {@link #setPaused} stops the reads (the arm moves and the flywheel is held with no element entering, so nothing needs counting then).
 *
 * 2026-12-06 (the competition TeleOp reads it through Mechanisms, logged only): {@link #mergedCount} counts blocks less than BeamBreak.THREAD_MERGE_GAP_MS apart as one element, and {@link #touch} is the way a coordinator
 * runs it: the first touch starts the thread and it ends by itself when the touches stop (the opmode ended), so no opmode has to remember to stop it. The opmodes that call {@link #start} and {@link #stop} themselves are unchanged.
 */
public final class BeamThread implements Runnable {
    private static final int RING = 4096;
    private final DigitalChannel channel;
    private final LynxModule module;   // null: the cached channel.getState() fallback
    private final int pin;
    private final String how;
    private final double pollMs;
    private volatile long originNs = System.nanoTime();
    private final long[] evT = new long[RING];
    private final boolean[] evBlocked = new boolean[RING];
    private final int[] evN = new int[RING];
    private volatile long evHead = 0L;   // events written (the thread)
    private long evTail = 0L;            // events drained (the OpMode thread)
    private long evDropped = 0L;
    private volatile boolean running = true;
    private volatile boolean paused = false;
    private volatile int count = 0, merged = 0;
    private long lastClearNs = 0L;                   // when the beam last went clear (the thread), for the merged count
    private volatile long lastTouchNs = 0L;          // 0: not run by touch(), the thread ends only on stop()
    private static final long TOUCH_EXIT_NS = 1_500_000_000L;
    private volatile boolean blockedNow = false;
    private volatile long samples = 0L, errors = 0L, late = 0L;
    private volatile double sumGapMs = 0.0, maxGapMs = 0.0, sumReadMs = 0.0, maxReadMs = 0.0;
    // the drain side
    private long blockedAtNs = 0L;
    private int durations = 0;
    private double shortestMs = Double.NaN, longestMs = Double.NaN;
    private Thread thread;
    private long lastStart = 0L;
    private Boolean prev = null;

    private BeamThread(DigitalChannel channel, HardwareMap hw, double pollMs) {
        this.channel = channel;
        this.pollMs = pollMs;
        LynxModule m = null;
        int p = -1;
        String info = "";
        try {
            info = channel.getConnectionInfo();
            Matcher mt = Pattern.compile("module (\\d+); digital port (\\d+)").matcher(info);
            if (mt.find()) {
                int addr = Integer.parseInt(mt.group(1));
                p = Integer.parseInt(mt.group(2));
                for (LynxModule lm : hw.getAll(LynxModule.class)) if (lm.getModuleAddress() == addr) m = lm;
            }
        } catch (Throwable ignored) {
            m = null;
        }
        module = m;
        pin = p;
        how = module != null ? String.format(Locale.US, "DIRECT hub command (module %d, digital pin %d)", module.getModuleAddress(), pin)
                : "CACHED channel.getState() (the module and pin could not be read from '" + info + "'): reads come from the bulk cache, so they are not faster than the loop's";
    }

    /** The reader for the configuration's beam break ({@link BeamBreak#DEVICE_NAME}), or null when the beam break is switched off or not in the configuration. Not started: call {@link #start}. */
    public static BeamThread tryCreate(HardwareMap hw, double pollMs) {
        if (!BeamBreak.BEAM_BREAK_PRESENT) return null;
        DigitalChannel c = hw.tryGet(DigitalChannel.class, BeamBreak.DEVICE_NAME);
        if (c == null) return null;
        c.setMode(DigitalChannel.Mode.INPUT);
        return new BeamThread(c, hw, pollMs);
    }

    public String how() {
        return how;
    }

    /** The clock of the log lines ("at clock") starts now. */
    public void markOrigin() {
        originNs = System.nanoTime();
    }

    public void start() {
        originNs = System.nanoTime();
        thread = new Thread(this, "beam break reader");
        thread.setDaemon(true);
        thread.start();
    }

    /**
     * Keeps the thread alive, and starts it on the first call or after it ended by itself: call it every loop. When the calls stop for 1.5 s (the opmode is over) the thread ends, so nothing talks to the hub after the opmode.
     * The clock of the log lines starts at the first call.
     */
    public void touch() {
        boolean first = lastTouchNs == 0L;
        lastTouchNs = System.nanoTime();
        if (thread == null || !thread.isAlive()) {
            if (first) originNs = lastTouchNs;
            running = true;
            lastStart = 0L;
            thread = new Thread(this, "beam break reader");
            thread.setDaemon(true);
            thread.start();
        }
    }

    /** True stops the reads (no hub traffic) until false again. */
    public void setPaused(boolean on) {
        paused = on;
    }

    public boolean isBlocked() {
        return blockedNow;
    }

    /** Clear-to-blocked changes seen since the start. */
    public int count() {
        return count;
    }

    /** The same with blocks less than BeamBreak.THREAD_MERGE_GAP_MS apart counted as one element. */
    public int mergedCount() {
        return merged;
    }

    public double pollMs() {
        return pollMs;
    }

    private boolean readHigh() throws Exception {
        if (module != null) return new LynxGetSingleDIOInputCommand(module, pin).sendReceive().getValue();
        return channel.getState();
    }

    /** One read of the beam: its state, the read's time and statistics, and a ring entry when the state changed. Never throws. */
    private void sampleOnce() {
        long t0 = System.nanoTime();
        try {
            boolean high = readHigh();
            long t1 = System.nanoTime();
            boolean blk = high == BeamBreak.BLOCKED_IS_HIGH;
            if (lastStart != 0L) {
                double gap = (t0 - lastStart) / 1e6;
                sumGapMs += gap;
                if (gap > maxGapMs) maxGapMs = gap;
                if (pollMs > 0.0 && gap > 2.0 * pollMs + 1.0) late++;
            }
            lastStart = t0;
            double rd = (t1 - t0) / 1e6;
            sumReadMs += rd;
            if (rd > maxReadMs) maxReadMs = rd;
            samples = samples + 1;
            if (prev == null) {
                prev = blk;
                blockedNow = blk;
            } else if (blk != prev) {
                prev = blk;
                blockedNow = blk;
                if (blk) {
                    count = count + 1;
                    if (lastClearNs == 0L || (t0 - lastClearNs) / 1e6 >= BeamBreak.THREAD_MERGE_GAP_MS) merged = merged + 1;   // else the same element again (a flicker at its edge)
                } else {
                    lastClearNs = t0;
                }
                int i = (int) (evHead % RING);
                evT[i] = t0;
                evBlocked[i] = blk;
                evN[i] = count;
                evHead = evHead + 1;
            }
        } catch (Throwable e) {
            errors = errors + 1;
        }
    }

    @Override
    public void run() {
        long next = System.nanoTime();
        while (running) {
            long touched = lastTouchNs;
            if (touched != 0L && System.nanoTime() - touched > TOUCH_EXIT_NS) break;   // run by touch() and the touches stopped: the opmode is over
            if (paused) {
                lastStart = 0L;   // a gap across a pause is not a late read
                LockSupport.parkNanos(2_000_000L);
                next = System.nanoTime();
                continue;
            }
            sampleOnce();
            if (pollMs > 0.0) {
                next += (long) (pollMs * 1e6);
                long now = System.nanoTime();
                if (next <= now) next = now;
                else LockSupport.parkNanos(next - now);
            } else {
                next = System.nanoTime();
            }
        }
    }

    /** Logs the changes of state since the last call (call it from the OpMode thread). */
    public void drainToLog() {
        long h = evHead;
        if (h - evTail > RING) {
            evDropped += h - evTail - RING;
            evTail = h - RING;
        }
        for (long k = evTail; k < h; k++) {
            int i = (int) (k % RING);
            double ts = (evT[i] - originNs) / 1e9;
            if (evBlocked[i]) {
                blockedAtNs = evT[i];
                RunLog.event(String.format(Locale.US, "BEAM THREAD blocked #%d at clock %.4f s", evN[i], ts));
            } else if (blockedAtNs != 0L) {
                double ms = (evT[i] - blockedAtNs) / 1e6;
                blockedAtNs = 0L;
                durations++;
                shortestMs = Double.isNaN(shortestMs) ? ms : Math.min(shortestMs, ms);
                longestMs = Double.isNaN(longestMs) ? ms : Math.max(longestMs, ms);
                RunLog.event(String.format(Locale.US, "BEAM THREAD clear after %.1f ms (at clock %.4f s; shortest %.1f, longest %.1f)", ms, ts, shortestMs, longestMs));
            }
        }
        evTail = h;
    }

    public String stats() {
        long n = samples;
        return String.format(Locale.US, "%s: %d reads, interval %.1f ms mean %.1f ms max (%d over twice the period), read %.2f ms mean %.1f ms max, errors %d, blocks %d (" + merged + " elements with blocks under " + BeamBreak.THREAD_MERGE_GAP_MS + " ms apart as one)%s, block lengths %s ms (shortest) to %s ms (longest), own thread, period asked %.1f ms%s",
                how, n, n > 1 ? sumGapMs / (n - 1) : 0.0, maxGapMs, late, n > 0 ? sumReadMs / n : 0.0, maxReadMs, errors, count, evDropped > 0 ? " (events dropped " + evDropped + ")" : "",
                Double.isNaN(shortestMs) ? "-" : String.format(Locale.US, "%.1f", shortestMs), Double.isNaN(longestMs) ? "-" : String.format(Locale.US, "%.1f", longestMs), pollMs, paused ? ", paused now" : "");
    }

    public void stop() {
        running = false;
        try {
            if (thread != null) thread.join(500);
        } catch (InterruptedException ignored) {
            Thread.currentThread().interrupt();
        }
    }
}
