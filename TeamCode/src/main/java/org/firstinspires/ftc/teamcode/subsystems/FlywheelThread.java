package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.locks.LockSupport;

/**
 * The flywheel in its OWN PACED THREAD (2026-12-09, user; built, NOT run): every periodMs it reads the flywheel's encoder count (one position command, the time of the read taken around it), the
 * battery every BATTERY_MS, runs {@link ModelFlywheelLaw} and writes the power. Nothing else may drive the motor while it runs (the caller stops calling {@link Flywheel#update}). The main loop
 * sets the target and the element window (volatile fields) and drains the samples to the log ({@link #drainToLog}, one `FT` event line a loop).
 *
 * The hub link is shared: the flywheel is on the expansion hub with the pusher, so these reads queue with the main loop's. The stats ({@link #stats}) give the real period, its worst, how many
 * periods ran late (over 1.5 x), and the read's own time, so the cost to the main loop can be set against the gain. Bulk caching should be OFF on that hub (the caller's job), so a read here
 * is its own small command and never returns another thread's cached values.
 */
public class FlywheelThread {

    public static double BATTERY_MS = 50.0;

    private final DcMotorEx motor;
    private final VoltageSensor battery;
    private final ModelFlywheelLaw law;
    private final long periodNs;
    private final ConcurrentLinkedQueue<String> samples = new ConcurrentLinkedQueue<>();
    private volatile boolean running = false;
    private volatile double target = 0.0;
    private volatile boolean armed = false, nectar = false;
    private volatile double lastSpeed = Double.NaN, lastPower = 0.0, lastBattery = 12.0;
    private volatile String error = null;
    private Thread thread;

    // stats (written by the thread only)
    private volatile long n = 0, late = 0;
    private volatile double sumPeriodMs = 0, maxPeriodMs = 0, sumReadMs = 0, maxReadMs = 0;

    public FlywheelThread(DcMotorEx motor, VoltageSensor battery, ModelFlywheelLaw law, double periodMs) {
        this.motor = motor;
        this.battery = battery;
        this.law = law;
        this.periodNs = (long) (Math.max(1.0, periodMs) * 1e6);
    }

    public double periodMs() {
        return periodNs / 1e6;
    }

    public void setTarget(double ticksPerSecond) {
        target = ticksPerSecond;
    }

    public void setArmed(boolean on, boolean nectarKind) {
        armed = on;
        nectar = nectarKind;
    }

    public double getSpeed() {
        return lastSpeed;
    }

    public double getPower() {
        return lastPower;
    }

    public String getError() {
        return error;
    }

    public boolean isRunning() {
        return running;
    }

    public void start() {
        if (running) return;
        running = true;
        law.reset();
        thread = new Thread(this::loop, "FlywheelThread");
        thread.setPriority(Thread.MAX_PRIORITY);
        thread.setDaemon(true);
        thread.start();
    }

    /** Stops the thread and waits for it (at most 0.2 s); the power is left at 0. */
    public void stop() {
        running = false;
        if (thread != null) {
            try {
                thread.join(200);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
        try {
            motor.setPower(0.0);
        } catch (RuntimeException ignored) {
        }
        lastPower = 0.0;
    }

    private void loop() {
        long next = System.nanoTime();
        long prevStart = 0L, lastBatNs = 0L;
        double written = Double.NaN;
        try {
            while (running) {
                long start = System.nanoTime();
                if (prevStart != 0L) {
                    double per = (start - prevStart) / 1e6;
                    sumPeriodMs += per;
                    if (per > maxPeriodMs) maxPeriodMs = per;
                    if (per > 1.5 * periodNs / 1e6) late++;
                    n++;
                }
                prevStart = start;
                long r0 = System.nanoTime();
                int c = motor.getCurrentPosition();
                long r1 = System.nanoTime();
                double readMs = (r1 - r0) / 1e6;
                sumReadMs += readMs;
                if (readMs > maxReadMs) maxReadMs = readMs;
                if (battery != null && (r1 - lastBatNs) / 1e6 >= BATTERY_MS) {
                    lastBatNs = r1;
                    try {
                        double v = battery.getVoltage();
                        if (v > 5.0) lastBattery = v;
                    } catch (RuntimeException ignored) {
                    }
                }
                double t = 0.5e-9 * (r0 + r1);
                long ticks = Math.round(Flywheel.ENCODER_SIGN * c);
                law.setArmed(armed, nectar);
                double p = law.step(t, ticks, lastBattery, target);
                if (p != written) {
                    motor.setPower(p);
                    written = p;
                }
                lastPower = p;
                lastSpeed = law.getSpeed();
                double logT = RunLog.seconds() - (System.nanoTime() - 0.5 * (r0 + r1)) / 1e9;
                samples.add(String.format(Locale.US, "%.4f,%d,%.3f,%s", logT, ticks, lastBattery, law.row(t)));
                next += periodNs;
                long now = System.nanoTime();
                if (next < now) next = now;   // late: no catch-up burst
                else LockSupport.parkNanos(next - now);
            }
        } catch (Throwable e) {
            error = e.toString();
            running = false;
            try {
                motor.setPower(0.0);
            } catch (RuntimeException ignored) {
            }
        }
    }

    /** Writes the samples since the last call as one `FT` event line (t_rd,ticks,bat,speed,ff,pi,drive,power,armed,pulse_v; ';' between samples). Call from the main loop. */
    public void drainToLog() {
        StringBuilder b = new StringBuilder();
        String s;
        int k = 0;
        while ((s = samples.poll()) != null) {
            if (k++ > 0) b.append(';');
            b.append(s);
        }
        if (k > 0) RunLog.event("FT " + b);
    }

    /** The real period, its worst, the late share, and the encoder read's time. */
    public String stats() {
        long nn = Math.max(1, n);
        return String.format(Locale.US, "asked %.1f ms: %d periods, mean %.2f ms, worst %.1f ms, %d late (over 1.5 x, %.1f %%); encoder read mean %.2f ms, worst %.1f ms",
                periodNs / 1e6, n, sumPeriodMs / nn, maxPeriodMs, late, 100.0 * late / nn, sumReadMs / nn, maxReadMs);
    }

    public void resetStats() {
        n = late = 0;
        sumPeriodMs = maxPeriodMs = sumReadMs = maxReadMs = 0;
    }
}
