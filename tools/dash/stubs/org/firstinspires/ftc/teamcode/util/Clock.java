package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.ElapsedTime;

/** PC stub of util.Clock for the PC tests: the SIMULATED time (the same clock the ElapsedTime stub runs on), in nanoseconds. Never reads the wall clock. */
public final class Clock {
    private Clock() {
    }

    public static long nanoTime() {
        return (long) (ElapsedTime.now * 1e9);
    }
}
