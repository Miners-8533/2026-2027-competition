package org.firstinspires.ftc.teamcode.util;

/**
 * The one place the mechanisms read the wall clock (2026-12-07, user: a PC test of the mechanisms needs to control time). On the robot this IS System.nanoTime(): a static call the JIT inlines, no state, no switch.
 * The PC tests (tools/) compile a stub of this class in its place that returns simulated time, as the dash simulation does for ElapsedTime, so a scripted run gives the same output every time.
 * Timers that use the SDK's ElapsedTime need nothing: the PC stub of that class already runs on simulated time. Used by Mechanisms, ElementCounter, Pusher, Intake and BeamBreak; NOT by EntryCounter and
 * BeamThread (their own sampling threads, which the PC tests leave out) or by the logging and profiling classes.
 */
public final class Clock {
    private Clock() {
    }

    /** System.nanoTime() on the robot. */
    public static long nanoTime() {
        return System.nanoTime();
    }
}
