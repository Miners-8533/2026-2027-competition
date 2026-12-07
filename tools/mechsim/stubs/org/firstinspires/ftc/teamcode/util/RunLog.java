package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * PC stub of the robot's RunLog for tools/mechsim: every event goes into {@link #LINES} with the SIMULATED time, as "E,time,text" (the robot's own log format), and the harness appends the sample rows,
 * so the list is the trace of a scripted run. Nothing is written to a file. The sampler is only stored: the harness asks for a row when it wants one ({@link #sampleRow}).
 */
public final class RunLog {
    public enum Kind { AUTO, TELEOP, BRINGUP, VERIFY }

    public interface RowSource {
        String row();
    }

    public static final List<String> LINES = new ArrayList<>();
    public static double volts = 12.8;
    private static RowSource source;
    private static String columns = "";

    private RunLog() {}

    public static void open(Kind kind, String opModeName, HardwareMap hardwareMap) {}

    public static void started() {}

    public static void close() {}

    public static void close(String reason) {}

    public static void crash(Throwable t) {
        LINES.add(String.format(Locale.US, "E,%.3f,CRASH: %s", ElapsedTime.now, t));
    }

    public static void event(String text) {
        LINES.add(String.format(Locale.US, "E,%.3f,%s", ElapsedTime.now, text));
    }

    public static void setSampler(String cols, long periodMs, RowSource src) {
        columns = cols;
        source = src;
    }

    public static String columns() {
        return columns;
    }

    public static String sampleRow() {
        return source == null ? "" : source.row();
    }

    public static void setBurst(boolean on) {}

    public static void tick() {}

    public static double seconds() {
        return ElapsedTime.now;
    }

    public static double batteryVolts() {
        return volts;
    }

    public static boolean isOpen() {
        return true;
    }

    public static void clear() {
        LINES.clear();
    }
}
