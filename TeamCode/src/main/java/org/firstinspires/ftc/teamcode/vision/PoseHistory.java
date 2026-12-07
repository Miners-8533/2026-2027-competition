package org.firstinspires.ftc.teamcode.vision;

/**
 * THE ROBOT'S RECENT POSES (2026-12-06, the floor map; specs/vision.md section 7): a camera picture is about 57 ms old when the robot reads it, so the pose that belongs to it is the one the robot had
 * when the picture was TAKEN. This keeps the last poses with their times and gives the pose at an earlier moment, interpolated, with the speed and the turn rate there. Pure: no hardware, no SDK.
 */
public final class PoseHistory {

    private final long[] tNs;
    private final double[] x, y, h;
    private int next = 0, count = 0;

    public PoseHistory(int size) {
        tNs = new long[size];
        x = new double[size];
        y = new double[size];
        h = new double[size];
    }

    /** One pose per loop: the time it was read (System.nanoTime) and the pose (inches, radians). */
    public void add(long timeNs, double xIn, double yIn, double headingRad) {
        tNs[next] = timeNs;
        x[next] = xIn;
        y[next] = yIn;
        h[next] = headingRad;
        next = (next + 1) % tNs.length;
        if (count < tNs.length) count++;
    }

    public int size() {
        return count;
    }

    private int index(int back) {   // back = 0 is the newest
        return ((next - 1 - back) % tNs.length + tNs.length) % tNs.length;
    }

    /**
     * The pose at this time, into {@code out} as {x, y, heading (rad), vx, vy (in/s, field frame), turn rate (rad/s)}. Between two kept poses it is interpolated (the heading the short way round); before the
     * oldest or after the newest it is that pose. The rates are those of the pair of poses around the time. False when nothing is kept yet.
     */
    public boolean at(long timeNs, double[] out) {
        if (count == 0) return false;
        if (count == 1) {
            int i = index(0);
            set(out, x[i], y[i], h[i], 0.0, 0.0, 0.0);
            return true;
        }
        // the pair around the time: newer is the first kept pose at or after it
        int newer = 0;
        for (int back = 0; back < count - 1; back++) {
            newer = back;
            if (tNs[index(back + 1)] <= timeNs) break;
        }
        int a = index(newer + 1), b = index(newer);
        double dt = (tNs[b] - tNs[a]) / 1e9;
        double dh = wrap(h[b] - h[a]);
        double vx = dt > 1e-6 ? (x[b] - x[a]) / dt : 0.0, vy = dt > 1e-6 ? (y[b] - y[a]) / dt : 0.0, w = dt > 1e-6 ? dh / dt : 0.0;
        double f = dt > 1e-6 ? (timeNs - tNs[a]) / 1e9 / dt : 1.0;
        f = Math.max(0.0, Math.min(1.0, f));
        set(out, x[a] + f * (x[b] - x[a]), y[a] + f * (y[b] - y[a]), wrap(h[a] + f * dh), vx, vy, w);
        return true;
    }

    private static void set(double[] out, double x, double y, double h, double vx, double vy, double w) {
        out[0] = x;
        out[1] = y;
        out[2] = h;
        out[3] = vx;
        out[4] = vy;
        out[5] = w;
    }

    public static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2.0 * Math.PI;
        while (rad < -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }
}
