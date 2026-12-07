package org.firstinspires.ftc.teamcode.vision;

/**
 * ONE CAMERA PICTURE FOR THE FLOOR MAP (2026-12-06; specs/vision.md section 7): the blobs of one pipeline's result, with the robot's pose when the picture was TAKEN. It is what the robot logs (one MAPF line
 * per picture) and what the map is built from, on the robot and again on a PC from the log, so the two give the same map. Pure: no hardware, no SDK.
 *
 * THE LOG LINE (after "MAPF,"): seq, pipeline, t (s since the mapper started), picture age (ms), then the pose at the picture (x, y in, heading deg), the pose when it was read (x, y, heading), the speed
 * (vx, vy in/s, field frame) and the turn rate (deg/s) at the picture, the number of blobs, and for every blob tx, ty (deg, from the picture's center, right and up positive), its size in millionths of the
 * picture, and its width and height in pixels (0 when the camera does not send the corners).
 */
public final class FloorFrame {

    public static final String PREFIX = "MAPF,";

    public int seq, pipeline;
    public double tSec, ageMs;
    /** The pose when the picture was taken (inches, radians): the one the blobs are placed with. */
    public double x, y, hRad;
    /** The pose when the result was read: where the robot is now (the floor under it is empty). */
    public double readX, readY, readHRad;
    /** At the picture: the speed over the field (in/s) and the turn rate (rad/s). */
    public double vxInS, vyInS, wRadS;
    /** Per blob: degrees from the picture's center, the size as a fraction of the picture (0 = not given), the pixel width and height (NaN = not sent). */
    public double[] tx = new double[0], ty = new double[0], area = new double[0], wPx = new double[0], hPx = new double[0];

    public int blobs() {
        return tx.length;
    }

    public String toLogLine() {
        StringBuilder sb = new StringBuilder(96 + 28 * tx.length);
        sb.append(PREFIX).append(seq).append(',').append(pipeline).append(',');
        fix(sb, tSec, 3).append(',');
        fix(sb, ageMs, 0).append(',');
        fix(sb, x, 2).append(',');
        fix(sb, y, 2).append(',');
        fix(sb, Math.toDegrees(hRad), 2).append(',');
        fix(sb, readX, 2).append(',');
        fix(sb, readY, 2).append(',');
        fix(sb, Math.toDegrees(readHRad), 2).append(',');
        fix(sb, vxInS, 1).append(',');
        fix(sb, vyInS, 1).append(',');
        fix(sb, Math.toDegrees(wRadS), 1).append(',');
        sb.append(tx.length);
        for (int i = 0; i < tx.length; i++) {
            sb.append(',');
            fix(sb, tx[i], 2).append(',');
            fix(sb, ty[i], 2).append(',');
            sb.append(Math.round(area[i] * 1e6)).append(',');
            sb.append(Double.isNaN(wPx[i]) ? 0 : Math.round(wPx[i])).append(',');
            sb.append(Double.isNaN(hPx[i]) ? 0 : Math.round(hPx[i]));
        }
        return sb.toString();
    }

    /** The frame of a log line's text (from "MAPF," on), or null when it is not one or is cut short. */
    public static FloorFrame parse(String text) {
        int at = text.indexOf(PREFIX);
        if (at < 0) return null;
        String[] p = text.substring(at + PREFIX.length()).trim().split(",");
        try {
            if (p.length < 14) return null;
            FloorFrame f = new FloorFrame();
            f.seq = Integer.parseInt(p[0]);
            f.pipeline = Integer.parseInt(p[1]);
            f.tSec = Double.parseDouble(p[2]);
            f.ageMs = Double.parseDouble(p[3]);
            f.x = Double.parseDouble(p[4]);
            f.y = Double.parseDouble(p[5]);
            f.hRad = Math.toRadians(Double.parseDouble(p[6]));
            f.readX = Double.parseDouble(p[7]);
            f.readY = Double.parseDouble(p[8]);
            f.readHRad = Math.toRadians(Double.parseDouble(p[9]));
            f.vxInS = Double.parseDouble(p[10]);
            f.vyInS = Double.parseDouble(p[11]);
            f.wRadS = Math.toRadians(Double.parseDouble(p[12]));
            int n = Integer.parseInt(p[13]);
            if (n < 0 || p.length < 14 + 5 * n) return null;
            f.tx = new double[n];
            f.ty = new double[n];
            f.area = new double[n];
            f.wPx = new double[n];
            f.hPx = new double[n];
            for (int i = 0; i < n; i++) {
                int o = 14 + 5 * i;
                f.tx[i] = Double.parseDouble(p[o]);
                f.ty[i] = Double.parseDouble(p[o + 1]);
                f.area[i] = Double.parseDouble(p[o + 2]) / 1e6;
                double w = Double.parseDouble(p[o + 3]), h = Double.parseDouble(p[o + 4]);
                f.wPx[i] = w > 0 ? w : Double.NaN;
                f.hPx[i] = h > 0 ? h : Double.NaN;
            }
            return f;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    /**
     * The frame as the log line keeps it (the line's rounding applied), so the robot's map and the PC's map from the log are built from the very same numbers. The robot maps this, not the unrounded frame.
     */
    public FloorFrame asLogged() {
        FloorFrame f = parse(toLogLine());
        return f != null ? f : this;
    }

    /** A number with a fixed count of decimals, without String.format (the line is built once per picture in the robot's loop). */
    static StringBuilder fix(StringBuilder sb, double v, int decimals) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return sb.append('0');
        long scale = 1;
        for (int i = 0; i < decimals; i++) scale *= 10;
        long r = Math.round(Math.abs(v) * scale);
        if (v < 0 && r != 0) sb.append('-');
        sb.append(r / scale);
        if (decimals > 0) {
            sb.append('.');
            String frac = Long.toString(r % scale);
            for (int i = frac.length(); i < decimals; i++) sb.append('0');
            sb.append(frac);
        }
        return sb;
    }
}
