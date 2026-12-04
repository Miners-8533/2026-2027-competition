package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * WHERE THE ROBOT STANDS in the camera calibration (2026-12-03, a prototype; specs/vision.md): the list of viewpoints of the Pollen Camera Calibration opmode, in the BLUE frame (red is the same turned 180 deg
 * about the field center). Pure geometry: no hardware and no SDK classes, so the opmode and the PC check (tools/vision) use the same list.
 *
 * The layout (the user's choices of 2026-12-03): the robot starts at the standard rear-wall auto start, the pollen lies on a tile seam crossing in our half, (0, 48). The robot takes a FIRST LOOK from a little
 * ahead of the start (it cannot turn with its back on the wall), then goes to the seam the pollen is on and stops along it, from far to near. At every stop it turns in place so the pollen appears at several
 * places across the picture: a turn of the robot to the LEFT puts the pollen to the RIGHT in the picture.
 */
public final class PollenCalibrationPlan {

    /** One place to stand and look, blue frame. */
    public static final class Viewpoint {
        public final String label;
        public final double x, y, headingRad;
        /** From the robot's origin to the pollen, and how far the robot is turned off the line to the pollen (positive = to the left). */
        public final double rangeIn, offsetDeg;
        /** The number of the stop this look belongs to (1 = the first look). */
        public final int stop;

        Viewpoint(String label, double x, double y, double headingRad, double rangeIn, double offsetDeg, int stop) {
            this.label = label;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
            this.rangeIn = rangeIn;
            this.offsetDeg = offsetDeg;
            this.stop = stop;
        }
    }

    public final double startX, startY, pollenX, pollenY;
    public final List<Viewpoint> viewpoints = new ArrayList<>();
    /** Where the turning test is done: on the seam, facing the pollen. */
    public final Viewpoint spinPoint;

    /**
     * @param startX, startY   the start pose's position (heading 0: back on the rear wall)
     * @param firstLookFwdIn   how far ahead of the start the first look is taken
     * @param farIn, nearIn    the range of the first and the last stop on the pollen's seam
     * @param seamStops        how many stops on the seam (evenly spaced from far to near)
     * @param sweepHalfDeg     the pollen is put this far to either side of the picture's center
     * @param sweepSteps       how many looks at each stop (1 = the center only)
     * @param spinRangeIn      the range of the turning test
     */
    public PollenCalibrationPlan(double startX, double startY, double pollenX, double pollenY, double firstLookFwdIn, double farIn, double nearIn, int seamStops,
                                 double sweepHalfDeg, int sweepSteps, double spinRangeIn) {
        this.startX = startX;
        this.startY = startY;
        this.pollenX = pollenX;
        this.pollenY = pollenY;
        int stop = 1;
        addStop("first look", startX + firstLookFwdIn, startY, sweepHalfDeg, sweepSteps, stop++);
        for (int i = 0; i < seamStops; i++) {
            double r = seamStops == 1 ? farIn : farIn + (nearIn - farIn) * i / (seamStops - 1);
            addStop(String.format(Locale.US, "seam %.0f in", r), pollenX - r, pollenY, sweepHalfDeg, sweepSteps, stop++);
        }
        double sx = pollenX - spinRangeIn;
        spinPoint = new Viewpoint(String.format(Locale.US, "turning test %.0f in", spinRangeIn), sx, pollenY, Math.atan2(0.0, pollenX - sx), spinRangeIn, 0.0, stop);
    }

    private void addStop(String name, double x, double y, double sweepHalfDeg, int sweepSteps, int stop) {
        double bearing = Math.atan2(pollenY - y, pollenX - x), range = Math.hypot(pollenX - x, pollenY - y);
        boolean reverse = stop % 2 == 0;   // every other stop sweeps the other way, so the robot never turns back across the whole sweep
        for (int k = 0; k < sweepSteps; k++) {
            int j = reverse ? sweepSteps - 1 - k : k;
            double off = sweepSteps == 1 ? 0.0 : -sweepHalfDeg + 2.0 * sweepHalfDeg * j / (sweepSteps - 1);
            viewpoints.add(new Viewpoint(String.format(Locale.US, "%s %+.0f deg", name, off), x, y, bearing + Math.toRadians(off), range, off, stop));
        }
    }

    /** The nearest any viewpoint (the turning test included) comes to the pollen, from the robot's origin. */
    public double nearestRangeIn() {
        double best = spinPoint.rangeIn;
        for (Viewpoint v : viewpoints) best = Math.min(best, v.rangeIn);
        return best;
    }

    /**
     * "" when the plan is safe to drive; otherwise what is wrong. Checks that the robot never comes nearer the pollen than {@code keepOutIn} (its turning circle plus the pollen and a margin), that every
     * viewpoint is inside the rectangle the robot may be in (blue frame), and that the robot can turn at every viewpoint without its corner reaching the rear wall.
     */
    public String problem(double keepOutIn, double minX, double maxX, double minY, double maxY, double cornerRadiusIn, double wallX) {
        if (nearestRangeIn() < keepOutIn) return String.format(Locale.US, "a viewpoint is %.1f in from the pollen, nearer than the %.1f in keep-out", nearestRangeIn(), keepOutIn);
        List<Viewpoint> all = new ArrayList<>(viewpoints);
        all.add(spinPoint);
        for (Viewpoint v : all) {
            if (v.x < minX || v.x > maxX || v.y < minY || v.y > maxY)
                return String.format(Locale.US, "'%s' at (%.1f, %.1f) is outside the allowed rectangle x %.0f to %.0f, y %.0f to %.0f", v.label, v.x, v.y, minX, maxX, minY, maxY);
            if (v.x - cornerRadiusIn < wallX)
                return String.format(Locale.US, "'%s' at x %.1f is too near the rear wall to turn (the corner reaches %.1f in from the origin)", v.label, v.x, cornerRadiusIn);
        }
        return "";
    }
}
