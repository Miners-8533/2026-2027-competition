import org.firstinspires.ftc.teamcode.vision.PollenCalibrationPlan;
import org.firstinspires.ftc.teamcode.vision.PollenCameraFit;
import org.firstinspires.ftc.teamcode.vision.PollenCameraModel;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * PC check of the pollen camera's geometry, the calibration plan and the calibration fit (2026-12-03; specs/vision.md). No robot and no camera: the samples are made up from a camera whose mount is known,
 * with noise, and the fit must find that mount again. Run it with tools/vision/run-check.cmd from the repo root. It also prints where the pollen should appear in the picture at every viewpoint of the plan
 * for a few camera tilts, which is the answer to "how far down must the camera look".
 */
public final class PollenCameraCheck {

    private static int failures = 0;

    // the values the opmode starts with (PollenCamera and PollenCameraCalibration): keep them the same as there
    static final double POLLEN_RADIUS = 1.4, POLLEN_DIAMETER = 2.8, HFOV = 54.5, VFOV = 42.0, EDGE_MARGIN = 4.0;
    static final double START_X = -63.4, START_Y = 16.0, POLLEN_X = 0.0, POLLEN_Y = 48.0;
    static final PollenCameraModel.Mount ASSUMED = new PollenCameraModel.Mount(3.0, 0.0, 16.0, 25.0, 0.0, 0.0);

    private static void check(boolean ok, String what) {
        System.out.println((ok ? "  ok    " : "  FAIL  ") + what);
        if (!ok) failures++;
    }

    private static PollenCalibrationPlan plan() {
        return new PollenCalibrationPlan(START_X, START_Y, POLLEN_X, POLLEN_Y, 8.0, 54.0, 18.0, 5, 20.0, 5, 36.0);
    }

    public static void main(String[] args) {
        geometry();
        planChecks();
        pictureTable();
        fitRecovery();
        delayFit();
        System.out.println(failures == 0 ? "\nALL CHECKS PASSED" : "\n" + failures + " CHECK(S) FAILED");
        if (failures != 0) System.exit(1);
    }

    private static void geometry() {
        System.out.println("Geometry");
        PollenCameraModel straight = new PollenCameraModel(new PollenCameraModel.Mount(0.0, 0.0, 16.0, 25.0, 0.0, 0.0), POLLEN_RADIUS);
        PollenCameraModel.Picture ahead = straight.project(40.0, 0.0);
        // Limelight's own distance formula (tutorial "Estimating Distance"): d = (h2 - h1) / tan(a1 + a2), with the mount angle a1 = -25 deg for a camera that looks 25 deg down
        double d = (POLLEN_RADIUS - 16.0) / Math.tan(Math.toRadians(-25.0 + ahead.tyDeg));
        check(Math.abs(d - 40.0) < 1e-6, String.format(Locale.US, "a pollen 40 in straight ahead: ty %.3f deg, and Limelight's distance formula gives %.4f in back", ahead.tyDeg, d));
        check(Math.abs(ahead.txDeg) < 1e-9, "straight ahead is tx 0");
        check(straight.project(40.0, 10.0).txDeg < 0.0, "a pollen to the robot's LEFT has a negative tx (left of the picture's center)");
        check(straight.project(20.0, 0.0).tyDeg < straight.project(60.0, 0.0).tyDeg, "a nearer pollen is lower in the picture");
        check(new PollenCameraModel(new PollenCameraModel.Mount(0.0, 0.0, 16.0, 25.0, 5.0, 0.0), POLLEN_RADIUS).project(40.0, 0.0).txDeg > 0.0, "a camera turned to the LEFT sees a pollen straight ahead to the RIGHT");
        check(!straight.floor(0.0, 26.0).valid, "a picture point above the horizon has no floor point");

        double worst = 0.0;
        Random rnd = new Random(7);
        for (int i = 0; i < 2000; i++) {
            PollenCameraModel m = new PollenCameraModel(new PollenCameraModel.Mount(rnd.nextDouble() * 8 - 2, rnd.nextDouble() * 6 - 3, 10 + rnd.nextDouble() * 8, 5 + rnd.nextDouble() * 40,
                    rnd.nextDouble() * 20 - 10, rnd.nextDouble() * 10 - 5), POLLEN_RADIUS);
            double fx = 12 + rnd.nextDouble() * 80, fy = rnd.nextDouble() * 60 - 30;
            PollenCameraModel.Picture p = m.project(fx, fy);
            if (!p.inFront) continue;
            PollenCameraModel.Floor fl = m.floor(p.txDeg, p.tyDeg);
            if (!fl.valid) {
                worst = 1e9;
                continue;
            }
            worst = Math.max(worst, Math.hypot(fl.fwdIn - fx, fl.leftIn - fy));
        }
        check(worst < 1e-6, String.format(Locale.US, "floor -> picture -> floor comes back to the same point for 2000 random mounts and points (worst %.2e in)", worst));

        double[] rel = PollenCameraModel.fieldToRobot(-54.0, 48.0, Math.toRadians(30.0), 0.0, 48.0);
        double[] back = PollenCameraModel.robotToField(-54.0, 48.0, Math.toRadians(30.0), rel[0], rel[1]);
        check(Math.hypot(back[0], back[1] - 48.0) < 1e-9 && rel[1] < 0.0, "field -> robot -> field comes back; a robot turned left sees the pollen to its right");
    }

    private static void planChecks() {
        System.out.println("\nThe calibration plan (blue frame)");
        PollenCalibrationPlan p = plan();
        check(p.viewpoints.size() == 30, p.viewpoints.size() + " looks: 6 stops of 5");
        PollenCalibrationPlan.Viewpoint first = p.viewpoints.get(0);
        check(Math.abs(first.rangeIn - Math.hypot(55.4, 32.0)) < 1e-6, String.format(Locale.US, "the first look is from (%.1f, %.1f), %.1f in from the pollen", first.x, first.y, first.rangeIn));
        String problem = p.problem(12.02 + POLLEN_RADIUS + 3.0, -64.0, 0.0, 8.0, 62.0, 12.02, -71.0);
        check(problem.isEmpty(), "the plan passes its own safety check" + (problem.isEmpty() ? "" : ": " + problem));
        // the hive's foot bar on our side: x -19.47 to +19.47, y 22.75 to 24.73. The robot's turning circle (12.02 in) must stay clear of it at every viewpoint.
        double least = 1e9;
        List<PollenCalibrationPlan.Viewpoint> all = new ArrayList<>(p.viewpoints);
        all.add(p.spinPoint);
        for (PollenCalibrationPlan.Viewpoint v : all) {
            double dx = Math.max(0.0, Math.max(-19.47 - v.x, v.x - 19.47)), dy = Math.max(0.0, Math.max(22.75 - v.y, v.y - 24.73));
            least = Math.min(least, Math.hypot(dx, dy) - 12.02);
        }
        check(least > 6.0, String.format(Locale.US, "the turning circle stays %.1f in or more from the hive's foot bar", least));
        check(new PollenCalibrationPlan(START_X, START_Y, POLLEN_X, POLLEN_Y, 2.0, 54.0, 18.0, 5, 20.0, 5, 36.0).problem(16.4, -64.0, 0.0, 8.0, 62.0, 12.02, -71.0).contains("too near the rear wall"),
                "a first look only 2 in from the start is refused: the robot cannot turn there");
        check(new PollenCalibrationPlan(START_X, START_Y, POLLEN_X, POLLEN_Y, 8.0, 54.0, 12.0, 5, 20.0, 5, 36.0).problem(16.4, -64.0, 0.0, 8.0, 62.0, 12.02, -71.0).contains("keep-out"),
                "a stop 12 in from the pollen is refused: the robot would touch it when it turns");
    }

    /** Where the pollen should be in the picture at every viewpoint, for a few tilts: the mounting question. */
    private static void pictureTable() {
        System.out.println("\nWhere the pollen should appear (lens 3 in ahead of the origin, 16 in up; picture " + HFOV + " x " + VFOV + " deg; USABLE = at least " + EDGE_MARGIN + " deg inside the picture)");
        PollenCalibrationPlan p = plan();
        double[] tilts = {10.0, 15.0, 20.0, 25.0, 30.0};
        StringBuilder head = new StringBuilder(String.format(Locale.US, "  %-18s %6s", "stop (center look)", "range"));
        for (double t : tilts) head.append(String.format(Locale.US, "   tilt %2.0f: ty ", t));
        System.out.println(head);
        int[] usable = new int[tilts.length];
        for (PollenCalibrationPlan.Viewpoint v : p.viewpoints) {
            StringBuilder row = new StringBuilder();
            for (int i = 0; i < tilts.length; i++) {
                PollenCameraModel m = new PollenCameraModel(new PollenCameraModel.Mount(3.0, 0.0, 16.0, tilts[i], 0.0, 0.0), POLLEN_RADIUS);
                double[] rel = PollenCameraModel.fieldToRobot(v.x, v.y, v.headingRad, POLLEN_X, POLLEN_Y);
                PollenCameraModel.Picture pic = m.project(rel[0], rel[1]);
                boolean ok = PollenCameraModel.inView(pic, HFOV, VFOV, EDGE_MARGIN);
                if (ok) usable[i]++;
                if (Math.abs(v.offsetDeg) < 1e-9) row.append(String.format(Locale.US, "   %+6.1f %-7s", pic.tyDeg, ok ? "" : PollenCameraModel.inView(pic, HFOV, VFOV, 0.0) ? "(edge)" : "(OUT)"));
            }
            if (Math.abs(v.offsetDeg) < 1e-9) System.out.println(String.format(Locale.US, "  %-18s %6.1f", v.label.replace(" +0 deg", ""), v.rangeIn) + row);
        }
        StringBuilder tot = new StringBuilder(String.format(Locale.US, "  %-25s", "usable looks of 30"));
        for (int u : usable) tot.append(String.format(Locale.US, "   %6d        ", u));
        System.out.println(tot);
        for (double t : tilts) {
            PollenCameraModel m = new PollenCameraModel(new PollenCameraModel.Mount(3.0, 0.0, 16.0, t, 0.0, 0.0), POLLEN_RADIUS);
            PollenCameraModel.Floor nearest = m.floor(0.0, -(VFOV / 2.0 - EDGE_MARGIN)), farthest = m.floor(0.0, VFOV / 2.0 - EDGE_MARGIN);
            System.out.println(String.format(Locale.US, "  tilt %2.0f deg: a pollen straight ahead is usable from %.0f in to %s from the robot's origin", t, nearest.fwdIn,
                    farthest.valid ? String.format(Locale.US, "%.0f in", farthest.fwdIn) : "the far wall (the top of the picture is above the floor)"));
        }
        check(usable[3] >= 20, "with the assumed 25 deg tilt at least 20 of the 30 looks are usable (" + usable[3] + ")");
    }

    private static List<PollenCameraFit.Sample> makeSamples(PollenCameraModel.Mount truth, double pollenX, double pollenY, double noiseDeg, long seed, boolean usableOnly) {
        PollenCameraModel m = new PollenCameraModel(truth, POLLEN_RADIUS);
        Random rnd = new Random(seed);
        List<PollenCameraFit.Sample> out = new ArrayList<>();
        for (PollenCalibrationPlan.Viewpoint v : plan().viewpoints) {
            double[] rel = PollenCameraModel.fieldToRobot(v.x, v.y, v.headingRad, pollenX, pollenY);
            PollenCameraModel.Picture pic = m.project(rel[0], rel[1]);
            if (usableOnly && !PollenCameraModel.inView(pic, HFOV, VFOV, EDGE_MARGIN)) continue;
            out.add(new PollenCameraFit.Sample(v.x, v.y, v.headingRad, pic.txDeg + rnd.nextGaussian() * noiseDeg, pic.tyDeg + rnd.nextGaussian() * noiseDeg));
        }
        return out;
    }

    private static void fitRecovery() {
        System.out.println("\nThe fit finds a known mount again");
        // the "real" camera: not where it was assumed to point, and the pollen not exactly on the seam crossing
        PollenCameraModel.Mount truth = new PollenCameraModel.Mount(3.0, 0.0, 16.0, 27.3, 1.6, -1.2);
        double px = POLLEN_X + 0.6, py = POLLEN_Y - 0.4;
        double[] start = PollenCameraFit.startValues(ASSUMED, POLLEN_X, POLLEN_Y);

        List<PollenCameraFit.Sample> exact = makeSamples(truth, px, py, 0.0, 1, true);
        PollenCameraFit.Result r0 = PollenCameraFit.fit(exact, start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.0);
        check(r0.problem.isEmpty() && Math.abs(r0.values[PollenCameraFit.PITCH] - 27.3) < 1e-4 && Math.abs(r0.values[PollenCameraFit.YAW] - 1.6) < 1e-4 && Math.abs(r0.values[PollenCameraFit.ROLL] + 1.2) < 1e-4
                        && Math.hypot(r0.values[PollenCameraFit.POLLEN_X] - px, r0.values[PollenCameraFit.POLLEN_Y] - py) < 1e-3,
                "without noise and without a prior the angles and the pollen's position come back exactly: " + r0.summary());

        List<PollenCameraFit.Sample> noisy = makeSamples(truth, px, py, 0.2, 2, true);
        PollenCameraFit.Result r1 = PollenCameraFit.fit(noisy, start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.25);
        check(r1.problem.isEmpty() && r1.converged && Math.abs(r1.values[PollenCameraFit.PITCH] - 27.3) < 0.3 && Math.abs(r1.values[PollenCameraFit.YAW] - 1.6) < 0.5
                        && Math.abs(r1.values[PollenCameraFit.ROLL] + 1.2) < 0.6 && r1.rmsDeg < 0.35,
                "with 0.2 deg of noise on every angle (" + noisy.size() + " usable looks): " + r1.summary());

        // what matters in the end: where the fitted camera puts a pollen on the floor, against where it is
        PollenCameraModel fitted = new PollenCameraModel(r1.mount(), POLLEN_RADIUS), real = new PollenCameraModel(truth, POLLEN_RADIUS), assumed = new PollenCameraModel(ASSUMED, POLLEN_RADIUS);
        StringBuilder err = new StringBuilder();
        double worstFit = 0.0;
        for (double range : new double[]{24.0, 36.0, 48.0, 60.0}) {
            double eFit = 0.0, eAssumed = 0.0;
            for (double side : new double[]{-12.0, 0.0, 12.0}) {
                PollenCameraModel.Picture pic = real.project(range, side);
                PollenCameraModel.Floor a = fitted.floor(pic.txDeg, pic.tyDeg), b = assumed.floor(pic.txDeg, pic.tyDeg);
                eFit = Math.max(eFit, Math.hypot(a.fwdIn - range, a.leftIn - side));
                eAssumed = Math.max(eAssumed, b.valid ? Math.hypot(b.fwdIn - range, b.leftIn - side) : 999.0);
            }
            worstFit = Math.max(worstFit, eFit);
            err.append(String.format(Locale.US, " %.0f in: %.1f (uncalibrated %.1f);", range, eFit, eAssumed));
        }
        check(worstFit < 2.5, "floor position error with the fitted mount, worst of three bearings, inches:" + err);

        boolean[] flipped = new boolean[1];
        List<PollenCameraFit.Sample> down = new ArrayList<>();
        for (PollenCameraFit.Sample s : noisy) down.add(new PollenCameraFit.Sample(s.poseX, s.poseY, s.headingRad, s.txDeg, -s.tyDeg));
        PollenCameraFit.Result r2 = PollenCameraFit.fitEitherTySign(down, start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.25, flipped);
        check(flipped[0] && Math.abs(r2.values[PollenCameraFit.PITCH] - r1.values[PollenCameraFit.PITCH]) < 1e-6, "a ty that is positive DOWN is noticed and gives the same fit");
        PollenCameraFit.fitEitherTySign(noisy, start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.25, flipped);
        check(!flipped[0], "a ty that is positive UP is left alone");

        // a lens that is not where the tape said: the angles and the pollen take it up, and the floor positions hardly move
        PollenCameraModel.Mount offTruth = new PollenCameraModel.Mount(3.6, 0.5, 15.6, 27.3, 1.6, -1.2);
        PollenCameraFit.Result r3 = PollenCameraFit.fit(makeSamples(offTruth, px, py, 0.2, 3, true), start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.25);
        PollenCameraModel fitted3 = new PollenCameraModel(r3.mount(), POLLEN_RADIUS), real3 = new PollenCameraModel(offTruth, POLLEN_RADIUS);
        double worst3 = 0.0;
        for (double range : new double[]{24.0, 36.0, 48.0, 60.0}) {
            for (double side : new double[]{-12.0, 0.0, 12.0}) {
                PollenCameraModel.Picture pic = real3.project(range, side);
                PollenCameraModel.Floor a = fitted3.floor(pic.txDeg, pic.tyDeg);
                worst3 = Math.max(worst3, Math.hypot(a.fwdIn - range, a.leftIn - side));
            }
        }
        check(worst3 < 3.5, String.format(Locale.US, "a lens 0.6 in further forward, 0.5 in to the left and 0.4 in lower than assumed: floor error %.1f in at worst | %s", worst3, r3.summary()));

        // told to find the sideways lens offset as well: the samples from two directions must pin it down at least roughly
        boolean[] withLeft = PollenCameraFit.anglesAndPollen();
        withLeft[PollenCameraFit.LEFT] = true;
        PollenCameraFit.Result r4 = PollenCameraFit.fit(makeSamples(offTruth, px, py, 0.2, 3, true), start, withLeft, POLLEN_RADIUS, 0.25);
        System.out.println("  note  fitting the lens's sideways offset too (informational): " + r4.summary());

        PollenCameraFit.Result few = PollenCameraFit.fit(noisy.subList(0, 2), start, PollenCameraFit.anglesAndPollen(), POLLEN_RADIUS, 0.25);
        check(!few.problem.isEmpty(), "two samples are refused: " + few.problem);
    }

    private static void delayFit() {
        System.out.println("\nThe camera's delay from a turning robot");
        // a robot turning at w deg/s: the picture is 'delay' old, so the pollen is seen where it was: tx is behind by delay * (rate of tx)
        double delay = 0.045;
        Random rnd = new Random(5);
        double[] err = new double[400], rate = new double[400];
        for (int i = 0; i < 400; i++) {
            rate[i] = (i < 200 ? 1 : -1) * (i % 2 == 0 ? 60.0 : 110.0);
            err[i] = -delay * rate[i] + rnd.nextGaussian() * 0.3;
        }
        double got = PollenCameraFit.fitDelaySec(err, rate);
        check(Math.abs(got - delay) < 0.003, String.format(Locale.US, "a 45 ms delay comes back as %.1f ms from 400 noisy samples", got * 1000.0));
        check(Double.isNaN(PollenCameraFit.fitDelaySec(new double[]{0.1, -0.1}, new double[]{0.0, 0.0})), "no delay is reported from a robot that did not turn");
    }
}
