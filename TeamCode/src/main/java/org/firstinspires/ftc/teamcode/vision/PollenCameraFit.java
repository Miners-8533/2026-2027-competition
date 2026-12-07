package org.firstinspires.ftc.teamcode.vision;

import java.util.List;
import java.util.Locale;

/**
 * THE CAMERA CALIBRATION FIT (2026-12-03, a prototype; specs/vision.md): from samples of ONE pollen at a known field position (one call, one pollen; the mount in use was fitted on 2026-12-06 from the 01:36 run with THREE
 * known pollen by a script that is not in the repository), each sample the robot's pose and where the Limelight saw the pollen (tx, ty), it finds the camera's mount on the robot. Pure maths: no hardware and no SDK classes, so tools/vision runs it on a PC, and the calibration opmode runs the same code on the robot at the end of a run.
 *
 * What is fitted is chosen by the caller. The usual choice is the three ANGLES (pitch down, yaw, roll), which nobody can measure by hand, and the POLLEN'S field position, held near where it was placed by a
 * prior (a placement error to the side changes the bearing more when the robot is near, a camera yaw error is the same at every distance, so views from several distances tell them apart). The lens POSITION
 * (forward, left, height) is normally taken from CAD or a tape and kept fixed: with views from one direction only, a sideways lens offset cannot be told from a sideways pollen offset.
 *
 * The method is least squares on the picture angles (degrees), solved by Levenberg-Marquardt with a numerical Jacobian. The result has the standard error of every fitted value and the largest correlation
 * between two of them, which says whether the samples pinned the values down.
 */
public final class PollenCameraFit {

    public static final int PITCH = 0, YAW = 1, ROLL = 2, POLLEN_X = 3, POLLEN_Y = 4, HEIGHT = 5, LEFT = 6, FWD = 7, COUNT = 8;
    public static final String[] NAMES = {"pitch down (deg)", "yaw (deg)", "roll (deg)", "pollen x (in)", "pollen y (in)", "lens height (in)", "lens left (in)", "lens forward (in)"};

    /** One look at the pollen: the robot's pose (field frame, heading in radians) and the picture angles the Limelight reported (degrees). */
    public static final class Sample {
        public final double poseX, poseY, headingRad, txDeg, tyDeg;

        public Sample(double poseX, double poseY, double headingRad, double txDeg, double tyDeg) {
            this.poseX = poseX;
            this.poseY = poseY;
            this.headingRad = headingRad;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
        }
    }

    public static final class Result {
        /** Every value, fitted or fixed, by the index constants of this class. */
        public final double[] values = new double[COUNT];
        /** The standard error of each fitted value; NaN for a value that was kept fixed or could not be estimated. */
        public final double[] stdErr = new double[COUNT];
        public final boolean[] fitted = new boolean[COUNT];
        public int samples, iterations;
        public boolean converged;
        /** The residual of the picture angles after the fit, degrees: root mean square and the largest. */
        public double rmsDeg = Double.NaN, maxAbsDeg = Double.NaN;
        /** The largest correlation between two fitted values (0 to 1) and which two; near 1 the samples cannot tell them apart. */
        public double worstCorrelation = Double.NaN;
        public String worstPair = "";
        /** "" when the fit ran; otherwise why it did not. */
        public String problem = "";

        public PollenCameraModel.Mount mount() {
            return new PollenCameraModel.Mount(values[FWD], values[LEFT], values[HEIGHT], values[PITCH], values[YAW], values[ROLL]);
        }

        public String summary() {
            if (!problem.isEmpty()) return "no fit: " + problem;
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < COUNT; i++) {
                if (!fitted[i]) continue;
                if (b.length() > 0) b.append(", ");
                b.append(String.format(Locale.US, "%s %.2f +- %.2f", NAMES[i], values[i], stdErr[i]));
            }
            return String.format(Locale.US, "%s | %d samples, residual %.2f deg rms, %.2f deg worst, %d iterations%s | most alike: %s (%.2f)", b, samples, rmsDeg, maxAbsDeg, iterations,
                    converged ? "" : ", NOT CONVERGED", worstPair, worstCorrelation);
        }
    }

    private PollenCameraFit() {}

    /** The usual choice of what to fit: the three angles and the pollen's position. */
    public static boolean[] anglesAndPollen() {
        boolean[] free = new boolean[COUNT];
        free[PITCH] = free[YAW] = free[ROLL] = free[POLLEN_X] = free[POLLEN_Y] = true;
        return free;
    }

    /** The choice when the pollen's place is exact (2026-12-06): the three angles and the lens position (left, height, forward), the pollen held where it was placed. Needs looks from several distances. */
    public static boolean[] anglesAndLens() {
        boolean[] free = new boolean[COUNT];
        free[PITCH] = free[YAW] = free[ROLL] = free[LEFT] = free[HEIGHT] = free[FWD] = true;
        return free;
    }

    /** The starting values of a fit from a mount and where the pollen was placed. */
    public static double[] startValues(PollenCameraModel.Mount m, double pollenX, double pollenY) {
        double[] v = new double[COUNT];
        v[PITCH] = m.pitchDownDeg;
        v[YAW] = m.yawDeg;
        v[ROLL] = m.rollDeg;
        v[POLLEN_X] = pollenX;
        v[POLLEN_Y] = pollenY;
        v[HEIGHT] = m.heightIn;
        v[LEFT] = m.leftIn;
        v[FWD] = m.fwdIn;
        return v;
    }

    /**
     * @param start          the starting values (see {@link #startValues}); a value that is not free stays at this
     * @param free           which values are fitted
     * @param targetHeightIn the pollen's radius
     * @param priorDegPerIn  how firmly a fitted pollen position is held at its starting value: an inch away counts like this many degrees of picture error (0 = not held; 0.25 holds it to about 2 in)
     */
    public static Result fit(List<Sample> samples, double[] start, boolean[] free, double targetHeightIn, double priorDegPerIn) {
        Result out = new Result();
        System.arraycopy(start, 0, out.values, 0, COUNT);
        java.util.Arrays.fill(out.stdErr, Double.NaN);
        int n = 0;
        int[] idx = new int[COUNT];
        for (int i = 0; i < COUNT; i++) {
            out.fitted[i] = free[i];
            if (free[i]) idx[n++] = i;
        }
        out.samples = samples.size();
        boolean prior = priorDegPerIn > 0.0;
        int m = 2 * samples.size() + (prior && free[POLLEN_X] ? 1 : 0) + (prior && free[POLLEN_Y] ? 1 : 0);
        if (n == 0) {
            out.problem = "nothing to fit";
            return out;
        }
        if (2 * samples.size() < n + 2) {
            out.problem = "too few samples (" + samples.size() + ") for " + n + " values";
            return out;
        }

        double[] p = out.values.clone();
        double[] r = residuals(samples, p, start, free, targetHeightIn, priorDegPerIn, m);
        if (r == null) {
            out.problem = "with the starting values a sample is behind the camera";
            return out;
        }
        double cost = dot(r, r), lambda = 1e-3;
        double[][] jtj = null;
        for (out.iterations = 0; out.iterations < 100; out.iterations++) {
            double[][] jac = jacobian(samples, p, start, free, targetHeightIn, priorDegPerIn, m, idx, n);
            if (jac == null) {
                out.problem = "a sample went behind the camera during the fit";
                return out;
            }
            jtj = new double[n][n];
            double[] g = new double[n];
            for (int a = 0; a < n; a++) {
                for (int k = 0; k < m; k++) g[a] += jac[k][a] * r[k];
                for (int b = a; b < n; b++) {
                    double s = 0.0;
                    for (int k = 0; k < m; k++) s += jac[k][a] * jac[k][b];
                    jtj[a][b] = jtj[b][a] = s;
                }
            }
            boolean stepped = false;
            double biggest = 0.0;
            for (int tries = 0; tries < 12 && !stepped; tries++) {
                double[][] lhs = new double[n][n];
                for (int a = 0; a < n; a++) {
                    System.arraycopy(jtj[a], 0, lhs[a], 0, n);
                    lhs[a][a] += lambda * Math.max(jtj[a][a], 1e-12);
                }
                double[] rhs = new double[n];
                for (int a = 0; a < n; a++) rhs[a] = -g[a];
                double[] step = solve(lhs, rhs);
                if (step == null) {
                    lambda *= 10.0;
                    continue;
                }
                double[] q = p.clone();
                for (int a = 0; a < n; a++) q[idx[a]] += step[a];
                double[] rq = residuals(samples, q, start, free, targetHeightIn, priorDegPerIn, m);
                double costQ = rq == null ? Double.POSITIVE_INFINITY : dot(rq, rq);
                if (costQ < cost) {
                    biggest = 0.0;
                    for (double s : step) biggest = Math.max(biggest, Math.abs(s));
                    double gain = cost - costQ;
                    p = q;
                    r = rq;
                    cost = costQ;
                    lambda = Math.max(lambda / 3.0, 1e-9);
                    stepped = true;
                    if (biggest < 1e-7 || gain < 1e-13) out.converged = true;
                } else {
                    lambda *= 4.0;
                }
            }
            if (!stepped) {
                out.converged = true;   // no downhill step is left: this is the minimum to the working precision
                break;
            }
            if (out.converged) break;
        }

        System.arraycopy(p, 0, out.values, 0, COUNT);
        double sum = 0.0, max = 0.0;
        for (int k = 0; k < 2 * samples.size(); k++) {
            sum += r[k] * r[k];
            max = Math.max(max, Math.abs(r[k]));
        }
        out.rmsDeg = Math.sqrt(sum / (2 * samples.size()));
        out.maxAbsDeg = max;
        double[][] inv = jtj == null ? null : invert(jtj);
        if (inv != null && m > n) {
            double s2 = cost / (m - n);
            for (int a = 0; a < n; a++) out.stdErr[idx[a]] = Math.sqrt(Math.max(0.0, inv[a][a] * s2));
            out.worstCorrelation = 0.0;
            for (int a = 0; a < n; a++) {
                for (int b = a + 1; b < n; b++) {
                    double c = Math.abs(inv[a][b]) / Math.sqrt(inv[a][a] * inv[b][b]);
                    if (c > out.worstCorrelation) {
                        out.worstCorrelation = c;
                        out.worstPair = NAMES[idx[a]] + " and " + NAMES[idx[b]];
                    }
                }
            }
        } else if (inv == null) {
            out.problem = "the samples do not pin down the values (try fewer values, or samples from more distances and directions)";
        }
        return out;
    }

    /**
     * The fit with ty as given and again with ty negated; returns the one that fits better. {@code tyFlipped[0]} is set true when the negated ty won: the camera (or the wrapper's sign setting) reports a blob's
     * ty positive DOWN. The two fits differ so much on real data (a pollen on the floor is always below a camera that looks ahead) that the better one is not in doubt.
     */
    public static Result fitEitherTySign(List<Sample> samples, double[] start, boolean[] free, double targetHeightIn, double priorDegPerIn, boolean[] tyFlipped) {
        Result asGiven = fit(samples, start, free, targetHeightIn, priorDegPerIn);
        java.util.ArrayList<Sample> negated = new java.util.ArrayList<>();
        for (Sample s : samples) negated.add(new Sample(s.poseX, s.poseY, s.headingRad, s.txDeg, -s.tyDeg));
        Result flipped = fit(negated, start, free, targetHeightIn, priorDegPerIn);
        boolean flip = flipped.problem.isEmpty() && (!asGiven.problem.isEmpty() || flipped.rmsDeg < asGiven.rmsDeg);
        if (tyFlipped != null && tyFlipped.length > 0) tyFlipped[0] = flip;
        return flip ? flipped : asGiven;
    }

    /** The fit with the sign of ty decided already (by an earlier fit of {@link #fitEitherTySign}): with the lens position free the negated-ty fit has a mirror solution (negative pitch and height) that can win by a hair. */
    public static Result fitWithTySign(List<Sample> samples, double[] start, boolean[] free, double targetHeightIn, double priorDegPerIn, boolean tyFlipped) {
        if (!tyFlipped) return fit(samples, start, free, targetHeightIn, priorDegPerIn);
        java.util.ArrayList<Sample> negated = new java.util.ArrayList<>();
        for (Sample s : samples) negated.add(new Sample(s.poseX, s.poseY, s.headingRad, s.txDeg, -s.tyDeg));
        return fit(negated, start, free, targetHeightIn, priorDegPerIn);
    }

    /** The picture angles a mount and a pollen position predict for one sample, less the measured ones: {tx error, ty error} in degrees; null when the pollen is behind the camera. */
    public static double[] sampleResidual(Sample s, double[] values, double targetHeightIn) {
        PollenCameraModel model = new PollenCameraModel(new PollenCameraModel.Mount(values[FWD], values[LEFT], values[HEIGHT], values[PITCH], values[YAW], values[ROLL]), targetHeightIn);
        double[] rel = PollenCameraModel.fieldToRobot(s.poseX, s.poseY, s.headingRad, values[POLLEN_X], values[POLLEN_Y]);
        PollenCameraModel.Picture pic = model.project(rel[0], rel[1]);
        if (!pic.inFront) return null;
        return new double[]{pic.txDeg - s.txDeg, pic.tyDeg - s.tyDeg};
    }

    private static double[] residuals(List<Sample> samples, double[] values, double[] start, boolean[] free, double targetHeightIn, double priorDegPerIn, int m) {
        double[] r = new double[m];
        PollenCameraModel model = new PollenCameraModel(new PollenCameraModel.Mount(values[FWD], values[LEFT], values[HEIGHT], values[PITCH], values[YAW], values[ROLL]), targetHeightIn);
        int k = 0;
        for (Sample s : samples) {
            double[] rel = PollenCameraModel.fieldToRobot(s.poseX, s.poseY, s.headingRad, values[POLLEN_X], values[POLLEN_Y]);
            PollenCameraModel.Picture pic = model.project(rel[0], rel[1]);
            if (!pic.inFront) return null;
            r[k++] = pic.txDeg - s.txDeg;
            r[k++] = pic.tyDeg - s.tyDeg;
        }
        if (priorDegPerIn > 0.0) {
            if (free[POLLEN_X]) r[k++] = (values[POLLEN_X] - start[POLLEN_X]) * priorDegPerIn;
            if (free[POLLEN_Y]) r[k] = (values[POLLEN_Y] - start[POLLEN_Y]) * priorDegPerIn;
        }
        return r;
    }

    private static double[][] jacobian(List<Sample> samples, double[] values, double[] start, boolean[] free, double targetHeightIn, double priorDegPerIn, int m, int[] idx, int n) {
        double[][] jac = new double[m][n];
        for (int a = 0; a < n; a++) {
            double h = 0.01;
            double[] hi = values.clone(), lo = values.clone();
            hi[idx[a]] += h;
            lo[idx[a]] -= h;
            double[] rh = residuals(samples, hi, start, free, targetHeightIn, priorDegPerIn, m), rl = residuals(samples, lo, start, free, targetHeightIn, priorDegPerIn, m);
            if (rh == null || rl == null) return null;
            for (int k = 0; k < m; k++) jac[k][a] = (rh[k] - rl[k]) / (2.0 * h);
        }
        return jac;
    }

    /**
     * The camera's delay from samples taken while the robot turns: each is how far the measured tx was from the tx predicted with the robot's pose at the moment the result was read (degrees), and how fast the
     * predicted tx was changing then (degrees per second). A picture that is {@code delay} old shows the pollen where it was, so the error is minus the delay times the rate. Returns seconds; NaN without motion.
     */
    public static double fitDelaySec(double[] txErrorDeg, double[] txRateDegPerSec) {
        double num = 0.0, den = 0.0;
        for (int i = 0; i < txErrorDeg.length; i++) {
            num += txErrorDeg[i] * txRateDegPerSec[i];
            den += txRateDegPerSec[i] * txRateDegPerSec[i];
        }
        return den < 1e-9 ? Double.NaN : -num / den;
    }

    private static double dot(double[] a, double[] b) {
        double s = 0.0;
        for (int i = 0; i < a.length; i++) s += a[i] * b[i];
        return s;
    }

    /** Solves a small linear system by elimination with pivoting; null when it is singular. */
    private static double[] solve(double[][] a, double[] b) {
        int n = b.length;
        double[][] m = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(a[i], 0, m[i], 0, n);
            m[i][n] = b[i];
        }
        for (int c = 0; c < n; c++) {
            int best = c;
            for (int i = c + 1; i < n; i++) if (Math.abs(m[i][c]) > Math.abs(m[best][c])) best = i;
            if (Math.abs(m[best][c]) < 1e-14) return null;
            double[] t = m[c];
            m[c] = m[best];
            m[best] = t;
            for (int i = 0; i < n; i++) {
                if (i == c) continue;
                double k = m[i][c] / m[c][c];
                for (int j = c; j <= n; j++) m[i][j] -= k * m[c][j];
            }
        }
        double[] x = new double[n];
        for (int i = 0; i < n; i++) x[i] = m[i][n] / m[i][i];
        return x;
    }

    private static double[][] invert(double[][] a) {
        int n = a.length;
        double[][] inv = new double[n][n];
        for (int c = 0; c < n; c++) {
            double[] e = new double[n];
            e[c] = 1.0;
            double[] col = solve(a, e);
            if (col == null) return null;
            for (int i = 0; i < n; i++) inv[i][c] = col[i];
        }
        return inv;
    }
}
