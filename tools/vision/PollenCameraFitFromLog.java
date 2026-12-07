import org.firstinspires.ftc.teamcode.vision.PollenCalibrationPlan;
import org.firstinspires.ftc.teamcode.vision.PollenCameraFit;
import org.firstinspires.ftc.teamcode.vision.PollenCameraModel;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Reads a run log of the Pollen Camera Calibration opmode (robot-logs/.../..._bringup.log) and reports, with the same fit the robot runs (PollenCameraFit): the camera's three angles and where the pollen
 * really was; how far every look is off after the fit, in the picture and on the floor; how big the pollen looks against its distance; and, from the turning test, the camera's delay.
 *
 *   tools\vision\fit-log.cmd robot-logs\latest\bringup.log          the report of a run
 *   tools\vision\fit-log.cmd --selftest                             writes a made-up log from a known camera and reads it back (the check of this tool; run by run-check.cmd)
 *
 * The lines it reads: "CALMOUNT,..." (the mount the opmode assumed, the picture's size, the pollen's diameter and position, the sign of ty), "CALDATA,..." (one per look) and, for the turning test, the
 * sample rows of the log with the columns named in its "H," line.
 */
public final class PollenCameraFitFromLog {

    static final class Look {
        int number;
        String label;
        double x, y, hdgDeg, relFwd, relLeft, predTx, predTy, tx, ty, txSd, tySd, ta, wPx, hPx, ageMs;
        int frames, total, blobs;
        boolean inside;
    }

    public static void main(String[] args) throws IOException {
        if (args.length == 1 && args[0].equals("--selftest")) {
            selfTest();
            return;
        }
        if (args.length != 1) {
            System.out.println("usage: PollenCameraFitFromLog <bringup log>   |   --selftest");
            System.exit(2);
        }
        report(new File(args[0]), null);
    }

    private static double num(String s) {
        try {
            return Double.parseDouble(s.trim());
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    /**
     * The other pollen the camera saw (2026-12-06): the CALBLOB lines of every look (every blob, grouped by the opmode) are put on the floor with the fitted camera and the pose of the look, and
     * the sightings of the different looks that land within 4 in of each other are one pollen. The calibration pollen itself is left out. A pollen seen from the near looks counts for more (the
     * floor position of a far blob is less sure: 1 deg of error is about 5 in at 64 in).
     */
    static void otherPollen(File log, List<Look> looks, PollenCameraModel model, double sign, double pollenX, double pollenY, String title, String prefix, int pipeline) throws IOException {
        final int off = pipeline >= 0 ? 1 : 0;   // the CALNECTAR lines have the pipeline as their first value
        List<double[]> seen = new ArrayList<>();   // field x, y, weight, area, look, frames fraction
        int blobLines = 0;
        try (BufferedReader in = new BufferedReader(new FileReader(log))) {
            String line;
            while ((line = in.readLine()) != null) {
                if (!line.startsWith("E,")) continue;
                String[] p = line.split(",", 3);
                if (p.length < 3 || !p[2].startsWith(prefix + ",")) continue;
                String[] f = p[2].split(",");
                if (f.length < 14 + off) continue;
                if (off == 1 && (int) num(f[1]) != pipeline) continue;
                blobLines++;
                int number = (int) num(f[1 + off]);
                double count = num(f[2 + off]), frames = num(f[3 + off]), tx = num(f[4 + off]), ty = num(f[5 + off]), area = num(f[6 + off]);
                if (count < Math.max(2.0, 0.3 * frames)) continue;   // a flicker of a frame or two
                Look k = null;
                for (Look c : looks) if (c.number == number) k = c;
                if (k == null) continue;
                PollenCameraModel.Floor fl = model.floor(tx, sign * ty);
                if (!fl.valid) continue;
                double range = Math.hypot(fl.fwdIn, fl.leftIn);
                double[] fld = PollenCameraModel.robotToField(k.x, k.y, Math.toRadians(k.hdgDeg), fl.fwdIn, fl.leftIn);
                if (Math.abs(fld[0]) > 72.0 || Math.abs(fld[1]) > 72.0) continue;   // not on the field
                if (Math.hypot(fld[0] - pollenX, fld[1] - pollenY) < 4.0) continue;   // the calibration pollen
                if (Math.abs(tx) > 27.25 - 3.0 || Math.abs(ty) > 21.0 - 3.0) continue;   // at the picture's edge: cut off
                seen.add(new double[]{fld[0], fld[1], 1.0 / (range * range), area, number, count / Math.max(1.0, frames)});
            }
        }
        System.out.println("\n" + title + " (" + blobLines + " " + prefix + " lines in the log):");
        if (blobLines == 0) {
            System.out.println("  none: this log has no such lines (an older run, or the scan was off or saw none).");
            return;
        }
        List<List<double[]>> groups = new ArrayList<>();
        for (double[] s : seen) {
            List<double[]> hit = null;
            for (List<double[]> g : groups) {
                double sw = 0, mx = 0, my = 0;
                for (double[] q : g) { sw += q[2]; mx += q[0] * q[2]; my += q[1] * q[2]; }
                if (Math.hypot(s[0] - mx / sw, s[1] - my / sw) <= 4.0) { hit = g; break; }
            }
            if (hit == null) { hit = new ArrayList<>(); groups.add(hit); }
            hit.add(s);
        }
        int n = 0;
        System.out.println("   #  field x   field y   in how many looks  spread    mean size(ta)");
        List<String> rows = new ArrayList<>();
        for (List<double[]> g : groups) {
            double sw = 0, mx = 0, my = 0, area = 0;
            java.util.Set<Integer> lookSet = new java.util.TreeSet<>();
            for (double[] q : g) { sw += q[2]; mx += q[0] * q[2]; my += q[1] * q[2]; area += q[3]; lookSet.add((int) q[4]); }
            mx /= sw;
            my /= sw;
            double spread = 0;
            for (double[] q : g) spread = Math.max(spread, Math.hypot(q[0] - mx, q[1] - my));
            if (lookSet.size() < 2) continue;   // one look alone: not sure it is one pollen
            n++;
            rows.add(String.format(Locale.US, "%4d  %+7.1f  %+7.1f   %d (looks %s)   %.1f in    %.4f", n, mx, my, lookSet.size(), lookSet.size() > 6 ? lookSet.iterator().next() + " ..." : lookSet.toString(), spread, area / g.size()));
        }
        for (String s : rows) System.out.println(s);
        System.out.println(String.format(Locale.US, "  %d seen in two or more looks; %d single-look sightings left out. Positions assume the ball sits on the floor (one on another ball, or off the floor, is wrong).", n, groups.size() - n));
    }

    /** Prints the report; returns the fit (null when the log has no usable look). {@code delayOut[0]} gets the delay in seconds when the log has a turning test. */
    static PollenCameraFit.Result report(File log, double[] delayOut) throws IOException {
        PollenCameraModel.Mount mount = null;
        double hFov = 54.5, vFov = 42.0, diameter = 2.8, pollenX = Double.NaN, pollenY = Double.NaN;
        String tySign = "";
        List<Look> looks = new ArrayList<>();
        List<double[]> turn = new ArrayList<>();   // t, x, y, hdg, llNew, llValid, llTx, age
        String[] cols = null;
        try (BufferedReader in = new BufferedReader(new FileReader(log))) {
            String line;
            while ((line = in.readLine()) != null) {
                if (line.startsWith("H,")) {
                    cols = line.split(",");
                } else if (line.startsWith("E,")) {
                    String[] p = line.split(",", 3);
                    if (p.length < 3) continue;
                    String[] f = p[2].split(",");
                    if (f[0].equals("CALMOUNT") && f.length >= 13) {
                        mount = new PollenCameraModel.Mount(num(f[1]), num(f[2]), num(f[3]), num(f[4]), num(f[5]), num(f[6]));
                        hFov = num(f[7]);
                        vFov = num(f[8]);
                        diameter = num(f[9]);
                        pollenX = num(f[10]);
                        pollenY = num(f[11]);
                        tySign = f[12].trim();
                    } else if (f[0].equals("CALDATA") && f.length >= 27) {
                        Look k = new Look();
                        k.number = (int) num(f[1]);
                        k.label = f[2];
                        k.x = num(f[3]);
                        k.y = num(f[4]);
                        k.hdgDeg = num(f[5]);
                        k.relFwd = num(f[6]);
                        k.relLeft = num(f[7]);
                        k.predTx = num(f[8]);
                        k.predTy = num(f[9]);
                        k.frames = (int) num(f[10]);
                        k.total = (int) num(f[11]);
                        k.tx = num(f[12]);
                        k.ty = num(f[13]);
                        k.txSd = num(f[14]);
                        k.tySd = num(f[15]);
                        k.ta = num(f[16]);
                        k.wPx = num(f[17]);
                        k.hPx = num(f[18]);
                        k.blobs = (int) num(f[19]);
                        k.ageMs = num(f[20]) + num(f[21]) + num(f[22]) + num(f[23]);
                        k.inside = (int) num(f[26]) == 1;
                        looks.add(k);
                    }
                } else if (line.startsWith("S,") && cols != null) {
                    String[] v = line.split(",");
                    int iPhase = Arrays.asList(cols).indexOf("phase");
                    if (iPhase < 0 || iPhase >= v.length || !v[iPhase].equals("TURN")) continue;
                    turn.add(new double[]{num(v[1]), num(v[col(cols, "x")]), num(v[col(cols, "y")]), num(v[col(cols, "hdg_deg")]), num(v[col(cols, "ll_new")]), num(v[col(cols, "ll_valid")]),
                            num(v[col(cols, "ll_tx")]), num(v[col(cols, "ll_cap_ms")]) + num(v[col(cols, "ll_tgt_ms")]) + num(v[col(cols, "ll_parse_ms")]) + num(v[col(cols, "ll_stale_ms")])});
                }
            }
        }
        System.out.println("Log: " + log);
        if (mount == null) {
            System.out.println("No CALMOUNT line: this is not a log of the Pollen Camera Calibration opmode.");
            return null;
        }
        double radius = diameter / 2.0;
        System.out.println(String.format(Locale.US, "Assumed mount: %s | picture %.1f x %.1f deg | pollen %.1f in across, said to be at field (%.2f, %.2f) | %s", mount, hFov, vFov, diameter, pollenX, pollenY, tySign));
        int seen = 0;
        List<PollenCameraFit.Sample> samples = new ArrayList<>();
        List<Look> used = new ArrayList<>();
        for (Look k : looks) {
            if (!Double.isNaN(k.tx)) seen++;
            if (k.inside && !Double.isNaN(k.tx)) {
                samples.add(new PollenCameraFit.Sample(k.x, k.y, Math.toRadians(k.hdgDeg), k.tx, k.ty));
                used.add(k);
            }
        }
        System.out.println(String.format(Locale.US, "Looks: %d in the log, the camera saw the pollen in %d, %d are well inside the picture and used for the fit.", looks.size(), seen, samples.size()));
        if (seen == 0) {
            System.out.println("A run without the camera: nothing to fit. Where the pollen should have been in the picture (the assumed mount):");
            for (Look k : looks) System.out.println(String.format(Locale.US, "  %2d %-22s %5.1f in   tx %+6.1f  ty %+6.1f", k.number, k.label, Math.hypot(k.relFwd, k.relLeft), k.predTx, k.predTy));
            // no pollen seen on pipeline 0, but the other pipelines of the nectar scan may have seen things: list them with the assumed mount
            otherPollen(log, looks, new PollenCameraModel(mount, radius), tySign.contains("down") ? -1.0 : 1.0, pollenX, pollenY, "OTHER POLLEN IN VIEW", "CALBLOB", -1);
            otherPollen(log, looks, new PollenCameraModel(mount, 1.8), 1.0, Double.NaN, Double.NaN, "RED NECTAR IN VIEW (pipeline 1)", "CALNECTAR", 1);
            otherPollen(log, looks, new PollenCameraModel(mount, 1.8), 1.0, Double.NaN, Double.NaN, "BLUE NECTAR IN VIEW (pipeline 2)", "CALNECTAR", 2);
            return null;
        }

        boolean[] flipped = new boolean[1];
        double[] start = PollenCameraFit.startValues(mount, pollenX, pollenY);
        PollenCameraFit.Result r = PollenCameraFit.fitEitherTySign(samples, start, PollenCameraFit.anglesAndPollen(), radius, 0.25, flipped);
        System.out.println("\nFIT: " + r.summary());
        PollenCameraFit.Result lens = PollenCameraFit.fitWithTySign(samples, start, PollenCameraFit.anglesAndLens(), radius, 0.25, flipped[0]);
        if (lens.problem.isEmpty()) System.out.println("FIT WITH THE POLLEN EXACTLY AT ITS PLACE (lens position fitted): " + lens.summary());
        PollenCameraModel.Mount fittedMount = lens.problem.isEmpty() ? lens.mount() : r.mount();
        otherPollen(log, looks, new PollenCameraModel(fittedMount, radius), flipped[0] ? -1.0 : 1.0, pollenX, pollenY, "OTHER POLLEN IN VIEW", "CALBLOB", -1);
        // the nectar scan (2026-12-06): pipeline 1 red, 2 blue; a nectar is a 3.6 in ball, so its center is 1.8 in up
        otherPollen(log, looks, new PollenCameraModel(fittedMount, 1.8), flipped[0] ? -1.0 : 1.0, Double.NaN, Double.NaN, "RED NECTAR IN VIEW (pipeline 1)", "CALNECTAR", 1);
        otherPollen(log, looks, new PollenCameraModel(fittedMount, 1.8), flipped[0] ? -1.0 : 1.0, Double.NaN, Double.NaN, "BLUE NECTAR IN VIEW (pipeline 2)", "CALNECTAR", 2);
        if (!r.problem.isEmpty()) return r;
        double sign = flipped[0] ? -1.0 : 1.0;
        if (flipped[0]) System.out.println("  The camera's ty has the OTHER sign than the opmode took (" + tySign + "): flip PollenCamera.TY_UP_POSITIVE.");
        System.out.println(String.format(Locale.US, "  Enter in PollenCamera: PITCH_DOWN_DEG = %.2f, YAW_DEG = %.2f, ROLL_DEG = %.2f", r.values[PollenCameraFit.PITCH], r.values[PollenCameraFit.YAW], r.values[PollenCameraFit.ROLL]));
        System.out.println(String.format(Locale.US, "  The pollen was at (%.2f, %.2f): %.1f in from where it was said to be.", r.values[PollenCameraFit.POLLEN_X], r.values[PollenCameraFit.POLLEN_Y],
                Math.hypot(r.values[PollenCameraFit.POLLEN_X] - pollenX, r.values[PollenCameraFit.POLLEN_Y] - pollenY)));

        PollenCameraModel fitted = new PollenCameraModel(r.mount(), radius);
        System.out.println("\nEvery look after the fit (the residual in the picture, and where the fitted camera puts the pollen on the floor against where it was):");
        System.out.println("   #  look                   range   tx      ty     d-tx   d-ty   floor error  size(ta)  width px  seen as  used");
        double worstFloor = 0.0;
        for (Look k : looks) {
            if (Double.isNaN(k.tx)) {
                System.out.println(String.format(Locale.US, "  %2d  %-22s %5.1f   NOT SEEN (%d of %d frames)", k.number, k.label, Math.hypot(k.relFwd, k.relLeft), k.frames, k.total));
                continue;
            }
            double[] rel = PollenCameraModel.fieldToRobot(k.x, k.y, Math.toRadians(k.hdgDeg), r.values[PollenCameraFit.POLLEN_X], r.values[PollenCameraFit.POLLEN_Y]);
            PollenCameraModel.Picture pic = fitted.project(rel[0], rel[1]);
            PollenCameraModel.Floor fl = fitted.floor(k.tx, sign * k.ty);
            double floorErr = fl.valid ? Math.hypot(fl.fwdIn - rel[0], fl.leftIn - rel[1]) : Double.NaN;
            if (k.inside && !Double.isNaN(floorErr)) worstFloor = Math.max(worstFloor, floorErr);
            System.out.println(String.format(Locale.US, "  %2d  %-22s %5.1f  %+6.2f  %+6.2f  %+5.2f  %+5.2f   %6.1f in   %8.4f  %8.1f  %5.1f deg  %s", k.number, k.label, Math.hypot(rel[0], rel[1]), k.tx, sign * k.ty,
                    k.tx - pic.txDeg, sign * k.ty - pic.tyDeg, floorErr, k.ta, k.wPx, fitted.apparentDiameterDeg(rel[0], rel[1], diameter), k.inside ? "yes" : "edge"));
        }
        System.out.println(String.format(Locale.US, "  Worst floor error of the looks used: %.1f in.", worstFloor));
        System.out.println("  'seen as' is how wide the ball should look from there: compare it with the size and the width the camera reported, the second way to tell the distance.");

        // ---- the turning test: the camera's delay ----
        List<Double> err = new ArrayList<>(), rate = new ArrayList<>();
        double ageSum = 0.0;
        int ageN = 0;
        double[] pred = new double[turn.size()];
        for (int i = 0; i < turn.size(); i++) {
            double[] t = turn.get(i);
            double[] rel = PollenCameraModel.fieldToRobot(t[1], t[2], Math.toRadians(t[3]), r.values[PollenCameraFit.POLLEN_X], r.values[PollenCameraFit.POLLEN_Y]);
            pred[i] = fitted.project(rel[0], rel[1]).txDeg;
        }
        // how fast the pollen moves across the picture at every row (from the rows either side), then only the frames taken in a steady turn: a picture is 'delay' old, so the rows just after the robot
        // reversed still show the turn before, and would pull the delay down
        double[] rowRate = new double[turn.size()];
        for (int i = 1; i + 1 < turn.size(); i++) {
            double dt = turn.get(i + 1)[0] - turn.get(i - 1)[0];
            rowRate[i] = dt <= 0.0 || dt > 0.5 ? 0.0 : (pred[i + 1] - pred[i - 1]) / dt;
        }
        for (int i = 6; i + 1 < turn.size(); i++) {
            double[] t = turn.get(i);
            if (t[4] != 1.0 || t[5] != 1.0 || Double.isNaN(t[6]) || Math.abs(rowRate[i]) < 20.0) continue;
            boolean steady = true;
            for (int k = 1; k <= 5; k++) steady &= Math.signum(rowRate[i - k]) == Math.signum(rowRate[i]) && Math.abs(rowRate[i - k]) >= 20.0;
            if (!steady) continue;
            err.add(t[6] - pred[i]);
            rate.add(rowRate[i]);
            if (!Double.isNaN(t[7])) {
                ageSum += t[7];
                ageN++;
            }
        }
        if (err.size() >= 20) {
            double[] e = new double[err.size()], w = new double[err.size()];
            double fastest = 0.0;
            for (int i = 0; i < e.length; i++) {
                e[i] = err.get(i);
                w[i] = rate.get(i);
                fastest = Math.max(fastest, Math.abs(w[i]));
            }
            double delay = PollenCameraFit.fitDelaySec(e, w);
            if (delayOut != null && delayOut.length > 0) delayOut[0] = delay;
            System.out.println(String.format(Locale.US, "\nTURNING TEST: %d frames while turning at up to %.0f deg/s in the picture: the camera's picture is %.0f ms old when the robot reads it "
                    + "(the camera and the SDK report %.0f ms on average). At 60 in/s that is %.1f in of travel.", e.length, fastest, delay * 1000.0, ageN > 0 ? ageSum / ageN : Double.NaN, delay * 60.0));
        } else {
            System.out.println("\nNo turning test in this log (or too few frames in it): no delay.");
        }
        return r;
    }

    private static int col(String[] cols, String name) {
        int i = Arrays.asList(cols).indexOf(name);
        if (i < 0) throw new IllegalStateException("the log has no column '" + name + "'");
        return i;
    }

    /** The heading of the made-up turning test at a time: a triangle wave between -half and +half, at 70 deg/s until tSwitch and at 130 deg/s after it. */
    private static double swing(double t, double t0, double tSwitch, double half) {
        double w = t < tSwitch ? 70.0 : 130.0, since = Math.max(0.0, t < tSwitch ? t - t0 : t - tSwitch), period = 4.0 * half / w, phase = (since % period) / period;
        return phase < 0.5 ? -half + 4.0 * half * phase : 3.0 * half - 4.0 * half * phase;
    }

    /** Writes a log as the opmode would, from a camera whose mount is known, and reads it back. */
    private static void selfTest() throws IOException {
        PollenCameraModel.Mount assumed = new PollenCameraModel.Mount(3.0, 0.0, 16.0, 25.0, 0.0, 0.0), truth = new PollenCameraModel.Mount(3.0, 0.0, 16.0, 28.1, -1.4, 0.9);
        double px = 0.5, py = 47.7, delay = 0.052;
        PollenCameraModel real = new PollenCameraModel(truth, 1.4), guess = new PollenCameraModel(assumed, 1.4);
        Random rnd = new Random(11);
        File dir = new File("build/visioncheck");
        dir.mkdirs();
        File log = new File(dir, "selftest_bringup.log");
        try (PrintWriter out = new PrintWriter(log)) {
            out.println("# Pollen Camera Calibration, a made-up log for the self test");
            out.println("E,0.100,CALMOUNT,3.000,0.000,16.000,25.000,0.000,0.000,54.50,42.00,2.80,0.000,48.000,ty_up");
            out.println("H,t,loop_ms,loop_max_ms,volt,x,y,hdg_deg,vx,vy,w_dps,cmd_fwd,cmd_left,cmd_turn,phase,step,pred_tx,pred_ty,ll_new,ll_valid,ll_n,ll_tx,ll_ty,ll_ta,ll_cap_ms,ll_tgt_ms,ll_parse_ms,ll_stale_ms");
            PollenCalibrationPlan plan = new PollenCalibrationPlan(-63.4, 16.0, 0.0, 48.0, 8.0, 54.0, 18.0, 5, 20.0, 5, 36.0);
            int n = 0;
            for (PollenCalibrationPlan.Viewpoint v : plan.viewpoints) {
                n++;
                double[] relSaid = PollenCameraModel.fieldToRobot(v.x, v.y, v.headingRad, 0.0, 48.0), relReal = PollenCameraModel.fieldToRobot(v.x, v.y, v.headingRad, px, py);
                PollenCameraModel.Picture pp = guess.project(relSaid[0], relSaid[1]), pr = real.project(relReal[0], relReal[1]);
                double tx = pr.txDeg + rnd.nextGaussian() * 0.15, ty = pr.tyDeg + rnd.nextGaussian() * 0.15;
                boolean inPicture = PollenCameraModel.inView(pr, 54.5, 42.0, 0.0), inside = PollenCameraModel.inView(pr, 54.5, 42.0, 4.0);
                out.println(String.format(Locale.US, "E,%.3f,CALDATA,%d,%s,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%d", 1.0 + n, n, v.label,
                        v.x, v.y, Math.toDegrees(v.headingRad), relSaid[0], relSaid[1], pp.txDeg, pp.tyDeg, inPicture ? 10 : 0, 10, inPicture ? tx : Double.NaN, inPicture ? ty : Double.NaN, 0.15, 0.15, 0.01,
                        Double.NaN, Double.NaN, 1, 12.0, 6.0, 1.0, 9.0, tx, ty, inside ? 1 : 0));
            }
            // the turning test at 36 in: the heading swings at 70 and then at 130 deg/s, and the camera reports the pollen where it was 'delay' ago
            double t0 = 60.0, half = 18.0, tSwitch = t0 + 7.0 * (4.0 * half / 70.0);   // whole swings at the first speed, so the heading is continuous at the change
            for (int i = 0; i < 600; i++) {
                double t = t0 + 0.025 * i;
                double[] relPast = PollenCameraModel.fieldToRobot(-36.0, 48.0, Math.toRadians(swing(t - delay, t0, tSwitch, half)), px, py);
                PollenCameraModel.Picture seen = real.project(relPast[0], relPast[1]);
                out.println(String.format(Locale.US, "S,%.3f,25.0,30.0,12.5,-36.00,48.00,%.2f,0.00,0.00,%.1f,0.000,0.000,0.300,TURN,31,0.00,0.00,1,1,1,%.2f,%.2f,0.0100,12.0,6.0,1.0,9.0", t,
                        swing(t, t0, tSwitch, half), t < tSwitch ? 70.0 : 130.0, seen.txDeg + rnd.nextGaussian() * 0.15, seen.tyDeg));
            }
        }
        double[] gotDelay = {Double.NaN};
        PollenCameraFit.Result r = report(log, gotDelay);
        boolean ok = r != null && r.problem.isEmpty() && Math.abs(r.values[PollenCameraFit.PITCH] - 28.1) < 0.3 && Math.abs(r.values[PollenCameraFit.YAW] + 1.4) < 0.5 && Math.abs(r.values[PollenCameraFit.ROLL] - 0.9) < 0.6
                && Math.abs(gotDelay[0] - delay) < 0.003;
        System.out.println(ok ? "\nSELF TEST PASSED: the made-up camera (pitch 28.1, yaw -1.4, roll 0.9, delay 52 ms) was found again from the log"
                : "\nSELF TEST FAILED: expected pitch 28.1, yaw -1.4, roll 0.9 and a 52 ms delay");
        if (!ok) System.exit(1);
    }
}
