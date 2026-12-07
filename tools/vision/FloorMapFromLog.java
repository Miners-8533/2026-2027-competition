import org.firstinspires.ftc.teamcode.vision.FloorFrame;
import org.firstinspires.ftc.teamcode.vision.FloorMap;
import org.firstinspires.ftc.teamcode.vision.FloorMaps;
import org.firstinspires.ftc.teamcode.vision.PollenCameraModel;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.geom.AffineTransform;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Path2D;
import java.awt.image.BufferedImage;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * THE FLOOR MAP OF A RUN, ON A PC (2026-12-06; specs/vision.md section 7, specs/tools.md section 7). Reads the MAPSETUP line and the MAPF lines (one per camera picture) of an auto's run log, builds the
 * floor map from them with the very classes the robot uses (vision/FloorMaps), prints the clusters and draws the map on the field, to hold against a photo of the field after the auto.
 *
 *   tools\vision\map-log.cmd robot-logs\latest\auto.log                       the map as the robot built it, and a check that it is the robot's own
 *   tools\vision\map-log.cmd robot-logs\latest\auto.log miss=0.8 cellIn=2     the same pictures with other settings (any name of FloorMap.Settings, or of the mount: pitchDownDeg, lensHeightIn, ...)
 *   tools\vision\map-log.cmd robot-logs\latest\auto.log --at 12.5             the map as it was 12.5 s after Start
 *   tools\vision\map-log.cmd robot-logs\latest\auto.log --out my.png          where the picture goes (default: robot-logs\plots\floor-map\NAME.png)
 *   tools\vision\map-log.cmd --selftest                                       a made-up field and drive, checked against what was put on it (no log needed)
 */
public final class FloorMapFromLog {

    public static void main(String[] args) throws IOException {
        if (args.length == 1 && args[0].equals("--selftest")) {
            System.exit(selfTest() ? 0 : 1);
        }
        String logPath = null, out = null;
        double atSec = Double.MAX_VALUE;
        List<String> overrides = new ArrayList<>();
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--out") && i + 1 < args.length) out = args[++i];
            else if (args[i].equals("--at") && i + 1 < args.length) atSec = Double.parseDouble(args[++i]);
            else if (args[i].indexOf('=') > 0) overrides.add(args[i]);
            else logPath = args[i];
        }
        if (logPath == null) {
            System.out.println("usage: FloorMapFromLog <run log> [name=value ...] [--at seconds] [--out picture.png]   |   FloorMapFromLog --selftest");
            System.exit(2);
        }

        String setup = null, header = "", build = "";
        List<FloorFrame> frames = new ArrayList<>();
        List<String> robotFinal = new ArrayList<>(), robotWords = new ArrayList<>();
        int lineNo = 0;
        try (BufferedReader in = new BufferedReader(new FileReader(logPath))) {
            String line;
            while ((line = in.readLine()) != null) {
                lineNo++;
                if (lineNo == 1) header = line;
                if (lineNo == 2) build = line;
                if (line.contains(FloorMaps.SETUP_PREFIX)) {
                    setup = line;
                    frames.clear();
                    robotFinal.clear();
                    robotWords.clear();
                } else if (line.contains(FloorFrame.PREFIX)) {
                    FloorFrame f = FloorFrame.parse(line);
                    if (f != null) frames.add(f);
                } else if (line.contains(FloorMaps.CLUSTER_PREFIX + "final,")) {
                    robotFinal.add(line.substring(line.indexOf(FloorMaps.CLUSTER_PREFIX)));
                } else if (line.contains(",MAP final at ") || line.contains(",FLOOR MAP ")) {
                    robotWords.add(line.substring(line.indexOf(',', 2) + 1));
                }
            }
        }
        System.out.println(header);
        System.out.println(build);
        if (setup == null) {
            System.out.println("No MAPSETUP line: this run had no floor map (FloorMapper off, no camera, or the auto never started).");
            System.exit(1);
        }
        List<String> problems = new ArrayList<>();
        FloorMaps maps = FloorMaps.fromSetupLine(setup, overrides, problems);
        for (String p : problems) System.out.println("NOTE: " + p);
        if (maps == null) {
            System.out.println("The MAPSETUP line could not be read.");
            System.exit(1);
        }
        System.out.println("Camera: " + maps.mount);
        if (!overrides.isEmpty()) System.out.println("CHANGED for this replay: " + String.join(" ", overrides));
        for (String w : robotWords) System.out.println("robot: " + w);

        int used = 0;
        double lastT = 0.0;
        List<double[]> path = new ArrayList<>();
        for (FloorFrame f : frames) {
            if (f.tSec > atSec) break;
            maps.onFrame(f);
            used++;
            lastT = f.tSec;
            path.add(new double[]{f.readX, f.readY, f.readHRad});
        }
        System.out.println();
        System.out.printf(Locale.US, "%d pictures in the log, %d replayed (to %.2f s after Start)%n", frames.size(), used, lastT);
        robotSelfBlobs(frames, maps);

        List<String> report = maps.report("final", lastT, 20);
        System.out.println();
        printReport(maps, report);

        if (overrides.isEmpty() && atSec == Double.MAX_VALUE && !robotFinal.isEmpty()) {
            List<String> mine = new ArrayList<>();
            for (String l : report) if (l.startsWith(FloorMaps.CLUSTER_PREFIX)) mine.add(l);
            boolean same = mine.size() == robotFinal.size();
            for (int i = 0; same && i < mine.size(); i++) same = sameCluster(mine.get(i), robotFinal.get(i));
            System.out.println();
            System.out.println(same ? "CHECK: the replay gives the robot's own final map (" + mine.size() + " cluster lines alike)."
                    : "CHECK FAILED: the replay's clusters differ from the robot's own final MAPC lines (" + mine.size() + " here, " + robotFinal.size() + " in the log). The log may be cut short, or the "
                    + "code has changed since that build.");
        }

        if (out == null) {
            String name = new File(logPath).getName().replaceFirst("\\.log$", "");
            String day = new File(logPath).getAbsoluteFile().getParentFile().getName();
            out = "robot-logs/plots/floor-map/" + day + "_" + name + (overrides.isEmpty() ? "" : "_changed") + (atSec == Double.MAX_VALUE ? "" : String.format(Locale.US, "_at%.1f", atSec)) + ".png";
        }
        File outFile = new File(out);
        if (outFile.getParentFile() != null) outFile.getParentFile().mkdirs();
        String title = new File(logPath).getName() + "   " + header.replaceFirst("^# ", "").replaceFirst(" \\(hub clock\\).*", "") + String.format(Locale.US, "   map at %.1f s", lastT)
                + (overrides.isEmpty() ? "" : "   CHANGED: " + String.join(" ", overrides));
        draw(maps, path, null, title, outFile);
        System.out.println();
        System.out.println("Picture: " + outFile.getPath());
    }

    /** Compares two MAPC lines without the time they were made. */
    private static boolean sameCluster(String a, String b) {
        String[] pa = a.split(","), pb = b.split(",");
        if (pa.length != pb.length) return false;
        for (int i = 3; i < pa.length; i++) if (!pa[i].equals(pb[i])) return false;
        return true;
    }

    private static void printReport(FloorMaps maps, List<String> report) {
        for (String l : report) if (!l.startsWith(FloorMaps.CLUSTER_PREFIX)) System.out.println(l.replaceFirst("^MAP final at [0-9.]+ s \\| ", ""));
        System.out.println();
        System.out.println("CLUSTERS (field frame, inches: +x toward the audience wall, +y toward the Blue Wall; C = confirmed, u = not yet)");
        System.out.println("  kind    #     x      y   about  size (in)   long axis  pictures  seen from     first   last    where");
        for (String l : report) {
            if (!l.startsWith(FloorMaps.CLUSTER_PREFIX)) continue;
            String[] p = l.split(",", 20);
            System.out.printf(Locale.US, "  %-6s %s%-2s %6s %6s  %5s  %4s x %-4s  %5s deg  %6s   %5s in apart  %5s s %5s s  %s%n", p[3], p[5], p[4], p[6], p[7], p[8], p[11], p[12], p[13], p[14], p[15], p[16], p[17], p[19]);
        }
    }

    /**
     * Blobs that sit at the same place in the PICTURE whatever the robot does are part of the robot (an element in the intake, a yellow part): the map cannot tell them from the floor just ahead. Lists the
     * picture places that hold a blob in more than a quarter of the pictures of a pipeline.
     */
    private static void robotSelfBlobs(List<FloorFrame> frames, FloorMaps maps) {
        for (int k = 0; k < maps.pipelines.length; k++) {
            int n = 0;
            int[][] grid = new int[30][24];   // 2 deg cells over +-30 by +-24 deg
            for (FloorFrame f : frames) {
                if (f.pipeline != maps.pipelines[k]) continue;
                n++;
                boolean[][] hit = new boolean[30][24];
                for (int i = 0; i < f.blobs(); i++) {
                    int cx = (int) Math.floor((f.tx[i] + 30.0) / 2.0), cy = (int) Math.floor((f.ty[i] + 24.0) / 2.0);
                    if (cx >= 0 && cx < 30 && cy >= 0 && cy < 24 && !hit[cx][cy]) {
                        hit[cx][cy] = true;
                        grid[cx][cy]++;
                    }
                }
            }
            if (n < 40) continue;
            for (int cx = 0; cx < 30; cx++) {
                for (int cy = 0; cy < 24; cy++) {
                    if (grid[cx][cy] > n / 4) {
                        System.out.printf(Locale.US, "NOTE: %s: a blob near tx %+.0f, ty %+.0f deg in %d of %d pictures, wherever the robot was: probably part of the robot or something it carries.%n",
                                FloorMaps.kindName(k), cx * 2.0 - 29.0, cy * 2.0 - 23.0, grid[cx][cy], n);
                    }
                }
            }
        }
    }

    // ---- the picture ----

    private static final Color[] KIND_FILL = {new Color(230, 160, 0), new Color(215, 40, 40), new Color(40, 90, 220)};
    private static final Color[] KIND_LINE = {new Color(150, 95, 0), new Color(140, 10, 10), new Color(10, 45, 150)};

    /** Draws the maps on the field. {@code truth} (may be null) is a list of {kind, x, y} drawn as crosses: the self test's elements. */
    static void draw(FloorMaps maps, List<double[]> path, List<double[]> truth, String title, File out) throws IOException {
        final int fieldPx = 1000, pad = 60, side = 640, w = pad + fieldPx + 30 + side, h = pad + fieldPx + 50;
        final double span = 152.0, scale = fieldPx / span;
        BufferedImage img = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
        Graphics2D g = img.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        g.setColor(Color.WHITE);
        g.fillRect(0, 0, w, h);
        FloorMap.Settings s = maps.settings;
        double half = s.fieldHalfIn;
        // field x, y to pixels: +x to the right, +y up
        java.util.function.DoubleUnaryOperator X = x -> pad + (x + span / 2.0) * scale, Y = y -> pad + (span / 2.0 - y) * scale;

        // the floor the camera never looked at (or the robot never drove over) is grey
        FloorMap first = maps.maps[0];
        double cell = first.cellIn();
        for (int iy = 0; iy < first.size(); iy++) {
            for (int ix = 0; ix < first.size(); ix++) {
                double cx = first.center(ix), cy = first.center(iy);
                if (Math.abs(cx) > half || Math.abs(cy) > half) continue;
                boolean seen = false;
                for (FloorMap m : maps.maps) seen |= m.seenAt(ix, iy);
                if (!seen) {
                    g.setColor(new Color(226, 226, 226));
                    g.fillRect((int) Math.round(X.applyAsDouble(cx - cell / 2)), (int) Math.round(Y.applyAsDouble(cy + cell / 2)), (int) Math.ceil(cell * scale), (int) Math.ceil(cell * scale));
                }
            }
        }
        // tile seams, walls, field elements
        g.setStroke(new BasicStroke(1f));
        g.setColor(new Color(200, 200, 200));
        for (int t = -48; t <= 48; t += 24) {
            g.drawLine((int) X.applyAsDouble(t), (int) Y.applyAsDouble(half), (int) X.applyAsDouble(t), (int) Y.applyAsDouble(-half));
            g.drawLine((int) X.applyAsDouble(-half), (int) Y.applyAsDouble(t), (int) X.applyAsDouble(half), (int) Y.applyAsDouble(t));
        }
        g.setFont(new Font("SansSerif", Font.PLAIN, 13));
        g.setColor(new Color(120, 120, 120));
        for (int t = -48; t <= 48; t += 24) {
            g.drawString(String.valueOf(t), (int) X.applyAsDouble(t) - 8, (int) Y.applyAsDouble(-half) + 16);
            g.drawString(String.valueOf(t), (int) X.applyAsDouble(-half) - 28, (int) Y.applyAsDouble(t) + 5);
        }
        g.setStroke(new BasicStroke(3f));
        g.setColor(Color.DARK_GRAY);
        g.drawRect((int) X.applyAsDouble(-half), (int) Y.applyAsDouble(half), (int) (2 * half * scale), (int) (2 * half * scale));
        g.setStroke(new BasicStroke(1.5f));
        g.setColor(new Color(110, 110, 110));
        rect(g, X, Y, -19.47, 22.75, 19.47, 24.73);     // the hive's foot bars
        rect(g, X, Y, -19.47, -24.73, 19.47, -22.75);
        g.setStroke(new BasicStroke(1f, BasicStroke.CAP_BUTT, BasicStroke.JOIN_MITER, 10f, new float[]{6f, 5f}, 0f));
        rect(g, X, Y, -s.hiveHalfXIn, -s.hiveHalfYIn, s.hiveHalfXIn, s.hiveHalfYIn);
        g.drawString("hive", (int) X.applyAsDouble(-5), (int) Y.applyAsDouble(1));
        g.setStroke(new BasicStroke(1.5f));
        double[][] flowers = {{68.45, 23.4, 2.4, 2.9}, {-23.4, 68.45, 2.9, 2.4}, {-68.45, -23.4, 2.4, 2.9}, {23.4, -68.45, 2.9, 2.4}};
        for (double[] f : flowers) rect(g, X, Y, f[0] - f[2], f[1] - f[3], f[0] + f[2], f[1] + f[3]);
        g.setColor(new Color(40, 90, 220));
        rect(g, X, Y, -70.1, 47.4, -68.1, 70.1);        // the blue garden and loading zone
        rect(g, X, Y, 23.9, 59.1, 46.6, 70.1);
        g.setColor(new Color(215, 40, 40));
        rect(g, X, Y, 68.1, -70.1, 70.1, -47.4);        // the red garden and loading zone
        rect(g, X, Y, -46.6, -70.1, -23.9, -59.1);
        g.setFont(new Font("SansSerif", Font.BOLD, 15));
        g.setColor(new Color(40, 90, 220));
        g.drawString("BLUE WALL (+y)", (int) X.applyAsDouble(-14), (int) Y.applyAsDouble(half) - 8);
        g.setColor(new Color(215, 40, 40));
        g.drawString("RED WALL (-y)", (int) X.applyAsDouble(-13), (int) Y.applyAsDouble(-half) + 34);
        g.setColor(Color.DARK_GRAY);
        AffineTransform keep = g.getTransform();
        g.rotate(-Math.PI / 2, X.applyAsDouble(half) + 22, Y.applyAsDouble(-16));
        g.drawString("AUDIENCE WALL (+x)", (int) X.applyAsDouble(half) + 22, (int) Y.applyAsDouble(-16));
        g.setTransform(keep);
        g.rotate(-Math.PI / 2, X.applyAsDouble(-half) - 36, Y.applyAsDouble(-12));
        g.drawString("REAR WALL (-x)", (int) X.applyAsDouble(-half) - 36, (int) Y.applyAsDouble(-12));
        g.setTransform(keep);

        // the evidence, cell by cell
        for (int k = 0; k < maps.maps.length; k++) {
            FloorMap m = maps.maps[k];
            Color c = KIND_FILL[Math.min(k, KIND_FILL.length - 1)];
            for (int iy = 0; iy < m.size(); iy++) {
                for (int ix = 0; ix < m.size(); ix++) {
                    double e = m.evidenceAt(ix, iy);
                    if (e < s.cellEvidence / 2.0) continue;
                    int alpha = (int) Math.round(40 + 190 * Math.min(1.0, e / s.evidenceMax));
                    g.setColor(new Color(c.getRed(), c.getGreen(), c.getBlue(), alpha));
                    g.fillRect((int) Math.round(X.applyAsDouble(m.center(ix) - cell / 2)), (int) Math.round(Y.applyAsDouble(m.center(iy) + cell / 2)), (int) Math.ceil(cell * scale), (int) Math.ceil(cell * scale));
                }
            }
        }
        // the robot's path and its last pose
        if (path != null && path.size() > 1) {
            g.setStroke(new BasicStroke(1.5f));
            g.setColor(new Color(90, 90, 90, 170));
            Path2D.Double p = new Path2D.Double();
            p.moveTo(X.applyAsDouble(path.get(0)[0]), Y.applyAsDouble(path.get(0)[1]));
            for (double[] q : path) p.lineTo(X.applyAsDouble(q[0]), Y.applyAsDouble(q[1]));
            g.draw(p);
            double[] a = path.get(0), e = path.get(path.size() - 1);
            g.fill(new Ellipse2D.Double(X.applyAsDouble(a[0]) - 4, Y.applyAsDouble(a[1]) - 4, 8, 8));
            g.drawString("start", (int) X.applyAsDouble(a[0]) + 7, (int) Y.applyAsDouble(a[1]) - 6);
            g.setStroke(new BasicStroke(2f));
            g.setColor(new Color(40, 40, 40));
            double cs = Math.cos(e[2]), sn = Math.sin(e[2]);
            double[][] corners = {{s.robotFrontIn, s.robotHalfWidthIn}, {s.robotFrontIn, -s.robotHalfWidthIn}, {-s.robotBackIn, -s.robotHalfWidthIn}, {-s.robotBackIn, s.robotHalfWidthIn}};
            Path2D.Double r = new Path2D.Double();
            for (int i = 0; i < 4; i++) {
                double fx = e[0] + cs * corners[i][0] - sn * corners[i][1], fy = e[1] + sn * corners[i][0] + cs * corners[i][1];
                if (i == 0) r.moveTo(X.applyAsDouble(fx), Y.applyAsDouble(fy));
                else r.lineTo(X.applyAsDouble(fx), Y.applyAsDouble(fy));
            }
            r.closePath();
            g.draw(r);
            g.drawLine((int) X.applyAsDouble(e[0]), (int) Y.applyAsDouble(e[1]), (int) X.applyAsDouble(e[0] + cs * s.robotFrontIn), (int) Y.applyAsDouble(e[1] + sn * s.robotFrontIn));
        }
        // the truth (self test)
        if (truth != null) {
            g.setStroke(new BasicStroke(2f));
            for (double[] t : truth) {
                g.setColor(Color.BLACK);
                int px = (int) X.applyAsDouble(t[1]), py = (int) Y.applyAsDouble(t[2]);
                g.drawLine(px - 5, py - 5, px + 5, py + 5);
                g.drawLine(px - 5, py + 5, px + 5, py - 5);
            }
        }
        // the clusters, and their list at the side
        int textX = pad + fieldPx + 40, textY = pad + 10;
        g.setFont(new Font("SansSerif", Font.BOLD, 16));
        g.setColor(Color.BLACK);
        g.drawString("Clusters (x, y in inches; about how many; size)", textX, textY);
        textY += 26;
        for (int k = 0; k < maps.maps.length; k++) {
            List<FloorMap.Cluster> cl = maps.maps[k].clusters();
            Color line = KIND_LINE[Math.min(k, KIND_LINE.length - 1)];
            String letter = k == 0 ? "P" : k == 1 ? "R" : "B";
            g.setFont(new Font("SansSerif", Font.BOLD, 15));
            g.setColor(line);
            g.drawString(FloorMaps.kindName(k) + " (" + letter + ")", textX, textY);
            textY += 21;
            int rank = 0, shown = 0;
            for (FloorMap.Cluster c : cl) {
                if (!c.confirmed && c.evidence < 1.0) continue;
                rank++;
                double px = X.applyAsDouble(c.x), py = Y.applyAsDouble(c.y);
                AffineTransform t0 = g.getTransform();
                g.rotate(-Math.toRadians(c.axisDeg), px, py);
                g.setColor(line);
                g.setStroke(c.confirmed ? new BasicStroke(2.5f) : new BasicStroke(1.2f, BasicStroke.CAP_BUTT, BasicStroke.JOIN_MITER, 10f, new float[]{4f, 4f}, 0f));
                double lw = Math.max(c.lengthIn, 4.0) * scale, ww = Math.max(c.widthIn, 4.0) * scale;
                g.draw(new Ellipse2D.Double(px - lw / 2, py - ww / 2, lw, ww));
                g.setTransform(t0);
                g.setFont(new Font("SansSerif", Font.BOLD, 13));
                g.drawString(letter + rank + (c.confirmed ? "" : "?"), (int) (px + Math.max(lw, ww) / 2 + 3), (int) py - 4);
                if (shown < 14) {
                    shown++;
                    g.setFont(new Font("Monospaced", Font.PLAIN, 13));
                    g.setColor(c.confirmed ? Color.BLACK : new Color(120, 120, 120));
                    g.drawString(String.format(Locale.US, "%s%-3s (%6.1f,%6.1f)  about %4.1f  %2.0f x %-2.0f in%s", letter, rank + (c.confirmed ? "" : "?"), c.x, c.y, c.balls, c.lengthIn, c.widthIn,
                            c.viewSpreadIn < 12.0 ? "  one viewpoint" : ""), textX, textY);
                    textY += 18;
                }
            }
            if (rank == 0) {
                g.setFont(new Font("Monospaced", Font.PLAIN, 13));
                g.setColor(new Color(120, 120, 120));
                g.drawString("none", textX, textY);
                textY += 18;
            }
            textY += 10;
        }
        g.setFont(new Font("SansSerif", Font.PLAIN, 13));
        g.setColor(new Color(70, 70, 70));
        String[] notes = {"Grey floor: never looked at, never driven over.", "Colored cells: evidence of an element (darker = more).", "Solid outline: confirmed. Dashed with ?: not yet.",
                "\"one viewpoint\": seen from places under 12 in apart;", "   may be something above the floor.", "Thin line: the robot's path; the box is where it ended.",
                truth == null ? "" : "Black crosses: where the elements really were (self test)."};
        textY = Math.max(textY + 10, h - 50 - notes.length * 18);
        for (String nline : notes) {
            g.drawString(nline, textX, textY);
            textY += 18;
        }
        g.setFont(new Font("SansSerif", Font.BOLD, 15));
        g.setColor(Color.BLACK);
        g.drawString(title.length() > 190 ? title.substring(0, 190) : title, pad - 40, 26);
        g.dispose();
        javax.imageio.ImageIO.write(img, "png", out);
    }

    private static void rect(Graphics2D g, java.util.function.DoubleUnaryOperator X, java.util.function.DoubleUnaryOperator Y, double x0, double y0, double x1, double y1) {
        g.drawRect((int) Math.round(X.applyAsDouble(x0)), (int) Math.round(Y.applyAsDouble(y1)), (int) Math.round(X.applyAsDouble(x1) - X.applyAsDouble(x0)), (int) Math.round(Y.applyAsDouble(y0) - Y.applyAsDouble(y1)));
    }

    // ---- the self test: a made-up field, a made-up drive, and what the map makes of them ----

    private static int failures = 0;

    private static void check(boolean ok, String what) {
        System.out.println((ok ? "  ok    " : "  FAIL  ") + what);
        if (!ok) failures++;
    }

    /** An element of the made-up field: kind, where, how high its center is (a ball on the tiles: its radius), and when it is there. */
    private static final class Thing {
        final int kind;
        final double x, y, heightIn, fromSec, toSec;

        Thing(int kind, double x, double y, double heightIn, double fromSec, double toSec) {
            this.kind = kind;
            this.x = x;
            this.y = y;
            this.heightIn = heightIn;
            this.fromSec = fromSec;
            this.toSec = toSec;
        }
    }

    static boolean selfTest() throws IOException {
        System.out.println("FLOOR MAP SELF TEST");
        failures = 0;

        // 1. the log line keeps a picture
        FloorFrame a = new FloorFrame();
        a.seq = 7;
        a.pipeline = 1;
        a.tSec = 12.3456;
        a.ageMs = 57.6;
        a.x = -12.345;
        a.y = 40.004;
        a.hRad = Math.toRadians(-123.456);
        a.readX = -11.0;
        a.readY = 41.0;
        a.readHRad = Math.toRadians(-120.0);
        a.vxInS = 31.26;
        a.vyInS = -0.04;
        a.wRadS = Math.toRadians(-95.5);
        a.tx = new double[]{-19.512, 3.0};
        a.ty = new double[]{12.954, -0.006};
        a.area = new double[]{0.0015, 0.000212};
        a.wPx = new double[]{59.2, Double.NaN};
        a.hPx = new double[]{44.6, Double.NaN};
        String line = a.toLogLine();
        FloorFrame b = FloorFrame.parse("E,12.400," + line);
        check(b != null && b.seq == 7 && b.pipeline == 1 && b.blobs() == 2 && Math.abs(b.x + 12.35) < 0.006 && Math.abs(Math.toDegrees(b.hRad) + 123.46) < 0.006 && Math.abs(b.tx[0] + 19.51) < 0.006
                && Math.abs(b.ty[1]) < 0.011 && Math.abs(b.area[0] - 0.0015) < 1e-9 && Math.abs(b.area[1] - 0.000212) < 1e-9 && Math.abs(b.wPx[0] - 59) < 0.01 && Double.isNaN(b.wPx[1])
                && Math.abs(Math.toDegrees(b.wRadS) + 95.5) < 0.06, "a picture's log line reads back: " + line);
        check(b != null && b.toLogLine().equals(line), "and writes the same line again");

        // 2. the pose at the moment of the picture
        PoseHistory hist = new PoseHistory(64);
        for (int i = 0; i <= 20; i++) {   // 30 ms loops, 40 in/s along x, turning 120 deg/s through +-180
            double t = i * 0.030;
            hist.add((long) (t * 1e9), -30.0 + 40.0 * t, 20.0, PoseHistory.wrap(Math.toRadians(150.0 + 120.0 * t)));
        }
        double[] at = new double[6];
        double tq = 20 * 0.030 - 0.058;
        hist.at((long) (tq * 1e9), at);
        check(Math.abs(at[0] - (-30.0 + 40.0 * tq)) < 0.01 && Math.abs(Math.toDegrees(PoseHistory.wrap(at[2] - Math.toRadians(150.0 + 120.0 * tq)))) < 0.01 && Math.abs(at[3] - 40.0) < 0.01
                && Math.abs(Math.toDegrees(at[5]) - 120.0) < 0.01, String.format(Locale.US, "the pose 58 ms ago is interpolated, through the +-180 deg wrap (x %.2f, heading %.2f deg, %.1f in/s, %.1f deg/s)",
                at[0], Math.toDegrees(at[2]), at[3], Math.toDegrees(at[5])));

        // 3. a made-up field and drive
        PollenCameraModel.Mount mapMount = new PollenCameraModel.Mount(2.15, 4.19, 11.51, 22.03, -3.21, -1.84);
        PollenCameraModel.Mount trueMount = new PollenCameraModel.Mount(2.15, 4.19, 11.51, 22.33, -3.01, -1.84);   // the real camera is 0.3 deg off in pitch and 0.2 deg in yaw from what the map believes
        FloorMap.Settings st = new FloorMap.Settings();
        int[] pipes = {0, 1, 2};
        double[] diam = {2.8, 3.6, 3.6};
        FloorMaps direct = new FloorMaps(mapMount, st, pipes, diam);
        double[][] way = {{-63.4, 16, 0}, {-45, 30, 35}, {-30, 30, 0}, {-10, 34, 15}, {4, 36, 5}, {4, 36, 75}, {4, 40, 100}, {4, 40, -5}, {14, 40, -5}};
        double[] reached = new double[way.length];
        List<double[]> poses = drive(way, 20.0, 60.0, 1.0 / 53.0, reached);   // one pose per camera picture (53 a second)
        double takenSec = reached[4] + 0.2, fallsSec = reached[6];
        List<Thing> things = new ArrayList<>();
        things.add(new Thing(0, -20.0, 43.0, 1.4, 0, 1e9));                     // a lone pollen
        things.add(new Thing(0, 9.0, 55.0, 1.4, 0, 1e9));                       // three pollen touching
        things.add(new Thing(0, 11.6, 56.0, 1.4, 0, 1e9));
        things.add(new Thing(0, 10.0, 58.4, 1.4, 0, 1e9));
        things.add(new Thing(0, -37.0, 30.0, 1.4, 0, reached[2]));              // on the robot's path: it is driven over (and so taken in)
        things.add(new Thing(0, 32.0, 36.0, 1.4, 0, takenSec));                 // taken by someone else while the robot looks away
        things.add(new Thing(0, 34.0, 58.0, 5.0, 0, 1e9));                      // yellow 5 in above the floor (in another robot): not on the tiles
        things.add(new Thing(1, 22.0, 30.0, 1.8, 0, 1e9));                      // a red nectar
        things.add(new Thing(0, 30.0, 44.0, 1.4, fallsSec, 1e9));               // a pollen that falls onto floor the robot has already seen empty
        Random rnd = new Random(8533);
        List<String> logLines = new ArrayList<>();
        List<double[]> path = new ArrayList<>();
        logLines.add("E,0.000," + direct.setupLine());
        int seq = 0, kind = 0, nectarLeft = 0;
        boolean nextRed = true;
        double stageStart = 0.0, deadUntil = 0.0;
        for (int i = 0; i < poses.size(); i += 2) {   // the loop reads every second picture
            double[] p = poses.get(i);
            double t = i / 53.0;
            // the camera's pipelines as the robot cycles them: the pollen for 400 ms, two pictures of one nectar color, the pollen again; a switch gives no picture for 70 ms
            if (t < deadUntil) continue;
            int j = Math.min(poses.size() - 1, i + 3);   // the robot reads the picture 3 pictures (57 ms) after it was taken
            double[] read = poses.get(j);
            FloorFrame f = picture(things, kind, t, p, trueMount, diam[kind], st, rnd);
            f.seq = ++seq;
            f.pipeline = pipes[kind];
            f.tSec = t + 0.057;
            f.ageMs = 57;
            f.readX = read[0];
            f.readY = read[1];
            f.readHRad = read[2];
            double[] next = poses.get(Math.min(poses.size() - 1, i + 1)), prev = poses.get(Math.max(0, i - 1));
            f.vxInS = (next[0] - prev[0]) * 53.0 / 2.0;
            f.vyInS = (next[1] - prev[1]) * 53.0 / 2.0;
            f.wRadS = PoseHistory.wrap(next[2] - prev[2]) * 53.0 / 2.0;
            String l = f.toLogLine();
            logLines.add("E," + String.format(Locale.US, "%.3f", f.tSec) + "," + l);
            direct.onFrame(FloorFrame.parse(l));
            path.add(new double[]{read[0], read[1], read[2]});
            if (kind == 0 && t - stageStart >= 0.400) {
                kind = nextRed ? 1 : 2;
                nextRed = !nextRed;
                nectarLeft = 2;
                deadUntil = t + 0.070;
            } else if (kind != 0 && --nectarLeft <= 0) {
                kind = 0;
                deadUntil = t + 0.070;
                stageStart = deadUntil;
            }
        }
        double tEnd = poses.size() / 53.0;
        List<String> report = direct.report("final", tEnd, 20);
        System.out.println();
        printReport(direct, report);
        System.out.println();

        List<FloorMap.Cluster> pollen = direct.maps[0].clusters(), red = direct.maps[1].clusters(), blue = direct.maps[2].clusters();
        FloorMap.Cluster lone = nearest(pollen, -20.0, 43.0), trio = nearest(pollen, 10.2, 56.5), fallen = nearest(pollen, 30.0, 44.0);
        check(lone != null && lone.confirmed && Math.hypot(lone.x + 20.0, lone.y - 43.0) < 2.5 && lone.balls > 0.6 && lone.balls < 1.5,
                "the lone pollen at (-20, 43) is a confirmed cluster within 2.5 in, about one element" + describe(lone));
        check(trio != null && trio.confirmed && Math.hypot(trio.x - 10.2, trio.y - 56.5) < 3.0 && trio.balls > 2.2 && trio.balls < 3.8,
                "the three touching pollen about (10.2, 56.5) are ONE confirmed cluster within 3 in, about three elements" + describe(trio));
        check(fallen != null && fallen.confirmed && Math.hypot(fallen.x - 30.0, fallen.y - 44.0) < 2.5 && fallen.firstSec > fallsSec,
                String.format(Locale.US, "the pollen that fell at %.1f s onto (30, 44), floor the robot had seen empty, is confirmed and first seen after that", fallsSec) + describe(fallen));
        check(noneNear(pollen, -37.0, 30.0, 6.0), "nothing is left at (-37, 30): the robot drove over that pollen");
        check(noneNear(pollen, 32.0, 36.0, 5.0), String.format(Locale.US, "nothing is left at (32, 36): that pollen was taken at %.1f s and the floor was seen empty afterwards", takenSec));
        boolean ghost = false;
        for (FloorMap.Cluster c : pollen) if (c.confirmed && c != lone && c != trio && c != fallen && c.viewSpreadIn >= 12.0) ghost = true;
        check(!ghost, "the yellow 5 in above the floor gives no confirmed cluster that was seen from places 12 in apart");
        FloorMap.Cluster nectar = nearest(red, 22.0, 30.0);
        check(nectar != null && nectar.evidence >= 1.0 && Math.hypot(nectar.x - 22.0, nectar.y - 30.0) < 2.5,
                "the red nectar at (22, 30) is in the red map within 2.5 in (confirmed or not: a nectar color gets one look in about 1.2 s)" + describe(nectar));
        int blueConfirmed = 0;
        for (FloorMap.Cluster c : blue) if (c.confirmed) blueConfirmed++;
        check(blueConfirmed == 0, "the blue map is empty");

        // 4. the same pictures from the log lines give the same map
        FloorMaps replay = null;
        for (String l : logLines) {
            if (l.contains(FloorMaps.SETUP_PREFIX)) replay = FloorMaps.fromSetupLine(l, null, new ArrayList<>());
            else if (replay != null) replay.onFrame(FloorFrame.parse(l));
        }
        check(replay != null && replay.report("final", tEnd, 20).equals(report), "the map built again from the log lines (setup line and pictures) is the same, line for line");

        // 5. a setting changed by name
        List<String> problems = new ArrayList<>();
        List<String> over = new ArrayList<>();
        over.add("cellIn=2");
        over.add("pitchDownDeg=23.5");
        over.add("noSuchThing=1");
        FloorMaps changed = FloorMaps.fromSetupLine(logLines.get(0), over, problems);
        check(changed != null && changed.settings.cellIn == 2.0 && changed.mount.pitchDownDeg == 23.5 && changed.mount.heightIn == 11.51 && problems.size() == 1,
                "settings and mount values are changed by name, and an unknown name is reported (" + problems + ")");

        File out = new File("build/visioncheck/floor-map-selftest.png");
        out.getParentFile().mkdirs();
        List<double[]> truth = new ArrayList<>();
        for (Thing th : things) if (th.toSec > tEnd && th.heightIn < 3.0) truth.add(new double[]{th.kind, th.x, th.y});
        draw(direct, path, truth, "SELF TEST: a made-up field and drive (the crosses are the elements still on the tiles at the end)", out);
        System.out.println("  picture: " + out.getPath());
        System.out.println(failures == 0 ? "SELF TEST PASSED" : "SELF TEST FAILED: " + failures + " check(s)");
        return failures == 0;
    }

    private static String describe(FloorMap.Cluster c) {
        return c == null ? " [no cluster there]" : String.format(Locale.US, " [at (%.1f, %.1f), about %.1f, evidence %.1f, %s, %d pictures, viewpoints %.0f in apart]", c.x, c.y, c.balls, c.evidence,
                c.confirmed ? "confirmed" : "NOT confirmed", c.frames, c.viewSpreadIn);
    }

    private static FloorMap.Cluster nearest(List<FloorMap.Cluster> list, double x, double y) {
        FloorMap.Cluster best = null;
        for (FloorMap.Cluster c : list) if (Math.hypot(c.x - x, c.y - y) < 8.0 && (best == null || Math.hypot(c.x - x, c.y - y) < Math.hypot(best.x - x, best.y - y))) best = c;
        return best;
    }

    private static boolean noneNear(List<FloorMap.Cluster> list, double x, double y, double withinIn) {
        for (FloorMap.Cluster c : list) if (c.evidence >= 1.0 && Math.hypot(c.x - x, c.y - y) < withinIn) return false;
        return true;
    }

    /** Poses {x, y, heading rad} along the waypoints {x, y, heading deg}, one per time step, at these speeds. */
    private static List<double[]> drive(double[][] way, double inPerSec, double degPerSec, double dt, double[] reachedSec) {
        List<double[]> out = new ArrayList<>();
        for (int i = 0; i + 1 < way.length; i++) {
            reachedSec[i] = out.size() * dt;
            double dx = way[i + 1][0] - way[i][0], dy = way[i + 1][1] - way[i][1], dh = way[i + 1][2] - way[i][2];
            double time = Math.max(Math.hypot(dx, dy) / inPerSec, Math.abs(dh) / degPerSec);
            int steps = Math.max(1, (int) Math.ceil(time / dt));
            for (int k = 0; k < steps; k++) {
                double f = (double) k / steps;
                out.add(new double[]{way[i][0] + f * dx, way[i][1] + f * dy, Math.toRadians(way[i][2] + f * dh)});
            }
        }
        double[] last = way[way.length - 1];
        reachedSec[way.length - 1] = out.size() * dt;
        for (int k = 0; k < 53; k++) out.add(new double[]{last[0], last[1], Math.toRadians(last[2])});   // a second standing at the end
        return out;
    }

    /** What the camera's pipeline for this kind reports from this pose: every element in the picture, with touching ones merged into one blob, a little noise on the angles. */
    private static FloorFrame picture(List<Thing> things, int kind, double t, double[] pose, PollenCameraModel.Mount trueMount, double diameterIn, FloorMap.Settings st, Random rnd) {
        List<double[]> blobs = new ArrayList<>();   // tx, ty, area, angular diameter
        double norm = Math.PI / (4.0 * Math.tan(Math.toRadians(st.hFovDeg / 2.0)) * Math.tan(Math.toRadians(st.vFovDeg / 2.0)));
        for (Thing th : things) {
            if (th.kind != kind || t < th.fromSec || t >= th.toSec) continue;
            PollenCameraModel m = new PollenCameraModel(trueMount, th.heightIn);
            double[] rel = PollenCameraModel.fieldToRobot(pose[0], pose[1], pose[2], th.x, th.y);
            PollenCameraModel.Picture p = m.project(rel[0], rel[1]);
            if (!PollenCameraModel.inView(p, st.hFovDeg, st.vFovDeg, 0.0)) continue;
            double d = m.lensDistanceIn(rel[0], rel[1]);
            double area = norm * (diameterIn * diameterIn / 4.0) / (d * d) * st.sizeFill * (1.0 + 0.1 * rnd.nextGaussian());   // a lone ball's blob: the share of the disc the pipeline keeps, give or take a tenth
            blobs.add(new double[]{p.txDeg + 0.2 * rnd.nextGaussian(), p.tyDeg + 0.3 * rnd.nextGaussian(), area, Math.toDegrees(diameterIn / d)});
        }
        boolean merged = true;
        while (merged) {   // touching blobs are one blob: the sizes add, the center is their middle
            merged = false;
            for (int i = 0; i < blobs.size() && !merged; i++) {
                for (int j = i + 1; j < blobs.size() && !merged; j++) {
                    double[] p = blobs.get(i), q = blobs.get(j);
                    if (Math.hypot(p[0] - q[0], p[1] - q[1]) < 1.15 * (p[3] + q[3]) / 2.0) {
                        double w = p[2] + q[2];
                        blobs.set(i, new double[]{(p[0] * p[2] + q[0] * q[2]) / w, (p[1] * p[2] + q[1] * q[2]) / w, w, Math.max(p[3], q[3]) + Math.hypot(p[0] - q[0], p[1] - q[1]) / 2.0});
                        blobs.remove(j);
                        merged = true;
                    }
                }
            }
        }
        FloorFrame f = new FloorFrame();
        f.x = pose[0];
        f.y = pose[1];
        f.hRad = pose[2];
        int n = blobs.size();
        f.tx = new double[n];
        f.ty = new double[n];
        f.area = new double[n];
        f.wPx = new double[n];
        f.hPx = new double[n];
        for (int i = 0; i < n; i++) {
            f.tx[i] = blobs.get(i)[0];
            f.ty[i] = blobs.get(i)[1];
            f.area[i] = blobs.get(i)[2];
            f.wPx[i] = Double.NaN;
            f.hPx[i] = Double.NaN;
        }
        return f;
    }
}
