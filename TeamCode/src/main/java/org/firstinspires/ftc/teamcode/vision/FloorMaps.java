package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * THE FLOOR MAPS OF A RUN (2026-12-06, a prototype that only LOGS; specs/vision.md section 7): one {@link FloorMap} per camera pipeline (yellow pollen, red nectar, blue nectar), the one way a picture goes
 * into them, and the report lines. The robot (subsystems/FloorMapper) and the PC tool (tools/vision/FloorMapFromLog.java) both use exactly this, so a log's pictures give the robot's map again. Pure.
 *
 * THE LOG LINES it writes and reads:
 *   MAPSETUP name=value ...   the camera's mount, the pipelines with their ball diameters, and every setting of the map
 *   MAPF,...                  one picture (see {@link FloorFrame})
 *   MAP label at t | ...      a report in words, one line per kind
 *   MAPC,label,t,kind,rank,C or u,x,y,elements,evidence,cells,length,width,axis deg,pictures,viewpoint spread,first seen,last sighted,last looked at,place
 *                             one cluster of a report (C = confirmed, u = not yet); positions in the field frame, inches; times in seconds since the mapper started
 */
public final class FloorMaps {

    public static final String SETUP_PREFIX = "MAPSETUP ", CLUSTER_PREFIX = "MAPC,";
    private static final String[] KIND_NAMES = {"pollen", "red nectar", "blue nectar"}, KIND_TOKENS = {"pollen", "red", "blue"};

    public final FloorMap.Settings settings;
    public final PollenCameraModel.Mount mount;
    /** Per kind: the camera pipeline that finds it, and the ball's diameter. Kind 0 is the pollen, 1 the red nectar, 2 the blue nectar. */
    public final int[] pipelines;
    public final double[] diametersIn;
    public final FloorMap[] maps;

    public FloorMaps(PollenCameraModel.Mount mount, FloorMap.Settings settings, int[] pipelines, double[] diametersIn) {
        this.mount = mount;
        this.settings = settings;
        this.pipelines = pipelines.clone();
        this.diametersIn = diametersIn.clone();
        maps = new FloorMap[pipelines.length];
        for (int k = 0; k < maps.length; k++) maps[k] = new FloorMap(settings, mount, diametersIn[k]);
    }

    public static String kindName(int kind) {
        return kind < KIND_NAMES.length ? KIND_NAMES[kind] : "kind " + kind;
    }

    public static String kindToken(int kind) {
        return kind < KIND_TOKENS.length ? KIND_TOKENS[kind] : "kind" + kind;
    }

    /** The kind a pipeline finds, or -1 for a pipeline that is none of ours. */
    public int kindOf(int pipeline) {
        for (int k = 0; k < pipelines.length; k++) if (pipelines[k] == pipeline) return k;
        return -1;
    }

    /** One picture into the maps: the floor under the robot is emptied in every map, and the blobs go into the map of the picture's pipeline. True when that map used the picture. */
    public boolean onFrame(FloorFrame f) {
        for (FloorMap m : maps) m.clearFootprint(f.readX, f.readY, f.readHRad, f.tSec);
        int kind = kindOf(f.pipeline);
        return kind >= 0 && maps[kind].addFrame(f);
    }

    // ---- the setup line ----

    public String setupLine() {
        StringBuilder sb = new StringBuilder(SETUP_PREFIX);
        sb.append(String.format(Locale.US, "lensFwdIn=%s lensLeftIn=%s lensHeightIn=%s pitchDownDeg=%s yawDeg=%s rollDeg=%s", mount.fwdIn, mount.leftIn, mount.heightIn, mount.pitchDownDeg, mount.yawDeg,
                mount.rollDeg));
        sb.append(" pipelines=");
        for (int k = 0; k < pipelines.length; k++) sb.append(k == 0 ? "" : ";").append(pipelines[k]);
        sb.append(" diametersIn=");
        for (int k = 0; k < diametersIn.length; k++) sb.append(k == 0 ? "" : ";").append(diametersIn[k]);
        sb.append(' ').append(settings.describe());
        return sb.toString();
    }

    /**
     * The maps a setup line describes, with any "name=value" of {@code overrides} applied after it (a setting of the map, or one of the mount's six names). Null when the text is not a setup line; a name
     * that is not known is reported in {@code problems}.
     */
    public static FloorMaps fromSetupLine(String text, List<String> overrides, List<String> problems) {
        int at = text.indexOf(SETUP_PREFIX);
        if (at < 0) return null;
        List<String> pairs = new ArrayList<>();
        for (String p : text.substring(at + SETUP_PREFIX.length()).trim().split("\\s+")) pairs.add(p);
        int fromLog = pairs.size();
        if (overrides != null) pairs.addAll(overrides);
        FloorMap.Settings s = new FloorMap.Settings();
        double[] m = {0, 0, 10, 20, 0, 0};
        String[] mountNames = {"lensFwdIn", "lensLeftIn", "lensHeightIn", "pitchDownDeg", "yawDeg", "rollDeg"};
        int[] pipes = {0, 1, 2};
        double[] diam = {2.8, 3.6, 3.6};
        for (int i = 0; i < pairs.size(); i++) {
            String p = pairs.get(i);
            int eq = p.indexOf('=');
            if (eq <= 0) continue;
            String name = p.substring(0, eq), value = p.substring(eq + 1);
            try {
                boolean known = false;
                for (int j = 0; j < mountNames.length; j++) {
                    if (mountNames[j].equals(name)) {
                        m[j] = Double.parseDouble(value);
                        known = true;
                    }
                }
                if (name.equals("pipelines")) {
                    String[] v = value.split(";");
                    pipes = new int[v.length];
                    for (int j = 0; j < v.length; j++) pipes[j] = Integer.parseInt(v[j]);
                    known = true;
                } else if (name.equals("diametersIn")) {
                    String[] v = value.split(";");
                    diam = new double[v.length];
                    for (int j = 0; j < v.length; j++) diam[j] = Double.parseDouble(v[j]);
                    known = true;
                }
                if (!known && !s.set(name, value) && problems != null) problems.add((i < fromLog ? "the log's " : "") + name + "=" + value + " is not a value of the map");
            } catch (NumberFormatException e) {
                if (problems != null) problems.add(p + " is not a number");
            }
        }
        if (pipes.length != diam.length) return null;
        return new FloorMaps(new PollenCameraModel.Mount(m[0], m[1], m[2], m[3], m[4], m[5]), s, pipes, diam);
    }

    // ---- the report ----

    /** Where a field point is, in words: which half, and the field element it is at, if any. */
    public static String place(double x, double y) {
        String half = y >= 0 ? "blue half" : "red half";
        if (Math.abs(x) <= 21.0 && Math.abs(y) <= 26.0) return half + " under the hive";
        double[][] flowers = {{68.45, 23.4}, {-23.4, 68.45}, {-68.45, -23.4}, {23.4, -68.45}};
        for (double[] fl : flowers) if (Math.hypot(x - fl[0], y - fl[1]) <= 9.0) return half + " at a flower";
        if (x <= -64.0 && y >= 45.0) return half + " at the blue garden";
        if (x >= 64.0 && y <= -45.0) return half + " at the red garden";
        return half;
    }

    /**
     * The maps as log lines: one line in words per kind, then one MAPC line per cluster (every confirmed one up to {@code maxPerKind}, and the unconfirmed ones with at least 1.0 of evidence).
     * {@code label} says when it was made (no commas).
     */
    public List<String> report(String label, double tSec, int maxPerKind) {
        List<String> out = new ArrayList<>();
        List<String> clusterLines = new ArrayList<>();
        label = label.replace(',', ' ');
        for (int k = 0; k < maps.length; k++) {
            List<FloorMap.Cluster> all = maps[k].clusters();
            int confirmed = 0, unconfirmed = 0, rank = 0;
            double balls = 0;
            for (FloorMap.Cluster c : all) {
                if (c.confirmed) {
                    confirmed++;
                    balls += c.balls;
                } else {
                    unconfirmed++;
                }
                if (rank < maxPerKind && (c.confirmed || c.evidence >= 1.0)) {
                    rank++;
                    clusterLines.add(String.format(Locale.US, "%s%s,%.2f,%s,%d,%s,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.0f,%d,%.1f,%.2f,%.2f,%.2f,%s", CLUSTER_PREFIX, label, tSec, kindToken(k), rank,
                            c.confirmed ? "C" : "u", c.x, c.y, c.balls, c.evidence, c.cells, c.lengthIn, c.widthIn, c.axisDeg, c.frames, c.viewSpreadIn, c.firstSec, c.lastHitSec, c.lastSeenSec, place(c.x, c.y)));
                }
            }
            out.add(String.format(Locale.US, "MAP %s at %.2f s | %s (pipeline %d): %d confirmed cluster%s holding about %.1f, %d not confirmed | %s", label, tSec, kindName(k), pipelines[k], confirmed,
                    confirmed == 1 ? "" : "s", balls, unconfirmed, maps[k].statsText()));
        }
        out.addAll(clusterLines);
        return out;
    }
}
