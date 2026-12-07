package org.firstinspires.ftc.teamcode.vision;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * THE FLOOR MAP OF ONE KIND OF ELEMENT (2026-12-06, a prototype that only LOGS; specs/vision.md section 7): where on the field the camera has seen pollen (or red nectar, or blue nectar) lying on the tiles,
 * built up while the robot drives its auto. Pure: no hardware and no SDK, so tools/vision/FloorMapFromLog.java builds the same map on a PC from the pictures in a run log.
 *
 * THE FIELD IS A GRID of cells (3 in). Every cell holds EVIDENCE that an element lies in it:
 *  - A SIGHTING ADDS. A blob is placed on the floor with the robot's pose at the moment of the picture. How well it is placed depends on how far away it is (a camera 10 in above the ball is off about
 *    2 in per degree at 36 in and 16 in per degree at 96 in, along the line of sight; sideways it is about 1 in at 60 in), on how fast the robot was moving and turning, and on nothing else. The evidence
 *    is spread over the cells the element may be in, so a near sighting adds a sharp peak and a far one a faint streak along the line of sight.
 *  - A CLEAR VIEW OF EMPTY FLOOR SUBTRACTS. A cell that is well inside the picture and near enough, with no blob that could be in it, loses evidence. This is how an element that was taken or rolled away
 *    leaves the map, and how the streak of a far sighting is cut down to the element once the robot is closer.
 *  - FLOOR THAT IS NOT SEEN KEEPS ITS VALUE. Nothing fades with time (the user, 2026-12-06: the next picture of a place says whether its elements are still there).
 *  - THE FLOOR UNDER THE ROBOT IS EMPTY: whatever was there has been taken in or pushed away.
 * Only a picture from a NEW VIEWPOINT is used (the robot has moved or turned a little, or half a second has passed): thirty pictures a second from the same place say the same thing thirty times, and their
 * error is the same each time.
 *
 * A CLUSTER is a patch of neighbouring cells with evidence. It is CONFIRMED when it has enough evidence from enough pictures. With it come its center, its long axis and size, how many elements it seems to
 * hold (from the blobs' sizes against the size of one ball at that distance, averaged over the pictures), and from how far apart the robot saw it: something above the floor (on another robot, in a flower)
 * does not stay on one floor spot when it is seen from two places, so a cluster seen from one place only is the least certain.
 */
public final class FloorMap {

    /** Every number of the map. The fields are public and plain so the log can list them and the PC tool can change them by name. */
    public static final class Settings {
        /** The grid: the cell size, and the walls' distance from the field center (FieldGeometry.HALF_IN). */
        public double cellIn = 3.0, fieldHalfIn = 71.0;
        /** The picture's full angles of view. */
        public double hFovDeg = 54.5, vFovDeg = 42.0;
        /** A blob whose floor point is farther than this from the lens is not placed: its distance is a guess (about 11 in at 96 in). */
        public double maxRangeIn = 96.0;
        /** A blob this near the picture's edge is cut off, so its center is not the element's: it is not placed, it only keeps its floor from counting as empty. */
        public double edgeMarginDeg = 1.5;
        /** Floor counts as "seen empty" only this far inside the picture, fully out to missFullIn from the lens and not at all beyond missZeroIn (a far ball can be too small for the pipeline). */
        public double missMarginDeg = 3.0, missFullIn = 36.0, missZeroIn = 72.0;
        /** A picture with this many blobs or more may have left some out (the camera sends a limited number): it does not show floor to be empty. */
        public int missMaxBlobs = 30;
        /**
         * How well a blob is placed: the camera's pitch (robot rocking, calibration) and bearing (heading, calibration), a floor of position error, and the doubt in the picture's time. Checked against the
         * turning tests of 2026-12-06 (one pollen, pictures read the first time they reach the hub): the blob was 0.30 deg from its predicted bearing at 50 to 120 deg/s and 0.46 to 0.61 deg at 120 to
         * 200 deg/s (the growth is 3 to 4.5 ms of time doubt; 0.005 here, it was a guess of 0.010), and 0.37 to 0.5 deg in pitch while turning.
         */
        public double sigmaPitchDeg = 0.7, sigmaBearingDeg = 0.7, sigmaBaseIn = 1.5, sigmaTimeSec = 0.005;
        /** A sighting counts fully when its error along the line of sight is at most this; a worse one counts in proportion. */
        public double refSigmaIn = 3.0;
        /**
         * Only a sighting placed at least this well (out to about 58 in) counts as one of a cell's PICTURES and for the spread of its viewpoints: a far sighting's streak covers so much floor that something
         * above the floor would seem to stay in place. So a cluster seen only from afar is never confirmed.
         */
        public double strongSigmaIn = 4.5;
        /** A picture taken while the robot turned faster than this is not used (rolling shutter, and 10 ms of doubt is 2 deg). */
        public double maxTurnDegPerS = 200.0;
        /** The evidence of one full sighting, of one clear view of empty floor, and the limits a cell is kept within. */
        public double hit = 1.2, miss = 0.6, evidenceMin = -1.0, evidenceMax = 3.0;
        /** A blob may be in the cells within this many sigma of its floor point: they get its evidence and are not "seen empty". */
        public double gateSigma = 2.5;
        /** A picture is a new viewpoint when the robot moved or turned this much since the last one used, or this long has passed. */
        public double newViewMoveIn = 1.5, newViewTurnDeg = 3.0, newViewWaitSec = 0.5;
        /**
         * A blob's size against one ball at its distance. A lone pollen measures this share of the full disc: 0.62 is the middle of the 92 blobs of the three known pollen in the calibration run of
         * 2026-12-06 01:36 (0.5 to 0.85, alike from 18 to 95 in); NOT measured for nectar. Below sizeMinRatio of one ball it is not an element there (that run's stray specks next to a near pollen were
         * under 0.05), above sizeMaxRatio it is something big and near.
         */
        public double sizeFill = 0.62, sizeMinRatio = 0.3, sizeMaxRatio = 25.0;
        public int maxBallsPerBlob = 12;
        /** The element count of a cell is an average over about this many pictures (weighted like the sightings). */
        public double countMemory = 8.0;
        /** A cell belongs to a cluster from this evidence on; a cluster is confirmed from this total evidence and this many pictures. */
        public double cellEvidence = 0.4, clusterEvidence = 2.5;
        public int clusterMinFrames = 3;
        /** A floor point this far outside the walls is still taken (pose and placing error); farther out it is not on the field. */
        public double wallSlackIn = 2.0;
        /** The hive's supports (foot bars and legs) hide the floor between them: no "seen empty" inside this rectangle about the field center. */
        public double hiveHalfXIn = 21.0, hiveHalfYIn = 26.0;
        /** The robot's rectangle about its origin (ChassisProfile) and how much wider the floor it empties is taken to be. */
        public double robotBackIn = 7.6, robotFrontIn = 9.9, robotHalfWidthIn = 6.85, robotClearMarginIn = 2.0;

        /** Every value as "name=value" (read back by name, so the order does not matter). */
        public String describe() {
            StringBuilder sb = new StringBuilder();
            for (Field f : Settings.class.getFields()) {
                if (Modifier.isStatic(f.getModifiers())) continue;
                try {
                    if (sb.length() > 0) sb.append(' ');
                    sb.append(f.getName()).append('=').append(f.get(this));
                } catch (IllegalAccessException ignored) {
                    // a public field: cannot happen
                }
            }
            return sb.toString();
        }

        /** Sets one value by its name; false when there is no such value or the text is not a number. */
        public boolean set(String name, String value) {
            try {
                Field f = Settings.class.getField(name);
                if (f.getType() == int.class) f.setInt(this, (int) Math.round(Double.parseDouble(value)));
                else if (f.getType() == double.class) f.setDouble(this, Double.parseDouble(value));
                else return false;
                return true;
            } catch (NoSuchFieldException | IllegalAccessException | NumberFormatException e) {
                return false;
            }
        }
    }

    /** A patch of the map. Positions in the field frame (inches), times in seconds on the frames' clock. */
    public static final class Cluster {
        public double x, y;
        /** About how many elements it holds (0 when it was never seen well enough to count). */
        public double balls;
        public double evidence;
        public int cells;
        /** The patch's size along its long axis and across it, and the long axis' direction in the field frame (deg, -90 to 90). */
        public double lengthIn, widthIn, axisDeg;
        /** The most pictures any one of its cells was sighted in, and how far apart the robot's viewpoints were. */
        public int frames;
        public double viewSpreadIn;
        public double firstSec, lastHitSec, lastSeenSec;
        public boolean confirmed;
    }

    /** What happened to the pictures and the blobs, for the report. */
    public int framesSeen, framesUsed, skippedFastTurn, skippedSameView;
    public int blobsPlaced, blobsEdge, blobsHorizon, blobsFar, blobsOutside, blobsSmall, blobsBig;

    private final Settings s;
    private final PollenCameraModel model;
    private final double ballDiameterIn;
    private final int n;
    private final double originIn;   // the grid's low corner (both axes)
    private final float[] evidence, balls, ballsW, view0X, view0Y, viewSpread, firstSec, lastHitSec, lastSeenSec;
    private final int[] hits;
    // one picture's working values, valid where the stamp matches
    private final float[] addNow, ballsNow;
    private final boolean[] strongNow;
    private final int[] gateStamp, ballsStamp;
    private int stamp = 0;
    private boolean haveLast = false;
    private double lastX, lastY, lastH, lastT;
    private final double[] tan = new double[2];

    public FloorMap(Settings settings, PollenCameraModel.Mount mount, double ballDiameterIn) {
        this.s = settings;
        this.ballDiameterIn = ballDiameterIn;
        this.model = new PollenCameraModel(mount, ballDiameterIn / 2.0);
        this.n = (int) Math.ceil(2.0 * (s.fieldHalfIn + s.wallSlackIn) / s.cellIn);
        this.originIn = -n * s.cellIn / 2.0;
        int cells = n * n;
        evidence = new float[cells];
        balls = new float[cells];
        ballsW = new float[cells];
        view0X = new float[cells];
        view0Y = new float[cells];
        viewSpread = new float[cells];
        firstSec = new float[cells];
        lastHitSec = new float[cells];
        lastSeenSec = new float[cells];
        hits = new int[cells];
        addNow = new float[cells];
        ballsNow = new float[cells];
        strongNow = new boolean[cells];
        gateStamp = new int[cells];
        ballsStamp = new int[cells];
        java.util.Arrays.fill(lastSeenSec, -1f);
    }

    // ---- the grid, for drawing ----

    public int size() {
        return n;
    }

    public double cellIn() {
        return s.cellIn;
    }

    /** The field coordinate of the center of cell i (the same for x and y). */
    public double center(int i) {
        return originIn + (i + 0.5) * s.cellIn;
    }

    public double evidenceAt(int ix, int iy) {
        return evidence[iy * n + ix];
    }

    /** True when the cell was ever sighted, seen empty, or driven over. */
    public boolean seenAt(int ix, int iy) {
        return lastSeenSec[iy * n + ix] >= 0f;
    }

    /** The share of the field's cells (inside the walls) that were ever looked at or driven over. */
    public double seenShare() {
        int in = 0, seen = 0;
        for (int iy = 0; iy < n; iy++) {
            for (int ix = 0; ix < n; ix++) {
                if (Math.abs(center(ix)) > s.fieldHalfIn || Math.abs(center(iy)) > s.fieldHalfIn) continue;
                in++;
                if (lastSeenSec[iy * n + ix] >= 0f) seen++;
            }
        }
        return in == 0 ? 0.0 : (double) seen / in;
    }

    private int cellOf(double v) {
        return (int) Math.floor((v - originIn) / s.cellIn);
    }

    // ---- the robot's own floor ----

    /** The floor under the robot (pose in inches and radians) holds nothing: it was taken in or pushed away. */
    public void clearFootprint(double x, double y, double hRad, double tSec) {
        double c = Math.cos(hRad), sn = Math.sin(hRad), m = s.robotClearMarginIn;
        double reach = Math.hypot(Math.max(s.robotFrontIn, s.robotBackIn) + m, s.robotHalfWidthIn + m);
        int x0 = Math.max(0, cellOf(x - reach)), x1 = Math.min(n - 1, cellOf(x + reach)), y0 = Math.max(0, cellOf(y - reach)), y1 = Math.min(n - 1, cellOf(y + reach));
        for (int iy = y0; iy <= y1; iy++) {
            for (int ix = x0; ix <= x1; ix++) {
                double dx = center(ix) - x, dy = center(iy) - y, fwd = c * dx + sn * dy, left = -sn * dx + c * dy;
                if (fwd < -s.robotBackIn - m || fwd > s.robotFrontIn + m || Math.abs(left) > s.robotHalfWidthIn + m) continue;
                int i = iy * n + ix;
                evidence[i] = (float) s.evidenceMin;
                balls[i] = 0f;
                ballsW[i] = 1f;
                hits[i] = 0;
                viewSpread[i] = 0f;
                firstSec[i] = 0f;
                lastHitSec[i] = 0f;
                lastSeenSec[i] = (float) tSec;
            }
        }
    }

    // ---- one picture ----

    /** Adds one picture of this map's kind. False when it was not used (taken in a fast turn, or from the same viewpoint as the last one used). */
    public boolean addFrame(FloorFrame f) {
        framesSeen++;
        if (Math.abs(Math.toDegrees(f.wRadS)) > s.maxTurnDegPerS) {
            skippedFastTurn++;
            return false;
        }
        if (haveLast && f.tSec - lastT < s.newViewWaitSec && f.tSec >= lastT && Math.hypot(f.x - lastX, f.y - lastY) < s.newViewMoveIn
                && Math.abs(Math.toDegrees(PoseHistory.wrap(f.hRad - lastH))) < s.newViewTurnDeg) {
            skippedSameView++;
            return false;
        }
        haveLast = true;
        lastX = f.x;
        lastY = f.y;
        lastH = f.hRad;
        lastT = f.tSec;
        framesUsed++;
        stamp++;

        PollenCameraModel.Mount mount = model.mount();
        double cs = Math.cos(f.hRad), sn = Math.sin(f.hRad);
        double lensX = f.x + cs * mount.fwdIn - sn * mount.leftIn, lensY = f.y + sn * mount.fwdIn + cs * mount.leftIn;
        double hRel = mount.heightIn - ballDiameterIn / 2.0;
        double speed = Math.hypot(f.vxInS, f.vyInS), timeIn = speed * s.sigmaTimeSec;
        double sigP = Math.toRadians(s.sigmaPitchDeg), sigB = Math.hypot(Math.toRadians(s.sigmaBearingDeg), Math.abs(f.wRadS) * s.sigmaTimeSec);
        double tanH = Math.tan(Math.toRadians(s.hFovDeg / 2.0)), tanV = Math.tan(Math.toRadians(s.vFovDeg / 2.0));
        double oneBallNorm = Math.PI / (4.0 * tanH * tanV) * s.sizeFill;
        double cellArea = s.cellIn * s.cellIn, gate2 = s.gateSigma * s.gateSigma;

        // every blob: its floor point, how well it is placed, and its evidence into the cells it may be in
        for (int b = 0; b < f.blobs(); b++) {
            PollenCameraModel.Floor fl = model.floor(f.tx[b], f.ty[b]);
            if (!fl.valid) {
                blobsHorizon++;
                continue;
            }
            double rho = Math.hypot(fl.fwdIn - mount.fwdIn, fl.leftIn - mount.leftIn);
            if (rho > s.maxRangeIn) {
                blobsFar++;
                continue;
            }
            double px = f.x + cs * fl.fwdIn - sn * fl.leftIn, py = f.y + sn * fl.fwdIn + cs * fl.leftIn;
            double lim = s.fieldHalfIn + s.wallSlackIn - ballDiameterIn / 2.0;
            if (Math.abs(px) > lim || Math.abs(py) > lim) {
                blobsOutside++;
                continue;
            }
            double d2 = rho * rho + hRel * hRel;
            boolean place = true;
            int count = 1;
            if (f.area[b] > 0.0) {
                double ratio = f.area[b] / (oneBallNorm * (ballDiameterIn * ballDiameterIn / 4.0) / d2);
                if (ratio < s.sizeMinRatio) {
                    blobsSmall++;
                    continue;
                }
                if (ratio > s.sizeMaxRatio) {
                    blobsBig++;
                    place = false;   // something big and near: not an element there, but the floor behind it is hidden
                }
                count = (int) Math.max(1, Math.min(s.maxBallsPerBlob, Math.round(ratio)));
            }
            if (place && (Math.abs(f.tx[b]) > s.hFovDeg / 2.0 - s.edgeMarginDeg || Math.abs(f.ty[b]) > s.vFovDeg / 2.0 - s.edgeMarginDeg)) {
                blobsEdge++;
                place = false;
            }
            if (place) blobsPlaced++;

            double sigR = Math.sqrt(s.sigmaBaseIn * s.sigmaBaseIn + sq(d2 / hRel * sigP) + timeIn * timeIn);
            double sigC = Math.sqrt(s.sigmaBaseIn * s.sigmaBaseIn + sq(rho * sigB) + timeIn * timeIn);
            double ux = px - lensX, uy = py - lensY, ul = Math.hypot(ux, uy);
            if (ul < 1e-6) continue;
            ux /= ul;
            uy /= ul;
            double weight = s.hit * Math.min(1.0, cellArea / (2.0 * Math.PI * sigR * sigC)) * Math.min(1.0, s.refSigmaIn / sigR);
            double reach = s.gateSigma * Math.max(sigR, sigC);
            int x0 = Math.max(0, cellOf(px - reach)), x1 = Math.min(n - 1, cellOf(px + reach)), y0 = Math.max(0, cellOf(py - reach)), y1 = Math.min(n - 1, cellOf(py + reach));
            for (int iy = y0; iy <= y1; iy++) {
                for (int ix = x0; ix <= x1; ix++) {
                    double dx = center(ix) - px, dy = center(iy) - py;
                    double along = dx * ux + dy * uy, across = -dx * uy + dy * ux;
                    double m2 = sq(along / sigR) + sq(across / sigC);
                    if (m2 > gate2) continue;
                    int i = iy * n + ix;
                    if (gateStamp[i] != stamp) {
                        gateStamp[i] = stamp;
                        addNow[i] = 0f;
                        strongNow[i] = false;
                    }
                    if (place) {
                        double e = Math.exp(-0.5 * m2);
                        addNow[i] += (float) (weight * e);
                        if (e >= 0.3 && sigR <= s.strongSigmaIn) strongNow[i] = true;
                    }
                }
            }
            if (place) {
                int cx = cellOf(px), cy = cellOf(py);
                if (cx >= 0 && cx < n && cy >= 0 && cy < n) {
                    int i = cy * n + cx;
                    if (ballsStamp[i] != stamp) {
                        ballsStamp[i] = stamp;
                        ballsNow[i] = 0f;
                    }
                    ballsNow[i] += count;
                }
            }
        }

        // every cell in the picture: the sightings' evidence, or a clear view of empty floor; and its element count
        boolean missesAllowed = f.blobs() < s.missMaxBlobs;
        double tanHm = Math.tan(Math.toRadians(s.hFovDeg / 2.0 - s.missMarginDeg)), tanVm = Math.tan(Math.toRadians(s.vFovDeg / 2.0 - s.missMarginDeg));
        double tanHe = Math.tan(Math.toRadians(s.hFovDeg / 2.0 - s.edgeMarginDeg)), tanVe = Math.tan(Math.toRadians(s.vFovDeg / 2.0 - s.edgeMarginDeg));
        int x0 = Math.max(0, cellOf(lensX - s.maxRangeIn)), x1 = Math.min(n - 1, cellOf(lensX + s.maxRangeIn));
        int y0 = Math.max(0, cellOf(lensY - s.maxRangeIn)), y1 = Math.min(n - 1, cellOf(lensY + s.maxRangeIn));
        float t = (float) f.tSec;
        for (int iy = y0; iy <= y1; iy++) {
            for (int ix = x0; ix <= x1; ix++) {
                double dx = center(ix) - f.x, dy = center(iy) - f.y, fwd = cs * dx + sn * dy, left = -sn * dx + cs * dy;
                if (!model.pictureTan(fwd, left, tan)) continue;
                double ax = Math.abs(tan[0]), ay = Math.abs(tan[1]);
                if (ax > tanHe || ay > tanVe) continue;
                double rho2 = sq(fwd - mount.fwdIn) + sq(left - mount.leftIn);
                if (rho2 > s.maxRangeIn * s.maxRangeIn) continue;
                int i = iy * n + ix;
                // the count: how many elements this picture puts in the cell, averaged over the pictures that could see it
                double cellSigR = (rho2 + hRel * hRel) / hRel * sigP;
                float w = (float) Math.min(1.0, sq(s.refSigmaIn / Math.max(cellSigR, 1e-6)));
                float seenBalls = ballsStamp[i] == stamp ? ballsNow[i] : 0f;
                if (seenBalls > 0f && evidence[i] <= 0f) ballsW[i] = 0f;   // something where the floor was empty: the count starts again, the old pictures of empty floor do not hold it down
                ballsW[i] = (float) Math.min(ballsW[i] + w, s.countMemory);
                balls[i] += (seenBalls - balls[i]) * w / ballsW[i];

                if (gateStamp[i] == stamp) {
                    if (addNow[i] > 0f) {
                        evidence[i] = (float) Math.min(s.evidenceMax, evidence[i] + addNow[i]);
                        lastSeenSec[i] = t;
                    }
                    if (strongNow[i]) {
                        if (hits[i] == 0) {
                            view0X[i] = (float) lensX;
                            view0Y[i] = (float) lensY;
                            firstSec[i] = t;
                            viewSpread[i] = 0f;
                        } else {
                            viewSpread[i] = (float) Math.max(viewSpread[i], Math.hypot(lensX - view0X[i], lensY - view0Y[i]));
                        }
                        hits[i]++;
                        lastHitSec[i] = t;
                    }
                } else if (missesAllowed && ax <= tanHm && ay <= tanVm && rho2 < s.missZeroIn * s.missZeroIn
                        && !(Math.abs(center(ix)) <= s.hiveHalfXIn && Math.abs(center(iy)) <= s.hiveHalfYIn)) {
                    double q = Math.min(1.0, (s.missZeroIn - Math.sqrt(rho2)) / Math.max(1e-6, s.missZeroIn - s.missFullIn));
                    evidence[i] = (float) Math.max(s.evidenceMin, evidence[i] - s.miss * q);
                    lastSeenSec[i] = t;
                }
            }
        }
        return true;
    }

    // ---- the clusters ----

    /** Every patch of neighbouring cells with evidence: the confirmed ones first, then by how many elements they hold, then by evidence. */
    public List<Cluster> clusters() {
        List<Cluster> out = new ArrayList<>();
        boolean[] done = new boolean[n * n];
        int[] stack = new int[n * n];
        for (int start = 0; start < n * n; start++) {
            if (done[start] || evidence[start] < s.cellEvidence) continue;
            int top = 0;
            stack[top++] = start;
            done[start] = true;
            Cluster c = new Cluster();
            double sw = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
            c.firstSec = Double.MAX_VALUE;
            c.lastSeenSec = -1;
            while (top > 0) {
                int i = stack[--top], ix = i % n, iy = i / n;
                double w = evidence[i], x = center(ix), y = center(iy);
                sw += w;
                sx += w * x;
                sy += w * y;
                sxx += w * x * x;
                syy += w * y * y;
                sxy += w * x * y;
                c.cells++;
                c.evidence += w;
                c.balls += balls[i];
                c.frames = Math.max(c.frames, hits[i]);
                c.viewSpreadIn = Math.max(c.viewSpreadIn, viewSpread[i]);
                if (hits[i] > 0) {
                    c.firstSec = Math.min(c.firstSec, firstSec[i]);
                    c.lastHitSec = Math.max(c.lastHitSec, lastHitSec[i]);
                }
                c.lastSeenSec = Math.max(c.lastSeenSec, lastSeenSec[i]);
                for (int ny = Math.max(0, iy - 1); ny <= Math.min(n - 1, iy + 1); ny++) {
                    for (int nx = Math.max(0, ix - 1); nx <= Math.min(n - 1, ix + 1); nx++) {
                        int j = ny * n + nx;
                        if (!done[j] && evidence[j] >= s.cellEvidence) {
                            done[j] = true;
                            stack[top++] = j;
                        }
                    }
                }
            }
            if (c.firstSec == Double.MAX_VALUE) c.firstSec = 0.0;
            c.x = sx / sw;
            c.y = sy / sw;
            double vxx = Math.max(0.0, sxx / sw - c.x * c.x), vyy = Math.max(0.0, syy / sw - c.y * c.y), vxy = sxy / sw - c.x * c.y;
            double mean = (vxx + vyy) / 2.0, diff = Math.hypot((vxx - vyy) / 2.0, vxy);
            c.lengthIn = Math.sqrt(12.0 * (mean + diff) + s.cellIn * s.cellIn);
            c.widthIn = Math.sqrt(12.0 * Math.max(0.0, mean - diff) + s.cellIn * s.cellIn);
            double axis = Math.toDegrees(0.5 * Math.atan2(2.0 * vxy, vxx - vyy));
            c.axisDeg = axis > 90.0 ? axis - 180.0 : axis <= -90.0 ? axis + 180.0 : axis;
            c.confirmed = c.evidence >= s.clusterEvidence && c.frames >= s.clusterMinFrames;
            out.add(c);
        }
        Collections.sort(out, (a, b) -> a.confirmed != b.confirmed ? (a.confirmed ? -1 : 1)
                : Math.abs(a.balls - b.balls) > 0.05 ? Double.compare(b.balls, a.balls) : Double.compare(b.evidence, a.evidence));
        return out;
    }

    /** The pictures and blobs of this map so far, in words. */
    public String statsText() {
        return String.format(Locale.US, "pictures %d, used %d (not used: %d in a fast turn, %d from the same viewpoint); blobs placed %d, at the picture's edge %d, too small %d, too big %d, off the field %d, "
                        + "too far %d, above the horizon %d; floor seen %.0f %%", framesSeen, framesUsed, skippedFastTurn, skippedSameView, blobsPlaced, blobsEdge, blobsSmall, blobsBig, blobsOutside, blobsFar,
                blobsHorizon, 100.0 * seenShare());
    }

    private static double sq(double v) {
        return v * v;
    }
}
