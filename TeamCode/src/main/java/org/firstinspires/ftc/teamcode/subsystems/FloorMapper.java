package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.drive.ChassisProfile;
import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;
import org.firstinspires.ftc.teamcode.util.RunLog;
import org.firstinspires.ftc.teamcode.vision.FloorFrame;
import org.firstinspires.ftc.teamcode.vision.FloorMap;
import org.firstinspires.ftc.teamcode.vision.FloorMaps;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;

import java.util.Locale;

/**
 * THE FLOOR MAPPER (2026-12-06, a PROTOTYPE that only LOGS: nothing it finds changes what the robot does; specs/vision.md section 7). While an auto drives, it reads the pollen camera every loop, places
 * every blob on the field with the pose the robot had when the picture was TAKEN, and keeps a map of where pollen (and red and blue nectar) lie on the tiles. The pictures and the map go to the run log:
 * one MAPF line per picture, a report every few seconds, when the auto's actions finish and when the opmode ends. tools/vision/FloorMapFromLog.java builds the map again from the MAPF lines on a PC, with
 * other settings if wanted, and draws it, to hold against a photo of the field after the auto.
 *
 * NOTHING HERE MAY SLOW OR STOP AN AUTO:
 *  - Everything that talks to the camera over its network link (starting it, switching its pipeline, stopping it: each an HTTP request that the SDK waits on, for up to 15 s when the camera hangs) runs on
 *    this class's own thread. The auto's loop only reads the result the SDK last received, which waits for nothing.
 *  - An error inside the mapper switches the mapper off for the rest of the run and is logged; the auto goes on.
 *  - With {@link #ENABLED} false, with the camera switched off (PollenCamera.LIMELIGHT_PRESENT) or not configured, there is no mapper and nothing talks to the camera.
 *
 * THE PIPELINES. The camera runs one pipeline at a time: 0 finds the yellow pollen, 1 the red nectar, 2 the blue nectar. By default ({@link #NECTAR} off, the user, 2026-12-06) only the pollen is mapped
 * and the pipeline is never switched. With {@link #NECTAR} on, the mapper stays on the pollen for POLLEN_DWELL_MS, takes
 * NECTAR_FRAMES pictures of one nectar color, goes back to the pollen, and takes the other color the next time. Every result says which pipeline made it, so a picture is never put in the wrong map. A
 * switch costs the pollen about 0.2 s of pictures each time (the switch itself took 0.05 to 0.09 s in the calibration runs of 2026-12-06, with the robot standing).
 */
@Config
public final class FloorMapper {

    /** The master switch: false = the autos run without the floor map and never touch the camera. */
    public static boolean ENABLED = true;
    /**
     * False (the user, 2026-12-06: only the pollen matters for now) = the pollen only: the camera stays on the pollen pipeline and every picture goes into the pollen map. True = also map the red and blue
     * nectar (the camera then leaves the pollen pipeline for a moment, about three times in two seconds).
     */
    public static boolean NECTAR = false;
    /** How long the camera stays on the pollen between two looks at a nectar color, how many pictures a nectar look takes, and when a look is given up. */
    public static int POLLEN_DWELL_MS = 400, NECTAR_FRAMES = 2, NECTAR_TIMEOUT_MS = 300;
    /**
     * Added to the age the camera and the SDK report for a picture. 0: for a picture read the first time it reaches the hub the reported age is right within about 1 ms (the turning tests of 2026-12-06
     * 01:11 and 01:24, one pollen in view: best extra delay -1 to +2 ms). Pictures the hub hands out a second time are older than they report; PollenCamera.latestIfNew drops them.
     */
    public static double EXTRA_DELAY_MS = 0.0;
    /** A report of the map goes to the log this often (0 = only when the actions finish and at the end), with at most this many clusters of each kind. */
    public static double REPORT_EVERY_SEC = 5.0;
    public static int REPORT_MAX_PER_KIND = 20;
    /** One MAPF line per picture in the log (at most one per loop: up to about 50 a second, which about doubles an auto's log). They are what the PC tool builds the map from: leave on. */
    public static boolean LOG_FRAMES = true;

    private final PollenCamera camera;
    private final FloorMaps maps;
    private final PoseHistory history = new PoseHistory(64);
    private final double[] at = new double[6];
    private final Worker worker = new Worker();
    private final Thread workerThread;

    private boolean begun = false, failed = false, finished = false;
    private long startNs;
    private int seq = 0;
    private final int[] framesOfKind;
    private int framesOther = 0;
    // the pipeline cycle (opmode thread)
    private int wantedPipeline, wantedFrames = 0, switches = 0;
    private long stageStartNs;
    private boolean nextIsRed = true;
    private double lastReportSec = 0.0;

    private FloorMapper(PollenCamera camera, ChassisProfile profile) {
        this.camera = camera;
        FloorMap.Settings s = new FloorMap.Settings();
        s.fieldHalfIn = FieldGeometry.HALF_IN;
        s.hFovDeg = PollenCamera.HFOV_DEG;
        s.vFovDeg = PollenCamera.VFOV_DEG;
        s.robotBackIn = profile.originFromBackIn;
        s.robotFrontIn = profile.originFromFrontIn();
        s.robotHalfWidthIn = profile.originFromSideIn();
        int[] pipelines = NECTAR ? new int[]{PollenCamera.PIPELINE_INDEX, PollenCamera.PIPELINE_RED_NECTAR, PollenCamera.PIPELINE_BLUE_NECTAR} : new int[]{PollenCamera.PIPELINE_INDEX};
        double[] diameters = NECTAR ? new double[]{PollenCamera.POLLEN_DIAMETER_IN, PollenCamera.NECTAR_DIAMETER_IN, PollenCamera.NECTAR_DIAMETER_IN} : new double[]{PollenCamera.POLLEN_DIAMETER_IN};
        maps = new FloorMaps(PollenCamera.mount(), s, pipelines, diameters);
        framesOfKind = new int[pipelines.length];
        wantedPipeline = PollenCamera.PIPELINE_INDEX;
        workerThread = new Thread(worker, "FloorMapper camera");
        workerThread.setDaemon(true);
        workerThread.start();   // starts the camera on the pollen pipeline, off the opmode's thread
    }

    /** The mapper, with the camera starting, or null when it is switched off or there is no camera (a log line says which). Call in INIT. */
    public static FloorMapper tryCreate(HardwareMap hardwareMap, ChassisProfile profile) {
        if (!ENABLED) {
            RunLog.event("FLOOR MAP SWITCHED OFF (FloorMapper.ENABLED is false): the auto runs without it and nothing talks to the camera");
            return null;
        }
        try {
            PollenCamera camera = PollenCamera.tryCreate(hardwareMap);
            return camera == null ? null : new FloorMapper(camera, profile);
        } catch (RuntimeException e) {
            RunLog.event("FLOOR MAP could not be set up (the auto runs without it): " + e);
            return null;
        }
    }

    /** One line for the INIT screen: is the camera sending pictures. Waits for nothing. */
    public String initText() {
        try {
            PollenCamera.Frame f = camera.latest();
            return !f.received ? "camera NOT answering (yet)" : f.stalenessMs > 500.0 ? "camera STOPPED answering" : "camera answering, pipeline " + f.pipelineIndex + (NECTAR ? ", pollen and nectar" : ", pollen only");
        } catch (RuntimeException e) {
            return "camera error";
        }
    }

    /** Start was pressed: the map's clock starts, and pictures taken before now are not used. */
    public void begin() {
        if (begun || finished) return;
        begun = true;
        startNs = System.nanoTime();
        stageStartNs = startNs;
        camera.latestIfNew();   // the picture already waiting was taken before the start and its age is not known: not used
        RunLog.event("FLOOR MAP on (log only: nothing it finds changes the auto). " + (NECTAR ? "Pollen, red nectar and blue nectar: the camera leaves the pollen for " + NECTAR_FRAMES + " pictures every "
                + POLLEN_DWELL_MS + " ms." : "Pollen only."));
        RunLog.event(maps.setupLine());
    }

    /** Call once per loop with the pose the loop read. Reads the camera's newest result, if it is a new one, into the map and the log. Never throws, never waits. */
    public void update(Pose2d pose) {
        if (!begun || failed || finished) return;
        long t0 = LoopProfiler.start();
        try {
            step(pose.position.x, pose.position.y, pose.heading.toDouble());
        } catch (RuntimeException e) {
            failed = true;
            RunLog.event("FLOOR MAP stopped by an error (the auto goes on without it): " + e);
        }
        LoopProfiler.stop("floor_map", t0);
    }

    private void step(double x, double y, double headingRad) {
        long now = System.nanoTime();
        double tSec = (now - startNs) / 1e9;
        history.add(now, x, y, headingRad);

        PollenCamera.Frame fr = camera.latestIfNew();
        if (fr != null && fr.received) {
            int kind = maps.kindOf(fr.pipelineIndex);
            if (fr.pipelineIndex == wantedPipeline) wantedFrames++;
            if (kind < 0) {
                framesOther++;
            } else {
                framesOfKind[kind]++;
                long takenNs = now - (long) ((fr.ageMs() + EXTRA_DELAY_MS) * 1e6);
                history.at(takenNs, at);
                FloorFrame f = new FloorFrame();
                f.seq = ++seq;
                f.pipeline = fr.pipelineIndex;
                f.tSec = tSec;
                f.ageMs = fr.ageMs() + EXTRA_DELAY_MS;
                f.x = at[0];
                f.y = at[1];
                f.hRad = at[2];
                f.vxInS = at[3];
                f.vyInS = at[4];
                f.wRadS = at[5];
                f.readX = x;
                f.readY = y;
                f.readHRad = headingRad;
                int n = fr.blobs.length;
                f.tx = new double[n];
                f.ty = new double[n];
                f.area = new double[n];
                f.wPx = new double[n];
                f.hPx = new double[n];
                for (int i = 0; i < n; i++) {
                    PollenCamera.Blob b = fr.blobs[i];
                    f.tx[i] = b.txDeg;
                    f.ty[i] = b.tyDeg;
                    f.area[i] = b.area;
                    f.wPx[i] = b.widthPx;
                    f.hPx[i] = b.heightPx;
                }
                String line = f.toLogLine();
                if (LOG_FRAMES) RunLog.event(line);
                FloorFrame logged = FloorFrame.parse(line);   // the map is built from the numbers as the log has them, so the PC tool gets the same map from the log
                maps.onFrame(logged != null ? logged : f);
            }
        }

        // the pipeline cycle: the pollen, a few pictures of one nectar color, the pollen, the other color
        if (maps.pipelines.length > 1) {
            double stageMs = (now - stageStartNs) / 1e6;
            if (wantedPipeline == PollenCamera.PIPELINE_INDEX) {
                if (stageMs >= POLLEN_DWELL_MS) {
                    want(nextIsRed ? PollenCamera.PIPELINE_RED_NECTAR : PollenCamera.PIPELINE_BLUE_NECTAR, now);
                    nextIsRed = !nextIsRed;
                }
            } else if (wantedFrames >= NECTAR_FRAMES || stageMs >= NECTAR_TIMEOUT_MS) {
                want(PollenCamera.PIPELINE_INDEX, now);
            }
        }

        if (REPORT_EVERY_SEC > 0.0 && tSec - lastReportSec >= REPORT_EVERY_SEC) report("periodic");
    }

    private void want(int pipeline, long now) {
        wantedPipeline = pipeline;
        wantedFrames = 0;
        stageStartNs = now;
        switches++;
        worker.request(pipeline);
    }

    /** Writes the map as it is now to the log: one line in words per kind, then one MAPC line per cluster. {@code label} says when (no commas). */
    public void report(String label) {
        if (!begun || failed) return;
        try {
            double tSec = (System.nanoTime() - startNs) / 1e9;
            lastReportSec = tSec;
            for (String line : maps.report(label, tSec, REPORT_MAX_PER_KIND)) RunLog.event(line);
        } catch (RuntimeException e) {
            failed = true;
            RunLog.event("FLOOR MAP report failed (the mapper is off for the rest of the run): " + e);
        }
    }

    /** The end of the opmode: the final map goes to the log and the camera is stopped. Safe to call twice, and when the mapper never began. Call before the run log closes. */
    public void finish() {
        if (finished) return;
        if (begun) {
            report("final");
            StringBuilder kinds = new StringBuilder();
            for (int k = 0; k < framesOfKind.length; k++) kinds.append(k == 0 ? "" : ", ").append(FloorMaps.kindName(k)).append(' ').append(framesOfKind[k]);
            RunLog.event(String.format(Locale.US, "FLOOR MAP done: %d pictures into the maps (%s), %d from other pipelines; %d pipeline switches asked for, %d sent, %d failed%s", seq, kinds, framesOther,
                    switches, worker.sent, worker.failed, failed ? "; STOPPED EARLY by an error" : ""));
        }
        finished = true;
        worker.quit();
        try {
            workerThread.join(300);   // the camera's polling is stopped on the worker; a camera that hangs is left to its own time-out
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Everything that waits on the camera: its start, the pipeline switches, its stop. */
    private final class Worker implements Runnable {
        private final Object lock = new Object();
        private volatile int wanted = -1;
        private volatile boolean quit = false;
        volatile int sent = 0, failed = 0;

        void request(int pipeline) {
            wanted = pipeline;
            synchronized (lock) {
                lock.notifyAll();
            }
        }

        void quit() {
            quit = true;
            synchronized (lock) {
                lock.notifyAll();
            }
        }

        @Override
        public void run() {
            int applied = PollenCamera.PIPELINE_INDEX;
            try {
                camera.start();
                while (!quit) {
                    int w = wanted;
                    if (w >= 0 && w != applied) {
                        boolean ok = camera.setPipeline(w);
                        applied = w;
                        sent++;
                        if (!ok) failed++;
                    } else {
                        synchronized (lock) {
                            if (!quit && wanted == w) lock.wait(100);
                        }
                    }
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } catch (RuntimeException e) {
                RunLog.event("FLOOR MAP camera thread stopped by an error: " + e);
            } finally {
                if (applied != PollenCamera.PIPELINE_INDEX) camera.setPipeline(PollenCamera.PIPELINE_INDEX);   // leave the camera on the pollen, as the other opmodes expect
                camera.stop();
            }
        }
    }
}
