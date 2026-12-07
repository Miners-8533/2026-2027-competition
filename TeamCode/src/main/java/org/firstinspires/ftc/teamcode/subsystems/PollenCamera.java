package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.RunLog;
import org.firstinspires.ftc.teamcode.vision.PollenCameraModel;

import java.util.List;
import java.util.Locale;

/**
 * THE POLLEN CAMERA (2026-12-03, a PROTOTYPE; nothing a match opmode does depends on it: since 2026-12-06 the autos' floor mapper reads it and only logs, FloorMapper; specs/vision.md): a Limelight 3A on top of the robot, looking forward and a little down, running a color pipeline that finds
 * yellow pollen on the tiles. This class is the only code that talks to the Limelight; it hands out plain frames, and the geometry is in vision/PollenCameraModel.
 *
 * SWITCHED ON since 2026-12-06 ({@link #LIMELIGHT_PRESENT} true: the camera is on the robot since 2026-12-03 and in the hub configuration). With the switch off nothing talks to the device, whether it is configured or not, and tryCreate returns null,
 * exactly as with the CS5 switch (CS2 had one too, from 2026-11-20 until it went back into the track on 2026-12-05). The mount values below were placeholders until the Pollen Camera Calibration opmode ran (2026-12-06); they are its fit since.
 *
 * From Limelight's documentation (read 2026-12-03): the 3A is a 640x480, 90 frames a second, ROLLING SHUTTER color sensor with a 54.5 x 42 deg picture and no lights of its own; it plugs into the Control
 * Hub's USB 3.0 port and is configured as an "Ethernet Device" (named "limelight"); a color pipeline reports each blob's angles from the picture's center, positive to the right and up, as view-plane angles;
 * the plain tx / ty are measured from the CROSSHAIR, which the web interface can move, so this class uses the "no crosshair" angles; a blob's corners (so its pixel size) are sent only when "Send Raw
 * Corners" is on in the pipeline's Output tab; a result carries its capture and targeting latency, and the SDK adds the parse latency and how long ago the result reached the hub (staleness).
 */
@Config
public final class PollenCamera {

    /** The master switch: false = the robot runs as if there were no camera. ON since 2026-12-06 (the camera is on the robot and in the hub configuration; the mount numbers are the calibration's fit since 2026-12-06). */
    public static boolean LIMELIGHT_PRESENT = true;
    /** The name in the hub configuration (the Limelight shows up as an "Ethernet Device" on a scan; rename it to this). */
    public static final String DEVICE_NAME = "limelight";
    /** The Limelight pipeline (0 to 9) that finds yellow pollen, and how often the hub asks the camera for its result. */
    public static int PIPELINE_INDEX = 0, POLL_HZ = 100;
    /** The other pipelines set up in the camera's web interface (2026-12-06): red nectar and blue nectar. Pipeline 0 is the yellow pollen. */
    public static int PIPELINE_RED_NECTAR = 1, PIPELINE_BLUE_NECTAR = 2;
    /** A nectar is a 3.6 in ball (the AndyMark product page); it is seen at the height of its center. */
    public static double NECTAR_DIAMETER_IN = 3.6;
    /**
     * The sign of a single blob's ty: true = positive when the blob is ABOVE the picture's center (the theory page of the documentation), false = positive below it (its results specification).
     * The calibration's fit reports which one the camera really uses; set this to match.
     */
    public static boolean TY_UP_POSITIVE = true;

    // ---- the mount: FITTED, not measured (2026-12-06, the camera is on the robot; they were placeholders from 2026-12-03). The lens position and the three angles are the Pollen Camera Calibration opmode's fit; a tape on the lens would settle height and pitch. ----
    /** Where the lens is in the robot frame: ahead of the robot's origin, to its left, above the tiles (inches). */
    public static double LENS_FWD_IN = 2.15, LENS_LEFT_IN = 4.19, LENS_HEIGHT_IN = 11.51;   // 2026-12-06: FITTED (not measured) from the calibration run of 01:36 with three known pollen: (0, 48), the loading zone corner (23.9, 59.1) and the middle of the tile at (36, 36) (the last placed by eye); residual 0.52 deg rms; the calibration pollen alone gave 1.82 / 4.14 / 11.92 (0.9 in rms near, 4 in short at 60 in); height and pitch are 0.9 alike
    /** How the camera is turned: down, to the left, and rolled (its left side higher), degrees. */
    public static double PITCH_DOWN_DEG = 22.03, YAW_DEG = -3.21, ROLL_DEG = -1.84;   // 2026-12-06: fitted together with the lens position above (the calibration pollen alone: 22.62 / -2.80 / -1.95)
    /** The picture's full angles of view (the Limelight 3A's data sheet). */
    public static double HFOV_DEG = 54.5, VFOV_DEG = 42.0;
    /** A pollen is a 2.8 in ball (the AndyMark product page); it is seen at the height of its center. */
    public static double POLLEN_DIAMETER_IN = 2.8;

    /** One yellow blob of a frame. The angles are from the picture's center (no crosshair), tx positive to the right, ty positive UP (after TY_UP_POSITIVE). */
    public static final class Blob {
        public double txDeg, tyDeg;
        /** The same from the crosshair, as the camera sent them (for the log: they differ from the above only when someone has calibrated a crosshair). */
        public double txCrossDeg, tyCrossDeg;
        /** The blob's size as the camera gives it (its "ta"), and its width and height in pixels: NaN unless "Send Raw Corners" is on in the pipeline. */
        public double area, widthPx = Double.NaN, heightPx = Double.NaN;
    }

    /** What the camera last reported. Never null from {@link #latest()}. */
    public static final class Frame {
        /** False when the camera sent nothing yet, or a result with no target. */
        public boolean valid;
        /** True when the camera sent a result at all (with or without a target): a result without a target is a picture of floor with nothing on it. */
        public boolean received;
        /** When the result reached the hub (the hub's clock, ns). NOT a sign of a new picture: every poll gets a new value, also when it brought the last picture again (see isNew). */
        public long hubNanos;
        /** Milliseconds: exposure to the start of the camera's processing, the processing, the hub's parsing, and since the result arrived. Their sum is about the age of the picture. */
        public double captureMs, targetingMs, parseMs, stalenessMs;
        public int pipelineIndex = -1;
        public String pipelineType = "";
        public Blob[] blobs = new Blob[0];

        public double ageMs() {
            return captureMs + targetingMs + parseMs + stalenessMs;
        }
    }

    private final Limelight3A limelight;
    private boolean started = false;

    private PollenCamera(Limelight3A limelight) {
        this.limelight = limelight;
    }

    /** The camera, or null when it is switched off or not in the hub configuration (a log line says which). */
    public static PollenCamera tryCreate(HardwareMap hardwareMap) {
        if (!LIMELIGHT_PRESENT) {
            RunLog.event("LIMELIGHT SWITCHED OFF (PollenCamera.LIMELIGHT_PRESENT is false): no pollen camera, nothing talks to the device");
            return null;
        }
        Limelight3A ll = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
        if (ll == null) {
            RunLog.event("LIMELIGHT NOT CONFIGURED: the switch is on but there is no Limelight 3A named '" + DEVICE_NAME + "' in the hub configuration (scan with the camera plugged in; it shows as an Ethernet Device)");
            return null;
        }
        return new PollenCamera(ll);
    }

    /** Starts the hub's polling of the camera and selects the pollen pipeline. Nothing is read before this. */
    public void start() {
        try {
            limelight.setPollRateHz(POLL_HZ);
            limelight.pipelineSwitch(PIPELINE_INDEX);
            limelight.start();
            started = true;
            RunLog.event(String.format(Locale.US, "LIMELIGHT started: pipeline %d asked for, polled at %d Hz | %s", PIPELINE_INDEX, POLL_HZ, statusText()));
        } catch (RuntimeException e) {
            RunLog.event("LIMELIGHT start FAILED: " + e);
        }
    }

    /** Asks the camera to run another pipeline; the frames that follow say which one made them ({@link Frame#pipelineIndex}), the first ones may still be from the old one. False when the call failed. */
    public boolean setPipeline(int index) {
        try {
            return limelight.pipelineSwitch(index);
        } catch (RuntimeException e) {
            return false;
        }
    }

    public void stop() {
        try {
            if (started) limelight.stop();
        } catch (RuntimeException ignored) {
            // the opmode is ending
        }
        started = false;
    }

    public boolean isConnected() {
        try {
            return limelight.isConnected();
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** One line about the camera itself: its name, frames per second, temperature, the pipeline it is running. */
    public String statusText() {
        try {
            LLStatus s = limelight.getStatus();
            return String.format(Locale.US, "%s, %s, %.0f fps, %.0f C, cpu %.0f %%, pipeline %d (%s)", limelight.isConnected() ? "connected" : "NOT CONNECTED", s.getName(), s.getFps(), s.getTemp(), s.getCpu(),
                    s.getPipelineIndex(), s.getPipelineType());
        } catch (RuntimeException e) {
            return "no status (" + e + ")";
        }
    }

    /** Saves the picture the camera sees now under this name on the camera (the web interface can then run a pipeline on it). False when it could not. */
    public boolean snapshot(String name) {
        try {
            return limelight.captureSnapshot(name);
        } catch (RuntimeException e) {
            return false;
        }
    }

    // what the last picture shown to isNew looked like (see there)
    private double seenCaptureMs = Double.NaN, seenTargetingMs = Double.NaN, seenTx = Double.NaN, seenTy = Double.NaN;
    private int seenBlobs = -1;

    /**
     * True the first time a picture is shown to it, false when the frame is the picture it was shown last (or no result at all). Show it every frame that is read, in order.
     *
     * The time a result reached the hub does NOT tell a new picture: the SDK asks the camera 100 times a second and stamps every answer, and the camera takes about 53 pictures a second, so nearly half
     * the answers are the last picture again with a fresh stamp (the turning tests of 2026-12-06: 35 to 47 % of the results "new" by the stamp were repeats). A repeat reports the age of a fresh picture
     * but is 7 to 14 ms older, which put its blobs about twice as far off while the robot turned (0.9 to 1.0 deg against 0.44). So a picture is known by what it holds: the camera's own capture and
     * targeting times (they differ from picture to picture), the number of blobs and the first blob's angles. A picture that matches the last one in all of these is that picture again.
     */
    public boolean isNew(Frame f) {
        if (f == null || !f.received) return false;
        double tx = f.blobs.length > 0 ? f.blobs[0].txDeg : 0.0, ty = f.blobs.length > 0 ? f.blobs[0].tyDeg : 0.0;
        if (f.captureMs == seenCaptureMs && f.targetingMs == seenTargetingMs && f.blobs.length == seenBlobs && tx == seenTx && ty == seenTy) return false;
        seenCaptureMs = f.captureMs;
        seenTargetingMs = f.targetingMs;
        seenBlobs = f.blobs.length;
        seenTx = tx;
        seenTy = ty;
        return true;
    }

    /** As {@link #latest()}, but null when the camera's latest result is a picture already handed out (see {@link #isNew}), or there is none. For code that looks every loop (the floor map). */
    public Frame latestIfNew() {
        Frame f = latest();
        return isNew(f) ? f : null;
    }

    /** The camera's latest result. It does not wait: the SDK polls the camera on its own thread, and this reads what it last got. Never throws, never null. */
    public Frame latest() {
        try {
            LLResult r = limelight.getLatestResult();
            return r == null ? new Frame() : read(r);
        } catch (RuntimeException e) {
            return new Frame();   // a camera that stops answering must never stop the robot
        }
    }

    /** One result as a frame. Never throws. */
    private Frame read(LLResult r) {
        Frame f = new Frame();
        try {
            f.received = true;
            f.hubNanos = r.getControlHubTimeStampNanos();
            f.captureMs = r.getCaptureLatency();
            f.targetingMs = r.getTargetingLatency();
            f.parseMs = r.getParseLatency();
            f.stalenessMs = r.getStaleness();
            f.pipelineIndex = r.getPipelineIndex();
            f.pipelineType = String.valueOf(r.getPipelineType());
            if (!r.isValid()) return f;
            List<LLResultTypes.ColorResult> colors = r.getColorResults();
            double sign = TY_UP_POSITIVE ? 1.0 : -1.0;
            if (colors == null || colors.isEmpty()) {
                // a valid result without a color list (another pipeline type, or an older camera software): the result's own best target
                Blob b = new Blob();
                b.txDeg = r.getTxNC();
                b.tyDeg = sign * r.getTyNC();   // the same sign rule as the color results below (no effect while TY_UP_POSITIVE is true)
                b.txCrossDeg = r.getTx();
                b.tyCrossDeg = r.getTy();
                b.area = r.getTa();
                f.blobs = new Blob[]{b};
            } else {
                f.blobs = new Blob[colors.size()];
                for (int i = 0; i < f.blobs.length; i++) {
                    LLResultTypes.ColorResult c = colors.get(i);
                    Blob b = new Blob();
                    b.txDeg = c.getTargetXDegreesNoCrosshair();
                    b.tyDeg = sign * c.getTargetYDegreesNoCrosshair();
                    b.txCrossDeg = c.getTargetXDegrees();
                    b.tyCrossDeg = c.getTargetYDegrees();
                    b.area = c.getTargetArea();
                    List<List<Double>> corners = c.getTargetCorners();
                    if (corners != null && corners.size() >= 3) {
                        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE, minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
                        for (List<Double> p : corners) {
                            if (p == null || p.size() < 2) continue;
                            minX = Math.min(minX, p.get(0));
                            maxX = Math.max(maxX, p.get(0));
                            minY = Math.min(minY, p.get(1));
                            maxY = Math.max(maxY, p.get(1));
                        }
                        if (maxX >= minX) {
                            b.widthPx = maxX - minX;
                            b.heightPx = maxY - minY;
                        }
                    }
                    f.blobs[i] = b;
                }
            }
            f.valid = true;
        } catch (RuntimeException e) {
            f.valid = false;   // a camera that stops answering must never stop the robot
        }
        return f;
    }

    /** The mount as the values above have it. */
    public static PollenCameraModel.Mount mount() {
        return new PollenCameraModel.Mount(LENS_FWD_IN, LENS_LEFT_IN, LENS_HEIGHT_IN, PITCH_DOWN_DEG, YAW_DEG, ROLL_DEG);
    }

    /** The geometry for a pollen on the tiles with the mount above. */
    public static PollenCameraModel model() {
        return new PollenCameraModel(mount(), POLLEN_DIAMETER_IN / 2.0);
    }
}
