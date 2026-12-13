package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.Jostle;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.motion.Action;
import org.firstinspires.ftc.teamcode.motion.AimAtCell;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.motion.InstantAction;
import org.firstinspires.ftc.teamcode.motion.SequentialAction;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * The building blocks of the duo autos (every subclass of AutonDuoBase): the drive legs with their timeouts, the timed steps (an {@code AUTO TIMING} log line each), the launch (aim, then launch, always: never skipped for an empty count), the ramp helpers, the wait until a time, and the jostle's end condition. They are the same pieces as in {@code AutonSolo}, with their numbers from {@link DuoAutos}.
 */
final class DuoKit {

    final ElapsedTime autoClock = new ElapsedTime();
    final List<String> timings = new ArrayList<>();
    private final Telemetry telemetry;

    // The duo autos ask for the solo auto's faster legs (fastLegs; both duo autos, Daryl and Blaser's Gambit, call it); NaN keeps the old behavior (the drive's default speed) of an auto that does not.
    private double legPower = Double.NaN, crossPower = Double.NaN, passSettleSec = Double.NaN;

    DuoKit(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    /** Every ordinary leg at legMaxPower, the cross-field legs at crossMaxPower, and pass-through legs ending after passSettleSec within tolerance. */
    void fastLegs(double legMaxPower, double crossMaxPower, double passSettle) {
        legPower = legMaxPower;
        crossPower = crossMaxPower;
        passSettleSec = passSettle;
    }

    /** A drive to the target with the leg power (when set) and a hard cap whose speed scales with it. */
    private DriveToPose baseDrive(MecanumDrive drive, Pose2d target) {
        DriveToPose d = new DriveToPose(drive, target);
        double scale = 1.0;
        if (!Double.isNaN(legPower)) {
            d.withMaxOutput(legPower);
            scale = legPower / 0.6;
        }
        return d.withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * scale, DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC);
    }

    // ---- poses ----

    static Pose2d pose(double x, double y, double headingDeg) {
        return new Pose2d(x, y, Math.toRadians(headingDeg));
    }

    /** The blue-frame pose as this alliance sees it: red is the blue pose turned 180 deg about the field center. */
    static Pose2d forAlliance(Pose2d p, boolean blue) {
        return blue ? p : new Pose2d(-p.position.x, -p.position.y, p.heading.toDouble() + Math.PI);
    }

    /** The blue-frame cell as this alliance's own: blue rear is red audience and blue audience is red rear (the 180 deg turn). */
    static HiveTarget cellForAlliance(HiveTarget blueCell, boolean blue) {
        if (blue) return blueCell;
        return blueCell == HiveTarget.BLUE_REAR ? HiveTarget.RED_AUDIENCE : HiveTarget.RED_REAR;
    }

    /** A pose turned 90 deg counterclockwise about the field center: the audience-wall flower's poses become the Blue Wall flower's. */
    static Pose2d rotate90(Pose2d p) {
        return new Pose2d(-p.position.y, p.position.x, p.heading.toDouble() + Math.PI / 2.0);
    }

    // ---- steps ----

    Action note(String message) {
        return new InstantAction(() -> {
            telemetry.log().add(message);
            RunLog.event("AUTO " + message);
        });
    }

    /** Runs the action and logs how long it took, and when it ended, once it finishes (an "AUTO TIMING" line, one per step). */
    Action timed(String label, Action inner) {
        return new Action() {
            private boolean started = false;
            private double begin;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    begin = autoClock.seconds();
                }
                boolean more = inner.run(packet);
                if (!more) {
                    double now = autoClock.seconds();
                    RunLog.event(String.format(Locale.US, "AUTO TIMING %-30s %5.2f s   (%5.2f to %5.2f s into the auto)", label, now - begin, begin, now));
                    timings.add(String.format(Locale.US, "%s %.2f", label, now - begin));
                }
                return more;
            }
        };
    }

    /**
     * Waits until this many seconds into the auto (a partner's tip, with the flywheel running), and logs how long it waited. Does nothing if the time has passed. The AUTO WAIT line is the ONLY log line a wait
     * writes (no AUTO TIMING line); tools/logs/auto_piece_times.py and cycle_times.py read it since 2026-12-07.
     */
    Action waitUntil(String label, double sec) {
        return new Action() {
            private boolean started = false;
            private double begin;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    begin = autoClock.seconds();
                }
                if (autoClock.seconds() >= sec) {
                    RunLog.event(String.format(Locale.US, "AUTO WAIT %-26s until %.1f s: waited %.2f s (%s)", label, sec, autoClock.seconds() - begin,
                            begin >= sec ? "the time had already passed" : "on time"));
                    return false;
                }
                return true;
            }
        };
    }

    // ---- drive legs ----

    Action leg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, baseDrive(drive, target));
    }

    /** The Blue Wall flower's pre-position: near enough (the solo auto's wall tolerances), because it stalled 1.9 in short of 1 in. */
    Action wallPreLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(DuoAutos.WALL_PRE_POS_TOL_IN, DuoAutos.WALL_PRE_HEADING_TOL_DEG));
    }

    /** As wallPreLeg with its own settle (Daryl's flower pre-positions: 0, the ram follows; time review 2026-12-10). */
    Action wallPreLegSettle(String label, MecanumDrive drive, Pose2d target, double settleSec) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(DuoAutos.WALL_PRE_POS_TOL_IN, DuoAutos.WALL_PRE_HEADING_TOL_DEG).withSettle(settleSec));
    }

    /** As wallPreLegSettle with its own position tolerance (2026-12-12: the Blue Wall flower pre-position in Daryl and Supremo, DuoAutos.WALL_FLOWER_PRE_POS_TOL_IN). */
    Action wallPreLegSettle(String label, MecanumDrive drive, Pose2d target, double settleSec, double posTolIn) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(posTolIn, DuoAutos.WALL_PRE_HEADING_TOL_DEG).withSettle(settleSec));
    }

    /** As above at a given power limit: the Blaser's Gambit's 62 in leg from the east helper runs at B_LONG_LEG_POWER. */
    Action wallPreLeg(String label, MecanumDrive drive, Pose2d target, double maxPower) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(maxPower)
                .withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6, DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC)
                .withTolerance(DuoAutos.WALL_PRE_POS_TOL_IN, DuoAutos.WALL_PRE_HEADING_TOL_DEG));
    }

    /** The garden in one leg (Blaser's Gambit, and the Garden Side until 2026-12-07; the Daryl auto has the two-leg garden since 2026-11-07, slowLeg below): from where the robot is straight to the wall squaring pose, the last D_GARDEN_SLOW_ZONE_IN inches limited to D_GARDEN_SLOW_POWER (the pollen are in a line of 4). */
    Action gardenLeg(String label, MecanumDrive drive, Pose2d target) {
        DriveToPose d = baseDrive(drive, target).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG)
                .withSlowZone(DuoAutos.D_GARDEN_SLOW_ZONE_IN, DuoAutos.D_GARDEN_SLOW_POWER);
        if (!Double.isNaN(passSettleSec)) d.withSettle(passSettleSec);
        return timed("drive: " + label, d);
    }

    Action passLeg(String label, MecanumDrive drive, Pose2d target) {
        DriveToPose d = baseDrive(drive, target).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG);
        if (!Double.isNaN(passSettleSec)) d.withSettle(passSettleSec);
        return timed("drive: " + label, d);
    }

    /** A launch-spot leg: near is enough (the aim step turns onto the cell). */
    Action launchLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(DuoAutos.LAUNCH_POS_TOL_IN, DuoAutos.LAUNCH_HEADING_TOL_DEG));
    }

    /** A launch-spot leg at a given power limit (the Blaser's Gambit's two legs to the rear launch spot run at B_LONG_LEG_POWER: the spot only needs to be within the launch tolerances). */
    Action launchLeg(String label, MecanumDrive drive, Pose2d target, double maxPower) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(maxPower)
                .withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6, DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC)
                .withTolerance(DuoAutos.LAUNCH_POS_TOL_IN, DuoAutos.LAUNCH_HEADING_TOL_DEG));
    }

    Action crossLeg(String label, MecanumDrive drive, Pose2d target, boolean pass) {
        double maxPower = Double.isNaN(crossPower) ? DuoAutos.CROSS_FIELD_MAX_POWER : crossPower;
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(maxPower).withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6,
                DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC);
        d.withTolerance(pass ? DuoAutos.COARSE_POS_IN : DuoAutos.LAUNCH_POS_TOL_IN, pass ? DuoAutos.COARSE_HEADING_DEG : DuoAutos.LAUNCH_HEADING_TOL_DEG);
        if (pass && !Double.isNaN(passSettleSec)) d.withSettle(passSettleSec);
        return timed("drive: " + label, d);
    }

    Action slowLeg(String label, MecanumDrive drive, Pose2d target) {
        double maxPower = DuoAutos.GARDEN_PICKUP_MAX_POWER;
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(maxPower).withTolerance(DuoAutos.COARSE_POS_IN, DuoAutos.COARSE_HEADING_DEG)
                .withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.SLOW_IN_PER_S_PER_POWER * maxPower, DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC));
    }

    Action backOutLeg(String label, MecanumDrive drive, Pose2d target) {
        return backOutLeg(label, drive, target, DuoAutos.BACKOUT_TOL_IN);
    }

    Action backOutLeg(String label, MecanumDrive drive, Pose2d target, double tolIn) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(tolIn, DuoAutos.COARSE_HEADING_DEG));
    }

    /** A straight back-out that does not stop: done the moment it is within tolIn (no settle), so the next leg starts while moving (2026-12-10, Daryl, user). */
    Action backOutPassLeg(String label, MecanumDrive drive, Pose2d target, double tolIn) {
        return timed("drive: " + label, baseDrive(drive, target).withTolerance(tolIn, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0));
    }

    /** As crossPassLeg at a given power limit (Daryl's rear via point at full power). */
    Action crossPassLeg(String label, MecanumDrive drive, Pose2d target, double tolIn, double maxPower) {
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(maxPower).withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6,
                DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC);
        d.withTolerance(tolIn, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0);
        return timed("drive: " + label, d);
    }

    /** A cross-field pass-through point that does not stop: done the moment it is within tolIn (no settle) (2026-12-10, Daryl's east helper, user). */
    Action crossPassLeg(String label, MecanumDrive drive, Pose2d target, double tolIn) {
        double maxPower = Double.isNaN(crossPower) ? DuoAutos.CROSS_FIELD_MAX_POWER : crossPower;
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(maxPower).withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6,
                DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC);
        d.withTolerance(tolIn, DuoAutos.COARSE_HEADING_DEG).withSettle(0.0);
        return timed("drive: " + label, d);
    }

    /** The garden slide's pre-position (Solo's tolerances, AutonSolo.GARDEN_SLIDE_PRE_*): a pass-through leg (2026-12-10, Daryl at parity with Solo). */
    Action slidePreLeg(String label, MecanumDrive drive, Pose2d target) {
        DriveToPose d = baseDrive(drive, target).withTolerance(AutonSolo.GARDEN_SLIDE_PRE_TOL_IN, AutonSolo.GARDEN_SLIDE_PRE_HEADING_TOL_DEG);
        if (!Double.isNaN(passSettleSec)) d.withSettle(passSettleSec);
        return timed("drive: " + label, d);
    }

    /** The garden slide into the corner (Solo's power and time limit): ends by its time limit pressed in the corner, TIMED OUT is expected. */
    Action slideLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(AutonSolo.GARDEN_SLIDE_POWER).withTolerance(0.5, 5.0).withTimeout(AutonSolo.GARDEN_SLIDE_SEC));
    }

    /**
     * The garden slide that ends once the robot has stopped in the corner (Daryl, time review 2026-12-10: the robot sat still 0.09 to 0.36 s before the 1.3 s limit, and the pickup did not follow the
     * dwell): after minSec, ended when the pose moves slower than stillInPerSec for stillLoops loops in a row; else the slide's own time limit.
     */
    Action slideLegUntilStill(String label, MecanumDrive drive, Pose2d target, double minSec, double stillInPerSec, int stillLoops) {
        return slideLegUntilStill(label, drive, target, AutonSolo.GARDEN_SLIDE_POWER, AutonSolo.GARDEN_SLIDE_SEC, minSec, stillInPerSec, stillLoops);
    }

    /** As above with its own power and time limit (Supremo's seam ram and wall slide, 2026-12-10). */
    Action slideLegUntilStill(String label, MecanumDrive drive, Pose2d target, double power, double maxSec, double minSec, double stillInPerSec, int stillLoops) {
        Action inner = new DriveToPose(drive, target).withMaxOutput(power).withTolerance(0.5, 5.0).withTimeout(maxSec);
        return timed("drive: " + label, new Action() {
            private final ElapsedTime clock = new ElapsedTime();
            private boolean started = false;
            private double lastT, lastX, lastY;
            private int still = 0;

            @Override
            public boolean run(TelemetryPacket packet) {
                Pose2d p = drive.getPose();
                double t = clock.seconds();
                if (!started) {
                    started = true;
                    clock.reset();
                    t = 0.0;
                } else if (t > lastT) {
                    double v = Math.hypot(p.position.x - lastX, p.position.y - lastY) / (t - lastT);
                    still = v < stillInPerSec ? still + 1 : 0;
                    if (t >= minSec && still >= stillLoops) {
                        RunLog.event(String.format(Locale.US, "SLIDE (%s) ended still after %.2f s (%.1f in/s for %d loops; limit %.2f s)", label, t, v, still, maxSec));
                        return false;
                    }
                }
                lastT = t;
                lastX = p.position.x;
                lastY = p.position.y;
                return inner.run(packet);
            }
        });
    }

    /**
     * A slide that ends once the robot has come down to blueEndY (blue frame; red mirrored) or its own time limit (Supremo's reversed wall slide, 2026-12-12 after Q13: the target is 5 in into the wall,
     * so the position tolerance never closed and the slide ran its whole 2.2 s limit).
     */
    Action slideUntilY(String label, MecanumDrive drive, Pose2d target, boolean blue, double blueEndY, double power, double maxSec) {
        return slideUntilY(label, drive, target, blue, blueEndY, 0.0, power, maxSec, Double.NaN, 0.0, 0);
    }

    /**
     * As above, ending also within endTolIn of blueEndY (2026-12-12 after Q25: the robot stopped pressed at y 14.4 and the check y <= 14.0 never came true, 0.7 to 1.1 s standing still), or once
     * still (after stillMinSec, slower than stillInPerSec for stillLoops loops in a row; NaN = no still check).
     */
    Action slideUntilY(String label, MecanumDrive drive, Pose2d target, boolean blue, double blueEndY, double endTolIn, double power, double maxSec,
                       double stillMinSec, double stillInPerSec, int stillLoops) {
        return slideUntilY(label, drive, target, blue, blueEndY, endTolIn, () -> power, maxSec, stillMinSec, stillInPerSec, stillLoops);
    }

    /** As above with the power chosen when the slide starts (2026-12-12: Supremo's slide speeds up when late). */
    Action slideUntilY(String label, MecanumDrive drive, Pose2d target, boolean blue, double blueEndY, double endTolIn, java.util.function.DoubleSupplier powerAtStart,
                       double maxSec, double stillMinSec, double stillInPerSec, int stillLoops) {
        return timed("drive: " + label, new Action() {
            private final ElapsedTime clock = new ElapsedTime();
            private Action inner;
            private boolean started = false;
            private double lastT, lastX, lastY;
            private int still = 0;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    inner = new DriveToPose(drive, target).withMaxOutput(powerAtStart.getAsDouble()).withTolerance(0.5, 5.0).withTimeout(maxSec);
                    clock.reset();
                    lastT = Double.NaN;
                }
                Pose2d p = drive.getPose();
                double t = clock.seconds();
                double y = blue ? p.position.y : -p.position.y;
                if (y <= blueEndY + endTolIn) {
                    RunLog.event(String.format(Locale.US, "SLIDE (%s) ended at y %.1f (end %.1f, within %.1f) after %.2f s (limit %.2f s), x %.1f", label, y, blueEndY, endTolIn, t, maxSec, p.position.x));
                    return false;
                }
                if (!Double.isNaN(stillMinSec) && !Double.isNaN(lastT) && t > lastT) {
                    double v = Math.hypot(p.position.x - lastX, p.position.y - lastY) / (t - lastT);
                    still = v < stillInPerSec ? still + 1 : 0;
                    if (t >= stillMinSec && still >= stillLoops) {
                        RunLog.event(String.format(Locale.US, "SLIDE (%s) ended still at y %.1f (end %.1f) after %.2f s (%.1f in/s for %d loops; limit %.2f s), x %.1f", label, y, blueEndY, t, v, still, maxSec, p.position.x));
                        return false;
                    }
                }
                lastT = t;
                lastX = p.position.x;
                lastY = p.position.y;
                return inner.run(packet);
            }
        });
    }

    /** A flower ram with the turn capped (the angled approach, 2026-12-10): the wall can square the robot. maxTurn NaN: the plain ram. */
    Action flowerRamLeg(String label, MecanumDrive drive, Pose2d target, double maxTurn) {
        DriveToPose d = new DriveToPose(drive, target).withMaxOutput(DuoAutos.FLOWER_RAM_POWER).withTolerance(0.5, 5.0).withTimeout(DuoAutos.FLOWER_RAM_SEC);
        if (!Double.isNaN(maxTurn)) d.withMaxTurn(maxTurn);
        return timed("drive: " + label + (Double.isNaN(maxTurn) ? "" : String.format(java.util.Locale.US, " (turn capped %.2f)", maxTurn)), d);
    }

    /** Drives hard at a target beyond an obstacle for a fixed time (the flower ram). */
    Action ramLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(DuoAutos.FLOWER_RAM_POWER).withTolerance(0.5, 5.0).withTimeout(DuoAutos.FLOWER_RAM_SEC));
    }

    Action parkLeg(String label, MecanumDrive drive, Pose2d target) {
        return timed("drive: " + label, new DriveToPose(drive, target).withMaxOutput(DuoAutos.PARK_MAX_POWER)
                .withTolerance(DuoAutos.PARK_POS_TOL_IN, DuoAutos.PARK_HEADING_TOL_DEG).withTimeout(DuoAutos.PARK_TIMEOUT_SEC));
    }

    // ---- ramp ----

    /** Commands the ramp only if it is not already heading there (a repeated command restarts its travel timer), then waits until it has settled. */
    Action rampTo(Mechanisms mechanisms, boolean deployed) {
        return new Action() {
            private boolean started = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (mechanisms.ramp == null || !mechanisms.ramp.isConfigured()) return false;
                if (!started) {
                    started = true;
                    if (mechanisms.ramp.isDeployedTarget() != deployed) {
                        if (deployed) mechanisms.requestDeploy();
                        else mechanisms.requestStowNow();
                    }
                }
                return !mechanisms.ramp.isSettled();
            }
        };
    }

    /**
     * Runs {@code inner} (a drive to {@code target}) and sends the arm to the assumed load's launch-ready angle as LATE as possible (user, 2026-12-10): once the predicted time to the salvo's start, the
     * remaining distance over the speed (from the pose, smoothed) plus aimSec, is no more than moveSec + bufferSec. Decelerating makes the prediction early, never late. If it never fires, it fires as
     * the drive ends (the launch's own ready move is the last fallback).
     */
    Action readyWhenClose(Action inner, MecanumDrive drive, Mechanisms mechanisms, Pose2d target, double aimSec, double moveSec, double bufferSec) {
        return readyWhenClose(inner, drive, mechanisms, target, aimSec, moveSec, bufferSec, Double.NaN);
    }

    /** pollenReadyDeg a number: the arm to that angle for an all-pollen salvo (Mechanisms.requestPollenReadyNow) instead of the assumed mixed load's ready (2026-12-10, Daryl's garden and wall flower salvos, 110). */
    Action readyWhenClose(Action inner, MecanumDrive drive, Mechanisms mechanisms, Pose2d target, double aimSec, double moveSec, double bufferSec, double pollenReadyDeg) {
        return readyWhenClose(inner, drive, mechanisms, target, aimSec, moveSec, bufferSec, pollenReadyDeg, null, 0.0);
    }

    /**
     * gather not null (DuoAutos.D2_WALL_READY_WAITS, 2026-12-10; built, not run): when the ready move is due but a pollen the beam saw enter is not on the track yet (and the load is not full), it waits,
     * at most waitMaxSec; the action keeps running after the drive ends until the move has been sent, so the launch never starts before it.
     */
    Action readyWhenClose(Action inner, MecanumDrive drive, Mechanisms mechanisms, Pose2d target, double aimSec, double moveSec, double bufferSec, double pollenReadyDeg, BeamGather gather, double waitMaxSec) {
        return new Action() {
            private boolean fired = false, innerDone = false;
            private String dueWhy = null;
            private final ElapsedTime waited = new ElapsedTime();
            private double lastT = Double.NaN, lastX, lastY, speed = 0.0;
            private final ElapsedTime clock = new ElapsedTime();

            private void fire(String why) {
                if (gather != null && waitMaxSec > 0.0) {
                    if (dueWhy == null) {
                        dueWhy = why;
                        waited.reset();
                        if (gather.inTransit()) RunLog.event("READY MOVE WAITS: a pollen the beam saw enter is not on the track yet (" + gather.text() + "), at most " + waitMaxSec + " s; due: " + why);
                    }
                    if (gather.inTransit() && waited.seconds() < waitMaxSec) return;
                    if (waited.seconds() > 0.05) RunLog.event(String.format(Locale.US, "READY MOVE after waiting %.2f s: %s (%s)", waited.seconds(), gather.inTransit() ? "the wait limit" : "on the track now", gather.text()));
                    why = dueWhy;
                }
                fired = true;
                if (!Double.isNaN(pollenReadyDeg)) mechanisms.requestPollenReadyNow(pollenReadyDeg, why);
                else mechanisms.requestAssumedReadyNow(why);
            }

            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = !innerDone && inner.run(packet);
                if (!running) innerDone = true;
                if (fired) return running;
                if (dueWhy != null) {   // due, waiting for a pollen on its way in
                    fire(dueWhy);
                    return running || !fired;
                }
                Pose2d p = drive.getPose();
                double t = clock.seconds();
                if (!Double.isNaN(lastT) && t > lastT) {
                    double v = Math.hypot(p.position.x - lastX, p.position.y - lastY) / (t - lastT);
                    speed = 0.6 * speed + 0.4 * v;
                }
                lastT = t;
                lastX = p.position.x;
                lastY = p.position.y;
                double dist = Math.hypot(target.position.x - p.position.x, target.position.y - p.position.y);
                double eta = speed > 3.0 ? dist / speed + aimSec : Double.POSITIVE_INFINITY;
                if (eta <= moveSec + bufferSec) {
                    fire(String.format(Locale.US, "predicted %.2f s to the salvo (%.1f in to go at %.0f in/s, + aim %.2f) <= move %.2f + buffer %.2f", eta, dist, speed, aimSec, moveSec, bufferSec));
                } else if (!running) {
                    fire(String.format(Locale.US, "the drive ended (%.1f in from the spot) before the prediction fired", dist));
                }
                return running || (dueWhy != null && !fired);
            }
        };
    }

    /** Runs {@code inner} (a drive) and commands the ramp to stow once the robot has turned DuoAutos.STOW_TURN_DEG from flowerHeadingRad (once). */
    Action stowWhenTurned(Action inner, MecanumDrive drive, Mechanisms mechanisms, double flowerHeadingRad) {
        return new Action() {
            private boolean stowed = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                boolean running = inner.run(packet);
                if (!stowed) {
                    Pose2d p = drive.getPose();
                    double turnedDeg = Math.toDegrees(Math.abs(Rotation2d.normalize(p.heading.toDouble() - flowerHeadingRad)));
                    if (turnedDeg >= DuoAutos.STOW_TURN_DEG) {
                        stowed = true;
                        mechanisms.requestStowNow();
                        RunLog.event(String.format(Locale.US, "AUTO ramp stow during the turn: %.0f deg from the flower heading, pose (%.1f, %.1f)", turnedDeg, p.position.x, p.position.y));
                    }
                }
                return running;
            }
        };
    }

    // ---- launch and jostle ----

    /**
     * Aim at the cell with the lock, launch one salvo, and finish when it is done. The salvo is ALWAYS launched, whatever the element counter says (the user, 2026-11-06: a counter that under-reads
     * must never throw a salvo away). extraLeftIn 0: no far-cell correction (no auto applies the far-cell extra since 2026-11-17: each launch's trim holds its whole allowance, and every auto's trims are 0 on the grid's aim).
     */
    Action launch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg) {
        return launch(drive, mechanisms, cell, blue, label, trimDeg, 0.0);
    }

    /** The launch data of the running duo auto (set by AutonDuoBase at INIT from its switch: DuoAutos.LAUNCH_MAPS_1D, or Daryl's DARYL_LAUNCH_MAPS_1D since 2026-12-09 late). */
    static boolean maps1D = DuoAutos.LAUNCH_MAPS_1D;

    /** The aim options of the running duo auto (set by AutonDuoBase at INIT; Daryl from 2026-12-10): the aligned window (NaN = AimAtCell.ALIGNED_DEG) and accepting an aim already inside it on arrival. */
    static double aimAlignedDeg = Double.NaN;
    static boolean aimAcceptOnArrival = false;

    /** The running auto's aim options on an aim step. */
    static AimAtCell withAimOptions(AimAtCell aim) {
        aim.withAlignedDeg(aimAlignedDeg);
        return aimAcceptOnArrival ? aim.withAcceptOnArrival() : aim;
    }

    /** The aim step on the launch data: the 1-D maps while maps1D (2026-12-08), else the 2-D grid; with the auto's aim options. */
    static AimAtCell withLaunchData(AimAtCell aim) {
        withAimOptions(aim);
        return maps1D ? aim.withMaps1D() : aim.withGrid();
    }

    /** The launch data for a cell and a spot: the two 1-D maps while maps1D, else the 2-D grid. */
    static LaunchGridMap.Result launchData(HiveTarget cell, double x, double y, boolean blue) {
        return maps1D ? LaunchMaps1D.lookup(cell, x, y, blue) : LaunchGridMap.lookup(cell, x, y);
    }

    /** Aim with the 2-D launch grid (the bearing plus the grid's residual at the pose the robot is really at; AimAtCell.withGrid) and launch: the Daryl auto from 2026-11-20, as the Solo auto's audience-cell salvos. */
    Action launchOnGrid(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg) {
        return new SequentialAction(
                note("Aim (grid) and launch: " + label),
                timed("aim: " + label, withLaunchData(new AimAtCell(drive, cell, blue, trimDeg, 0.0))),
                timed("launch (wait + salvo): " + label, launchStep(mechanisms)));
    }

    /**
     * A launch leg that AIMS WHILE DRIVING (DriveToPose.withLiveHeading; 2026-12-13, for Clover, built, NOT run): within liveWithinIn of the spot the heading target is the aim at the cell from the live pose
     * (the bearing plus the launch data's residual there, plus trimDeg), so the robot arrives pointing at the cell and the aim that follows is accepted on arrival.
     */
    Action launchLegAimed(String label, MecanumDrive drive, Pose2d target, double maxPower, HiveTarget cell, boolean blue, double trimDeg, double liveWithinIn) {
        return timed("drive: " + label + " (aim while driving)", new DriveToPose(drive, target).withMaxOutput(maxPower)
                .withDistanceTimeout(DuoAutos.TIMEOUT_BASE_SEC, DuoAutos.TIMEOUT_IN_PER_S * maxPower / 0.6, DuoAutos.TIMEOUT_MIN_SEC, DuoAutos.TIMEOUT_TURN_EXTRA_SEC, DuoAutos.TIMEOUT_MAX_SEC)
                .withTolerance(DuoAutos.LAUNCH_POS_TOL_IN, DuoAutos.LAUNCH_HEADING_TOL_DEG)
                .withLiveHeading(p -> {
                    double x = p.position.x, y = p.position.y;
                    LaunchGridMap.Result r = launchData(cell, x, y, blue);
                    double aim = r.hasValues() ? Math.atan2(cell.y - y, cell.x - x) + Math.toRadians(r.residualDeg) : TargetLock.aimHeadingRad(x, y, cell, 0.0);
                    return aim + Math.toRadians(trimDeg);
                }, liveWithinIn));
    }

    /** As launchOnGrid with the aim's own time limit (Supremo's reversed gather, 2026-12-12). */
    Action launchOnGrid(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg, double aimTimeoutSec) {
        return new SequentialAction(
                note("Aim (grid) and launch: " + label),
                timed("aim: " + label, withLaunchData(new AimAtCell(drive, cell, blue, trimDeg, 0.0)).withTimeout(aimTimeoutSec)),
                timed("launch (wait + salvo): " + label, launchStep(mechanisms)));
    }

    /**
     * Aim at the cell NOW (the formula aim), rest aimed until notBeforeSec into the auto, then launch at once: first the Flower Side's preload from 2026-11-21 (user; the Flower Side was deleted 2026-12-07), now Blaser's Gambit's preload and Daryl's last salvo, so the robot is aimed, at speed and at the
     * launch-ready position during the wait for the partner's tip and the salvo starts when the time passes. The aim is not repeated after the wait (the drive rests, motors braking): a robot pushed during the
     * wait launches from where it was pushed to. grid: aim with the 2-D launch grid (the bearing plus the grid's residual at the real pose, AimAtCell.withGrid) instead of the formula aim; the Daryl auto's last salvo
     * from 2026-11-21.
     */
    Action aimWaitLaunch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg, String waitLabel, double notBeforeSec, boolean grid) {
        AimAtCell aim = new AimAtCell(drive, cell, blue, trimDeg, 0.0);
        if (grid) withLaunchData(aim);
        return new SequentialAction(
                note("Aim" + (grid ? " (grid)" : "") + " now, launch not before " + notBeforeSec + " s: " + label),
                timed("aim: " + label, aim),
                waitUntil(waitLabel, notBeforeSec),
                timed("launch (wait + salvo): " + label, mechanisms.launch()));
    }

    /** As above with the sideways aim extra: NaN = the far-cell extra of the cell on the opposite side from the alliance's start wall (TargetLock.farCellExtraLeftIn). No auto passes NaN from 2026-11-17: each launch's trim holds its whole allowance. */
    Action launch(MecanumDrive drive, Mechanisms mechanisms, HiveTarget cell, boolean blue, String label, double trimDeg, double extraLeftIn) {
        return new SequentialAction(
                note("Aim and launch: " + label),
                timed("aim: " + label, withAimOptions(new AimAtCell(drive, cell, blue, trimDeg, extraLeftIn))),
                timed("launch (wait + salvo): " + label, launchStep(mechanisms)));
    }

    /** The running auto's early release (set by AutonDuoBase at INIT; Daryl from 2026-12-10): NaN = each launch step waits for the whole salvo; a number = it ends once the last element is out, this margin past its exit. */
    static double releaseMarginDeg = Double.NaN;

    /** The launch step: the whole salvo, or until the last element is out (releaseMarginDeg). */
    static Action launchStep(Mechanisms mechanisms) {
        return Double.isNaN(releaseMarginDeg) ? mechanisms.launch() : mechanisms.launchUntilOut(releaseMarginDeg);
    }

    /**
     * Runs {@code inner} only if the auto is not later than latestStartSec when this step is reached; otherwise logs AUTO SKIP and does nothing (so the park still has its time). Decided once.
     */
    Action unlessLate(String label, double latestStartSec, Action inner) {
        return new Action() {
            private boolean decided = false, run = false;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!decided) {
                    decided = true;
                    run = autoClock.seconds() <= latestStartSec;
                    RunLog.event(String.format(Locale.US, run ? "AUTO %s starts at %.2f s into the auto (latest start %.1f s)" : "AUTO SKIP %s: it would start at %.2f s, later than %.1f s, so the park keeps its time",
                            label, autoClock.seconds(), latestStartSec));
                }
                return run && inner.run(packet);
            }
        };
    }

    /** What the beam break has seen enter since mark() (DuoAutos.D2_WALL_*, 2026-12-10; built, not run): the entries, the time since the last one, and the elements the track sensors read. */
    static final class BeamGather {
        private final Mechanisms m;
        private int base = -1, last = -1;
        private final ElapsedTime sinceEntry = new ElapsedTime();

        BeamGather(Mechanisms m) {
            this.m = m;
        }

        /** Starts the count (the Intake ON at the flower). No beam break: entries() stays -1 and nothing waits on it. */
        void mark() {
            if (m.beamBreak == null) return;
            base = m.beamBreak.count();
            last = base;
            sinceEntry.reset();
            RunLog.event(String.format(Locale.US, "GATHER beam count starts at %d (the track reads %s)", base, m.counter == null ? "-" : m.counter.slotsCompact()));
        }

        private void poll() {
            if (base < 0) return;
            int c = m.beamBreak.count();
            if (c != last) {
                last = c;
                sinceEntry.reset();
            }
        }

        int entries() {
            poll();
            return base < 0 ? -1 : last - base;
        }

        double quietSec() {
            poll();
            return sinceEntry.seconds();
        }

        /** The elements the track sensors read (P, B, R, O on CS1 to CS4; not the arm); -1 without a reading counter. */
        int onTrack() {
            if (m.counter == null || !m.counter.isValid()) return -1;
            int n = 0;
            for (char ch : m.counter.slotsCompact().toCharArray()) if (ch == 'P' || ch == 'B' || ch == 'R' || ch == 'O') n++;
            return n;
        }

        boolean fourIn(int four, double quiet) {
            int e = entries();
            return e >= four && quietSec() >= quiet;
        }

        /** A pollen the beam saw enter is not on the track yet (and the load is not full). */
        boolean inTransit() {
            int e = entries(), t = onTrack();
            return e >= 0 && t >= 0 && e > t && !m.isFullNow();
        }

        String text() {
            return String.format(Locale.US, "%d entered by the beam (last %.2f s ago), the track reads %s", entries(), quietSec(), m.counter == null ? "-" : m.counter.slotsCompact());
        }
    }

    /** base, or the beam has counted four in (logged once): the wall flower's jostle ends early (DuoAutos.D2_WALL_LEAVE_ON_FOUR). */
    BooleanSupplier doneOrFourIn(BooleanSupplier base, BeamGather g, int four, double quiet) {
        return new BooleanSupplier() {
            private boolean logged = false;

            @Override
            public boolean getAsBoolean() {
                if (base.getAsBoolean()) return true;
                if (g.fourIn(four, quiet)) {
                    if (!logged) {
                        logged = true;
                        RunLog.event("GATHER four in: the jostle ends now: " + g.text());
                    }
                    return true;
                }
                return false;
            }
        };
    }

    /** After the jostle: keep pressing forward (Jostle.POWER, the heading held) until the beam has counted four in or maxSec (DuoAutos.D2_WALL_EXTRA_PRESS_SEC). Nothing when four are in already or there is no beam. */
    Action pressUntilFourIn(String what, MecanumDrive drive, BeamGather g, int four, double quiet, double maxSec) {
        return new Action() {
            private boolean started = false;
            private final ElapsedTime t = new ElapsedTime();
            private double hold;

            @Override
            public boolean run(TelemetryPacket packet) {
                drive.updatePoseEstimate();
                if (!started) {
                    started = true;
                    t.reset();
                    hold = drive.getPose().heading.toDouble();
                    int e = g.entries();
                    if (e < 0 || e >= four) {
                        RunLog.event(what + ": no extra press (" + (e < 0 ? "no beam count" : g.text()) + ")");
                        return false;
                    }
                    RunLog.event(String.format(Locale.US, "%s: only %d of %d in after the jostle, pressing on for at most %.1f s (%s)", what, e, four, maxSec, g.text()));
                }
                if (g.fourIn(four, quiet) || t.seconds() >= maxSec) {
                    drive.stop();
                    RunLog.event(String.format(Locale.US, "%s: ended after %.2f s, %s: %s", what, t.seconds(), g.fourIn(four, quiet) ? "four in" : "the time limit", g.text()));
                    return false;
                }
                double turn = Math.max(-Jostle.HEADING_MAX_TURN, Math.min(Jostle.HEADING_MAX_TURN, Jostle.HEADING_KP * Rotation2d.normalize(hold - drive.getPose().heading.toDouble())));
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(Jostle.POWER, 0.0), turn));
                return true;
            }
        };
    }

    /** The jostle is done when the robot is full or deadlineSec into the auto has passed (logged once). */
    BooleanSupplier jostleDone(Mechanisms mechanisms, double deadlineSec) {
        return new BooleanSupplier() {
            private boolean logged = false;

            @Override
            public boolean getAsBoolean() {
                if (mechanisms.isFull()) return true;
                if (autoClock.seconds() >= deadlineSec) {
                    if (!logged) {
                        logged = true;
                        RunLog.event(String.format(Locale.US, "AUTO jostle deadline reached at %.2f s into the auto: moving on with %d held", autoClock.seconds(),
                                mechanisms.getHeldCount()));
                    }
                    return true;
                }
                return false;
            }
        };
    }

    /**
     * A gather's full guard (Supremo's blind gather, S_GATHER_FULL_GUARD; Daryl's nectar swoop and Blue Wall flower, D2_FULL_GUARD since 2026-12-11, built, not run; first built 2026-12-10 late, the timing 2026-12-11): runs beside the gather's legs. Armed once the robot reads NOT full (the 00:01 run: the wall flower
     * load's stale full tripped it at once). Trips after S_GUARD_TRIP_SEC of full without a break: the intake OUT (a fifth pushed out), the feed wheel still (the four kept). Lets go after
     * S_GUARD_RELEASE_SEC of not full without a break (the intake IN again, the feed wheel free) and can trip again. finish() ends it at the end of the leg back; release() lets the outtake go
     * just before the gather's salvo. Every decision is logged with the load.
     */
    static final class FullGuard implements Action {
        private final Mechanisms m;
        private boolean done = false, tripped = false, armed = false;
        private long fullSinceNs = -1, notFullSinceNs = -1;
        private int trips = 0;
        private final String label;
        private final boolean enabled;
        private final double tripSec, releaseSec;

        /** label names the gather in the log; enabled false: it only logs that it is armed and never acts; tripSec / releaseSec the timing (S_GUARD_TRIP_SEC 0.3, S_GUARD_RELEASE_SEC 1.0). */
        FullGuard(Mechanisms m, String label, boolean enabled, double tripSec, double releaseSec) {
            this.m = m;
            this.label = label;
            this.enabled = enabled;
            this.tripSec = tripSec;
            this.releaseSec = releaseSec;
        }

        private String load() {
            return m.getHeldCount() + " held";
        }

        @Override
        public boolean run(com.acmerobotics.dashboard.telemetry.TelemetryPacket packet) {
            if (done) return false;
            long now = System.nanoTime();
            boolean fullNow = m.isFullNow();
            if (fullNow) {
                if (fullSinceNs < 0) fullSinceNs = now;
                notFullSinceNs = -1;
            } else {
                if (notFullSinceNs < 0) notFullSinceNs = now;
                fullSinceNs = -1;
            }
            if (!armed && !fullNow) {
                armed = true;
                RunLog.event("FULL GUARD (" + label + ") armed: the robot reads not full (" + load() + ")");
            }
            if (!enabled || !armed) return true;
            if (!tripped && fullNow && (now - fullSinceNs) / 1e9 >= tripSec) {
                tripped = true;
                trips++;
                m.setManualOuttake(true);
                m.holdFeedWheelUntilSalvo("the " + label + " is full: the feed wheel keeps the four");
                RunLog.event(String.format(java.util.Locale.US, "FULL GUARD (%s) tripped (#%d, full for %.2f s, %s): intake OUT, feed wheel still", label, trips, (now - fullSinceNs) / 1e9, load()));
            } else if (tripped && !fullNow && (now - notFullSinceNs) / 1e9 >= releaseSec) {
                tripped = false;
                m.setManualOuttake(false);
                m.releaseFeedWheelHold("the " + label + " guard let go");
                m.setIntakeRequested(true);
                RunLog.event(String.format(java.util.Locale.US, "FULL GUARD (%s) let go (not full for %.2f s, %s): intake IN, feed wheel free", label, (now - notFullSinceNs) / 1e9, load()));
            }
            return true;
        }

        void finish() {
            done = true;
        }

        void release() {
            done = true;
            if (tripped) {
                m.setManualOuttake(false);
                RunLog.event("FULL GUARD (" + label + ") released: the outtake stops before the salvo (" + load() + ")");
            }
        }
    }
}
