package org.firstinspires.ftc.teamcode.opmodes.bringup;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.FieldGeometry;
import org.firstinspires.ftc.teamcode.drive.HiveDash;
import org.firstinspires.ftc.teamcode.drive.HiveRoute;
import org.firstinspires.ftc.teamcode.drive.LaunchGrid;
import org.firstinspires.ftc.teamcode.drive.LaunchGridMap;
import org.firstinspires.ftc.teamcode.drive.LaunchMaps1D;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.TargetLock;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.math.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.math.Rotation2d;
import org.firstinspires.ftc.teamcode.math.Vector2d;
import org.firstinspires.ftc.teamcode.motion.DriveToPose;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.LaunchMap;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * LAUNCH 1D MAP TUNER (2026-12-08, the user; built, NOT run): the same idea as the Launch Grid Tuner, but for TWO ONE-DIMENSIONAL MAPS instead of a two-dimensional grid. The grid's own data (20 measured pollen
 * spots of the rear cell at the present launch angle) says the second dimension is nearly empty: the speed follows the DISTANCE to the hive target alone (a quadratic in the distance leaves about 16 ticks/s rms, about 1.2 %), and the
 * aim residual follows the ANGLE AROUND THE TARGET alone (a smooth function of that angle leaves 1.5 deg rms of the 4.5 deg the grid spans; adding the distance changes nothing). So:
 *
 *   1. THE ANGLE MAP (the ARC, rear cell, POLLEN only: the aim does not depend on the element): 11 points on a semicircle of ARC_RADIUS_IN 38 around the hive target, every 15 deg over +-75 deg of the cell's open side (the
 *      grid's own angle limit). 38 and not 40: at 40 the three points at the rear wall put the robot's back corner through the wall margin. The distance is the same at every point, so the SPEED TRIM IS ONE VALUE FOR THE WHOLE ARC:
 *      trim it once (D-pad up / down) and it stays for the points after it. Each point trims only its angle. The result is the aim residual (degrees from the BEARING to the cell, since 2026-12-08 late; it was from the geometric aim, the launcher offset and the far-cell extra, before) as a function of the angle.
 *   2. THE SPEED MAP (rear cell, POLLEN and NECTAR at every point): a line straight out from the hive center (the axis y = 12.75, the cell's open normal, the best launch angle) at 38, 32, 26 and 20 in (the wall limits it to 38), then a line
 *      out at -120 deg from the target at 38, 44, 50, 56, 62 and 68 in. The two lines both measure 38 in: they must agree (the speed depends on the distance, not the direction). Each point has its own pollen speed trim and its own nectar
 *      delta (it starts at Mechanisms.NECTAR_SPEED_DELTA, the +100 the robot assumes, so the final delta says whether that holds at each distance). The aim at a speed point starts from the arc's result at the same angle (180 or -120).
 *   3. SPOT CHECKS ON THE AUDIENCE CELL (a few points of each map, to check that the rear cell's maps hold there too, with the cell's own start from the existing table): 4 arc points (60, 35, -20, -55 deg around the audience target; the audience
 *      flower stand blocks 0 to 25 deg at this radius, so the robot cannot stand there) with their own one arc speed trim, and 4 speed points (the axis at 20 and 32 in, the -60 deg line at 50 and 62 in), pollen and nectar. The field is symmetric by a
 *      180 deg TURN, not by a mirror (the flower stands), and the launcher is 2.5 in off the robot's center, so the mirror is a real assumption, and these points test it.
 *   The no-shot zones are dropped (the drive team decides where not to shoot): a point that cannot score is skipped with B.
 *
 * Every point is a place the robot can DRIVE TO by itself and aim from, as in the Launch Grid Tuner (the same route planner, the same aim: TargetLock's aim heading, with the far cell's extra for the audience cell). The aim and the speed START from
 * the existing launch grid table (LaunchGridMap): the trim you leave is the result, so the final numbers do not depend on where they started. The points were checked against the supports, the flower stands and the walls with
 * LaunchGrid.check on 2026-12-08; the INIT screen checks them again.
 *
 * Gamepad 1 (the same keys as the Launch Grid Tuner; no Start button, no stick buttons):
 *   Right trigger (HOLD)   drive to the point (its value is on the screen and in the log)         Left stick / right stick X   drive / turn by hand        Right bumper (hold): precision
 *   Y                      fire a salvo (the flywheel is already spinning)
 *   D-pad up / down        POLLEN: speed +/- SPEED_STEP (on an ARC point it is the one trim of the whole arc); NECTAR pass: the nectar delta +/- SPEED_STEP
 *   D-pad left / right     aim left / right by ANGLE_STEP_DEG (turns the robot; locked in the nectar pass)
 *   A                      the point is done: take its trims as good and go to the next (a speed point with no nectar salvo says so first: A again takes it anyway)      B   skip the point (it cannot score)      X   back one point
 *   Left bumper (tap)      POLLEN / NECTAR pass at a speed point (not on an arc point)
 *   Left bumper (hold) + A MARK A POINT HERE (a speed point of the cell on the side the robot is on, pollen and nectar: for the places in no list, for example closer to the cell than 20 in)       Left bumper (hold) + X   remove a marked point with no result yet
 *   Left trigger (hold)    outtake                      Back   clear a pusher fault; HOLD it 1 s to reseed the pose to the start pose (square the robot on the wall first)
 *
 * FIRST RUN (2026-12-08 00:30, robot-logs/2026-12-08/003056_bringup.log): points 1 to 16 were done (the rear arc, the rear axis, the -120 deg line at 38 in) and the run was stopped at point 17 (battery voltage). So the DEFAULT PLAN NOW is the
 * remaining points 17 to 29 (the -120 deg line at 44 to 68 in, then the audience cell), numbered from FIRST_POINT_NUMBER 17, and nothing done is repeated. Their START values (the aim and the speed) are refined from the 16 results: LaunchPriors
 * (USE_PRIORS; the old table's values when it is off). To run the whole plan again put the lists back: ARC_ANGLES_DEG "180,165,150,135,120,105,-105,-120,-135,-150,-165", AXIS_DISTANCES_IN "38,32,26,20", RAY_DISTANCES_IN "38,44,50,56,62,68", FIRST_POINT_NUMBER 1.
 *
 * The log (kind BRINGUP, "Launch 1D Map Tuner"): a PLAN line with every point, DRIVE / ARRIVED / FIRE / TRIM lines as in the Launch Grid Tuner, one ARC POINT or SPEED POINT line when a point is taken, and at the end ARC TABLE and SPEED TABLE
 * lines for each cell, ready to paste (angle map: angle around the target, distance, aim residual, speed; speed map: angle, distance, pollen speed, nectar speed, nectar delta, salvos).
 * FREE MODE (2026-12-08 late, user: "drive to an arbitrary location ... and add it to our maps with a special button"; built, NOT run): RUN_PLAN false (the default since then: both runs of the plan are done) starts
 * with NO points. Drive anywhere by hand, HOLD the left bumper and press A to mark a point there (the cell is the rear one for x &lt; 0, the audience one for x &gt; 0); the robot turns to the aim the TeleOp would use
 * there (LaunchMaps1D: MARKS_FROM_MAPS), Y fires, the D-pad trims, A takes it. A taken marked point logs a MAP POINT line: one more entry for each map, the ANGLE table entry {map angle, residual at
 * 38 in} (the residual found there turned to 38 in by the table's 1/distance rule) and the SPEED point {distance, pollen speed} for the speed fit (since 2026-12-08 late, user: a point is just another point
 * of the two tables, not a local correction). Pull the logs and it goes into LaunchMaps1D in the code; nothing on the hub changes the maps by itself. The nectar pass is optional at a marked point.
 * INIT: nothing to choose; the three sets are the switches RUN_ARC, RUN_SPEED and RUN_AUDIENCE (all on in the code), used only with RUN_PLAN. The INIT screen shows the plan, the rules check and the right trigger's value. The pusher is assumed to be where the last opmode left it.
 */
@Config
@Disabled   // 2026-12-08 late (user): hidden; the retune is back on the 2-D grid with the Launch Grid Tuner's free mode
@TeleOp(name = "Launch 1D Map Tuner", group = "Bring-up")
public class LaunchMapTuner1D extends LinearOpMode {

    public static double START_X_IN = -63.4;
    public static double START_Y_IN = 16.0;
    public static double START_HEADING_DEG = 0.0;

    /** false (since 2026-12-08 late): no plan, FREE MODE (mark points by hand, see the class comment). true: the plan of the lists below. */
    public static boolean RUN_PLAN = false;
    /** true: a marked point starts from what the TeleOp uses there (LaunchMaps1D), so its trims are corrections to the maps; false: from the plan's start values (USE_PRIORS). */
    public static boolean MARKS_FROM_MAPS = true;
    /** Which sets to visit (all on by default). */
    public static boolean RUN_ARC = true, RUN_SPEED = true, RUN_AUDIENCE = true;
    /** The arc's radius around the hive target, inches (38: see the class comment), and the angles, degrees around the target (0 = toward the audience wall, 180 = toward the rear wall), in the order visited. */
    public static double ARC_RADIUS_IN = 38.0;
    public static String ARC_ANGLES_DEG = "";   // done in the first run (2026-12-08): "180,165,150,135,120,105,-105,-120,-135,-150,-165"
    /** The speed map's two lines for the rear cell: the AXIS (straight out from the hive center, 180 deg) and the RAY, distances in inches in the order visited. */
    public static String AXIS_DISTANCES_IN = "";   // done in the first run: "38,32,26,20"
    public static double RAY_ANGLE_DEG = -120.0;
    public static String RAY_DISTANCES_IN = "44,50,56,62,68";   // 38 was done in the first run
    /** The spot checks on the audience cell: the arc angles (degrees around the audience target; the stand blocks 0 to 25), the axis distances (0 deg) and the ray (angle and distances). */
    public static String AUD_ARC_ANGLES_DEG = "60,35,-20,-55";
    public static String AUD_AXIS_DISTANCES_IN = "20,32";
    public static double AUD_RAY_ANGLE_DEG = -60.0;
    public static String AUD_RAY_DISTANCES_IN = "50,62";

    /** The number of the first point of the plan (17: the first run did points 1 to 16 and the points keep one numbering). */
    public static int FIRST_POINT_NUMBER = 17;
    /**
     * true: the start values come from the 1-D maps (LaunchMaps1D, what the TeleOp uses there); false: from the existing launch grid table. Both are degrees from the BEARING to the cell, the frame the tuner measures in
     * since 2026-12-08 late (LaunchPriors, the first run's model, was in the geometric-aim frame and is no longer used).
     */
    public static boolean USE_PRIORS = true;
    public static double WALL_MARGIN_IN = 3.0;
    public static double ANGLE_LIMIT_DEG = 90.0;
    public static int START_INDEX = 0;
    public static double ANGLE_STEP_DEG = 0.5;
    public static double SPEED_STEP = 20.0;
    public static double MAX_ANGLE_TRIM_DEG = 25.0;
    public static double HOP_POWER = 0.5;
    /** true: when the router refuses a point and the straight hop is not clear, the trigger still drives straight there (no collision check: let go to stop). false: BLOCKED, drive by hand. */
    public static boolean FORCE_DRIVE = true;
    public static double REAIM_POWER = 0.3;
    public static double MARK_TURN_POWER = 0.5, MARK_TURN_TIMEOUT_SEC = 4.0;
    public static double REAIM_TOL_DEG = 0.25;
    public static double FALLBACK_SETPOINT = 1350.0;
    public static double TRIGGER_THRESHOLD = 0.3;
    public static double STICK_CANCEL = 0.15;
    /** Within this many inches of a point the robot counts as at it (A, Y and the angle trim work), whether it drove there itself or was driven by hand. */
    public static double HERE_IN = 4.0;
    public static double RESEED_HOLD_SEC = 1.0;
    private static final double TURN_SCALE = 0.5;
    private static final double PRECISION_SCALE = 0.30;
    private static final int MARK_NUMBER_BASE = 200;

    private enum State { DRIVING, AT_POINT }

    private enum Kind { ARC, SPEED }

    /** One point of the plan, with everything the operator trims and the result. */
    private static final class P {
        int no;
        String label;
        Kind kind;
        HiveTarget cell;
        double x, y, thetaDeg, distIn, headingRad;
        int group = -1;                       // arc points share one speed trim per group (0 rear arc, 1 audience arc); -1 = own speed trim
        double startResid, angleTrim;         // degrees from the bearing to the cell: the existing table's value to start with, the whole value after the operator's trims
        double startSpeed, speedTrim;
        double nectarDelta;
        double refTheta = Double.NaN;         // a speed point starts its aim from the done arc point at this angle (rear cell)
        boolean refApplied = false, warnedNoNectar = false;
        int salvos, nectarSalvos;
        char status = ' ';                    // ' ' not done, 'G' good, 'S' skipped
        double doneX, doneY, doneHeadingDeg, doneSpeed, doneNectar = Double.NaN;
        String verdict = "";
    }

    private final List<P> list = new ArrayList<>();
    private final double[] groupBase = new double[2], groupTrim = new double[2];
    private boolean nectarMode = false;
    private int markCount = 0;

    // what the log's sample rows show
    private double logX, logY, logHeadingDeg, logTargetHeadingDeg, logAngleTrim, logSpeedTrim, logSetpoint, logNectarDelta, logTheta, logDist;
    private int logPoint, logNectar;
    private String logState = "";

    private static HiveRoute.Params routeParams() {
        HiveRoute.Params p = new HiveRoute.Params();
        p.robotHeightIn = HiveDash.ROBOT_HEIGHT_IN;
        p.marginIn = HiveDash.MARGIN_IN;
        p.alignMinLegIn = HiveDash.ALIGN_MIN_LEG_IN;
        p.turnPenaltyInPerDeg = HiveDash.TURN_PENALTY_IN_PER_DEG;
        p.unalignedSpeedRatio = HiveDash.UNALIGNED_SPEED_RATIO;
        p.underHive = HiveDash.UNDER_HIVE_ROUTES;
        p.laneHalfWidthIn = HiveDash.LANE_HALF_WIDTH_IN;
        p.flowerClearanceIn = HiveDash.FLOWER_CLEARANCE_IN;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) p.points.add(new double[]{sx * HiveDash.HELPER_X, sy * HiveDash.HELPER_Y});
            p.points.add(new double[]{sx * HiveDash.GATE_X, 0.0});
        }
        return p;
    }

    private static Pose2d startPose() {
        return new Pose2d(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));
    }

    /** The heading every point's aim is measured from: the BEARING to the cell's center, nothing else (no launcher offset, no far-cell extra: the maps hold all of it, 2026-12-08 late, user). */
    private static LaunchGrid.Aim aimFor(HiveTarget cell) {
        return (x, y) -> Math.atan2(cell.y - y, cell.x - x);
    }

    private static double[] parseList(String s) {
        List<Double> out = new ArrayList<>();
        if (s != null) for (String t : s.split(",")) {
            String u = t.trim();
            if (u.isEmpty()) continue;
            try {
                out.add(Double.parseDouble(u));
            } catch (NumberFormatException e) {
                // a bad entry is left out; the INIT screen shows the count
            }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a;
    }

    /** The existing table's speed at a place (the start value), or the old one-dimensional map's, or the fallback. */
    private static double tableSpeed(HiveTarget cell, double x, double y, double dist) {
        LaunchGridMap.Result r = LaunchGridMap.lookup(cell, x, y);
        if (r != null && r.zone != LaunchGridMap.Zone.NO_DATA && !Double.isNaN(r.speed) && r.speed > 0.0) return r.speed;
        double v = LaunchMap.velocityFor(dist);
        return Double.isNaN(v) ? FALLBACK_SETPOINT : v;
    }

    private static double tableResidual(HiveTarget cell, double x, double y) {
        LaunchGridMap.Result r = LaunchGridMap.lookup(cell, x, y);
        return r != null && r.zone != LaunchGridMap.Zone.NO_DATA && !Double.isNaN(r.residualDeg) ? r.residualDeg : 0.0;
    }

    private P makePoint(int no, String label, Kind kind, HiveTarget cell, double thetaDeg, double distIn, HiveRoute.Params params) {
        P p = new P();
        p.no = no;
        p.label = label;
        p.kind = kind;
        p.cell = cell;
        p.thetaDeg = thetaDeg;
        p.distIn = distIn;
        p.x = cell.x + distIn * Math.cos(Math.toRadians(thetaDeg));
        p.y = cell.y + distIn * Math.sin(Math.toRadians(thetaDeg));
        return finishPoint(p, params);
    }

    private P finishPoint(P p, HiveRoute.Params params) {
        p.headingRad = aimFor(p.cell).headingRad(p.x, p.y);
        if (USE_PRIORS) {
            p.startResid = LaunchMaps1D.residualFromBearingDeg(p.cell, p.x, p.y);
            p.startSpeed = LaunchMaps1D.speedFor(p.distIn);
        } else {
            p.startResid = tableResidual(p.cell, p.x, p.y);
            p.startSpeed = tableSpeed(p.cell, p.x, p.y, p.distIn);
        }
        p.angleTrim = p.startResid;
        p.nectarDelta = Mechanisms.NECTAR_SPEED_DELTA;
        LaunchGrid.Verdict v = LaunchGrid.check(p.x, p.y, p.cell, ANGLE_LIMIT_DEG, TargetLock.MIN_DISTANCE_IN, FieldGeometry.HALF_IN - WALL_MARGIN_IN, aimFor(p.cell), params);
        p.verdict = v == LaunchGrid.Verdict.VALID ? "" : v.toString();
        return p;
    }

    /** The plan: the rear arc, the rear speed lines, the audience spot checks. */
    private void buildPlan(HiveRoute.Params params) {
        list.clear();
        int n = FIRST_POINT_NUMBER - 1;
        HiveTarget rear = HiveTarget.BLUE_REAR, aud = HiveTarget.BLUE_AUDIENCE;
        if (!RUN_PLAN) {
            groupBase[0] = groupBase[1] = Double.NaN;
            groupTrim[0] = groupTrim[1] = 0.0;
            return;
        }
        if (RUN_ARC) {
            for (double th : parseList(ARC_ANGLES_DEG)) {
                P p = makePoint(++n, String.format(Locale.US, "ARC rear %+.0f deg", th), Kind.ARC, rear, th, ARC_RADIUS_IN, params);
                p.group = 0;
                list.add(p);
            }
        }
        if (RUN_SPEED) {
            for (double d : parseList(AXIS_DISTANCES_IN)) {
                P p = makePoint(++n, String.format(Locale.US, "SPEED rear axis %.0f in", d), Kind.SPEED, rear, 180.0, d, params);
                p.refTheta = 180.0;
                list.add(p);
            }
            for (double d : parseList(RAY_DISTANCES_IN)) {
                P p = makePoint(++n, String.format(Locale.US, "SPEED rear %+.0f deg line %.0f in", RAY_ANGLE_DEG, d), Kind.SPEED, rear, RAY_ANGLE_DEG, d, params);
                p.refTheta = RAY_ANGLE_DEG;
                list.add(p);
            }
        }
        if (RUN_AUDIENCE) {
            for (double th : parseList(AUD_ARC_ANGLES_DEG)) {
                P p = makePoint(++n, String.format(Locale.US, "ARC audience %+.0f deg", th), Kind.ARC, aud, th, ARC_RADIUS_IN, params);
                p.group = 1;
                list.add(p);
            }
            for (double d : parseList(AUD_AXIS_DISTANCES_IN)) list.add(makePoint(++n, String.format(Locale.US, "SPEED audience axis %.0f in", d), Kind.SPEED, aud, 0.0, d, params));
            for (double d : parseList(AUD_RAY_DISTANCES_IN)) list.add(makePoint(++n, String.format(Locale.US, "SPEED audience %+.0f deg line %.0f in", AUD_RAY_ANGLE_DEG, d), Kind.SPEED, aud, AUD_RAY_ANGLE_DEG, d, params));
        }
        groupBase[0] = groupBase[1] = Double.NaN;
        groupTrim[0] = groupTrim[1] = 0.0;
        for (P p : list) if (p.group >= 0 && Double.isNaN(groupBase[p.group])) groupBase[p.group] = p.startSpeed;
    }

    private double pollenSpeed(P p) {
        double v = p.group >= 0 ? groupBase[p.group] + groupTrim[p.group] : p.startSpeed + p.speedTrim;
        return Math.max(0.0, v);
    }

    private double setpointOf(P p) {
        return Math.max(0.0, pollenSpeed(p) + (nectarMode ? p.nectarDelta : 0.0));
    }

    /** The rear arc point at this angle, when it is done (a speed point starts its aim from it). */
    private P doneArcAt(double theta) {
        for (P q : list) {
            if (q.kind == Kind.ARC && q.cell == HiveTarget.BLUE_REAR && q.status == 'G' && Math.abs(q.thetaDeg - theta) < 0.5) return q;
        }
        return null;
    }

    private void setNectarMode(Mechanisms mechanisms, boolean nectar, String why) {
        nectarMode = nectar;
        if (mechanisms.flywheelPosition != null && mechanisms.flywheelPosition.isConfigured()) {
            mechanisms.flywheelPosition.set(nectar ? FlywheelPosition.Element.NECTAR : FlywheelPosition.Element.POLLEN);
        } else {
            RunLog.event("NECTAR PASS: the flywheel position servo is not configured here: the position is NOT commanded");
        }
        RunLog.event("PASS " + (nectar ? "NECTAR" : "POLLEN") + " (" + why + ")");
    }

    @Override
    public void runOpMode() {
        RunLog.open(RunLog.Kind.BRINGUP, "Launch 1D Map Tuner", hardwareMap);
        try {
            runTuner();
        } catch (Throwable t) {
            RunLog.crash(t);
            throw t;
        } finally {
            RunLog.close();
        }
    }

    private void runTuner() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        FtcDashboard dashboard = FtcDashboard.getInstance();
        HiveRoute.Params params = routeParams();

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose());
        Mechanisms mechanisms = Mechanisms.fromHardware(hardwareMap, Pusher.Reference.CONTINUE);
        mechanisms.setUseLaunchMap(false);          // this opmode sets the speed itself
        mechanisms.setAutoStopAfterSalvo(false);    // the flywheel stays on between launches
        mechanisms.setBlueAlliance(true);
        mechanisms.setIntakeAlwaysOn(true);

        buildPlan(params);

        while (!isStarted() && !isStopRequested()) {
            buildPlan(params);   // the switches and lists can be edited in the Dashboard during INIT
            drive.updatePoseEstimate();
            if (mechanisms.counter != null) mechanisms.counter.update();   // reads only; nothing moves in INIT
            Pose2d p = drive.getPose();
            Pose2d want = startPose();
            boolean poseOk = Math.hypot(p.position.x - want.position.x, p.position.y - want.position.y) < 1.5;
            int arcN = 0, speedN = 0, audN = 0, bad = 0;
            StringBuilder badList = new StringBuilder();
            for (P q : list) {
                if (q.cell == HiveTarget.BLUE_AUDIENCE) audN++;
                else if (q.kind == Kind.ARC) arcN++;
                else speedN++;
                if (!q.verdict.isEmpty()) {
                    bad++;
                    badList.append(String.format(Locale.US, " %d(%s)", q.no, q.verdict));
                }
            }
            if (!RUN_PLAN) telemetry.addLine("FREE MODE (RUN_PLAN false): no plan. After Start drive by hand, HOLD LB + press A to mark a point where the robot is, Y fire, D-pad trim, A take it: it is logged as a MAP POINT.");
            telemetry.addData("Plan", "%d points (numbers %d to %d): %d rear arc, %d rear speed, %d audience; start values %s", list.size(), FIRST_POINT_NUMBER, FIRST_POINT_NUMBER + list.size() - 1, arcN, speedN, audN, USE_PRIORS ? "from the 1-D maps" : "from the old table");
            telemetry.addData("Rules check", bad == 0 ? "every point is inside the grid's rules (supports, flower stands, walls)" : "NOT valid:" + badList);
            telemetry.addData("Start pose to use", "X %.1f, Y %.2f in, heading %.0f deg", want.position.x, want.position.y, Math.toDegrees(want.heading.toDouble()));
            telemetry.addData("Pinpoint pose", "%.1f, %.1f, %.0f deg   %s", p.position.x, p.position.y, p.heading.toDegrees(), poseOk ? "OK" : "WARNING: not at the start pose");
            telemetry.addData("Mechanisms present", mechanisms.describe());
            telemetry.addData("Right trigger", "%.2f (the drive needs more than %.2f)", gamepad1.right_trigger, TRIGGER_THRESHOLD);
            telemetry.addLine("Place the robot at the start pose and keep still while the Pinpoint calibrates. Then Start.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        mechanisms.setOpenCell(list.isEmpty() ? HiveTarget.BLUE_REAR : list.get(0).cell);
        RunLog.started();
        if (mechanisms.flywheelPosition != null && mechanisms.flywheelPosition.isConfigured()) mechanisms.flywheelPosition.set(FlywheelPosition.Element.POLLEN);
        StringBuilder planText = new StringBuilder(String.format(Locale.US, "PLAN 1D maps: %d points, arc radius %.0f in, start pose (%.1f, %.1f, %.0f deg), %s | in visiting order:", list.size(), ARC_RADIUS_IN, START_X_IN, START_Y_IN, START_HEADING_DEG, mechanisms.describe()));
        for (P q : list) {
            planText.append(String.format(Locale.US, " %d[%s](%.1f,%.1f; theta %.0f, %.1f in; start aim %+.1f, speed %.0f%s)", q.no, q.label, q.x, q.y, q.thetaDeg, q.distIn, q.startResid, q.startSpeed, q.verdict.isEmpty() ? "" : "; NOT VALID: " + q.verdict));
        }
        RunLog.event(planText.toString());
        RunLog.setSampler("x,y,hdg_deg,target_hdg_deg,point,theta_deg,dist_in,state,angle_trim_deg,speed_trim,setpoint,nectar_pass,nectar_delta,right_trigger," + Mechanisms.SAMPLE_COLUMNS, 200,
                () -> String.format(Locale.US, "%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%s,%.1f,%.0f,%.0f,%d,%.0f,%.2f,%s", logX, logY, logHeadingDeg, logTargetHeadingDeg, logPoint, logTheta, logDist, logState, logAngleTrim,
                        logSpeedTrim, logSetpoint, logNectar, logNectarDelta, gamepad1.right_trigger, mechanisms.sampleRow()));

        int idx = Math.max(0, Math.min(START_INDEX, list.size() - 1));
        State state = State.DRIVING;
        boolean finished = list.isEmpty();
        boolean spinning = true;
        List<Pose2d> legs = new ArrayList<>();
        List<Boolean> legIsVia = new ArrayList<>();
        int legIdx = 0;
        String routeNote = "no route yet";
        boolean blocked = false;
        DriveToPose current = null;
        DriveToPose reaim = null;
        double reaimTarget = 0.0, reaimFrom = 0.0;
        ElapsedTime reaimClock = new ElapsedTime();
        boolean planned = false;
        String notice = "";
        long noticeUntilNs = 0L;
        boolean backDown = false, reseeded = false;
        ElapsedTime backHold = new ElapsedTime();
        boolean lbWas = false, lbChord = false, triggerWas = false;
        int lastIdx = -1;

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.getPose();
            TelemetryPacket packet = new TelemetryPacket();
            P pt = list.isEmpty() ? null : list.get(idx);
            boolean deadMan = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (deadMan != triggerWas) {
                triggerWas = deadMan;
                RunLog.event(String.format(Locale.US, "RIGHT TRIGGER %s (value %.2f)", deadMan ? "DOWN" : "UP", gamepad1.right_trigger));
            }
            boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL;

            // a new point: the cell, and a speed point's aim from the done arc point at its angle
            if (pt != null && idx != lastIdx) {
                lastIdx = idx;
                mechanisms.setOpenCell(pt.cell);
                if (pt.kind == Kind.SPEED && !pt.refApplied && pt.status == ' ' && pt.salvos == 0 && !Double.isNaN(pt.refTheta)) {
                    P ref = doneArcAt(pt.refTheta);
                    if (ref != null) {
                        pt.angleTrim = ref.angleTrim;
                        pt.refApplied = true;
                        RunLog.event(String.format(Locale.US, "POINT %d starts its aim from the arc point at %+.0f deg: residual %+.2f deg (the start value was %+.2f)", pt.no, pt.refTheta, ref.angleTrim, pt.startResid));
                    }
                }
            }

            // ---- MARK A POINT HERE (left bumper held + A) and remove it again (left bumper held + X) ----
            boolean aEdge = gamepad1.aWasPressed(), xEdge = gamepad1.xWasPressed();
            boolean lb = gamepad1.left_bumper;
            if (lb && !lbWas) lbChord = false;
            if (lb && aEdge) {
                aEdge = false;
                lbChord = true;
                if (nectarMode) setNectarMode(mechanisms, false, "a point was marked");
                double mx = pose.position.x, my = pose.position.y;
                HiveTarget c = mx < 0 ? HiveTarget.BLUE_REAR : HiveTarget.BLUE_AUDIENCE;
                P np = new P();
                markCount++;
                np.no = MARK_NUMBER_BASE + markCount;
                np.kind = Kind.SPEED;
                np.cell = c;
                np.x = mx;
                np.y = my;
                np.distIn = Math.hypot(mx - c.x, my - c.y);
                np.thetaDeg = Math.toDegrees(Math.atan2(my - c.y, mx - c.x));
                np.label = String.format(Locale.US, "SPEED marked %s %+.0f deg %.0f in", c == HiveTarget.BLUE_REAR ? "rear" : "audience", np.thetaDeg, np.distIn);
                finishPoint(np, params);
                if (MARKS_FROM_MAPS) {
                    np.startResid = LaunchMaps1D.residualFromBearingDeg(c, mx, my);
                    np.startSpeed = LaunchMaps1D.speedFor(np.distIn);
                    np.angleTrim = np.startResid;
                }
                np.refApplied = true;
                np.warnedNoNectar = true;   // the nectar pass is optional at a marked point
                int at = finished || list.isEmpty() ? list.size() : idx;
                list.add(at, np);
                idx = at;
                lastIdx = idx;
                mechanisms.setOpenCell(c);
                finished = false;
                pt = np;
                state = State.AT_POINT;
                planned = false;
                current = null;
                legs.clear();
                legIsVia.clear();
                legIdx = 0;
                blocked = false;
                routeNote = "marked by hand";
                reaim = new DriveToPose(drive, new Pose2d(mx, my, np.headingRad + Math.toRadians(np.angleTrim))).withTolerance(1.0, REAIM_TOL_DEG).withMaxOutput(MARK_TURN_POWER).withTimeout(MARK_TURN_TIMEOUT_SEC).withStiction(true);
                reaimTarget = np.headingRad + Math.toRadians(np.angleTrim);
                reaimFrom = pose.heading.toDouble();
                reaimClock.reset();
                notice = String.format(Locale.US, "MARKED point %d at (%.1f, %.1f), %.1f in from %s: turning to the aim (LB + X removes it)", np.no, mx, my, np.distIn, c);
                noticeUntilNs = System.nanoTime() + 8_000_000_000L;
                RunLog.event(String.format(Locale.US, "MARK point %d at (%.1f, %.1f, %.1f deg): %.1f in from %s, theta %.1f deg, start speed %.0f, start aim %+.1f deg%s", np.no, mx, my, pose.heading.toDegrees(), np.distIn, c, np.thetaDeg, np.startSpeed, np.startResid,
                        np.verdict.isEmpty() ? "" : ", OUTSIDE the grid's rules (" + np.verdict + "), kept anyway"));
            }
            if (lb && xEdge) {
                xEdge = false;
                lbChord = true;
                if (pt != null && !finished && pt.no > MARK_NUMBER_BASE && pt.status == ' ' && pt.salvos == 0 && pt.nectarSalvos == 0) {
                    if (nectarMode) setNectarMode(mechanisms, false, "a marked point was removed");
                    RunLog.event("MARK removed: point " + pt.no);
                    list.remove(idx);
                    current = null;
                    reaim = null;
                    planned = false;
                    if (list.isEmpty()) {
                        idx = 0;
                        finished = true;
                        pt = null;
                        drive.stop();
                    } else {
                        idx = Math.min(idx, list.size() - 1);
                        lastIdx = -1;
                        pt = list.get(idx);
                        state = State.DRIVING;
                    }
                    notice = "The marked point was removed";
                } else {
                    notice = "LB + X removes only a marked point that has no salvo or result yet";
                }
                noticeUntilNs = System.nanoTime() + 5_000_000_000L;
            }
            boolean lbTap = !lb && lbWas && !lbChord;
            lbWas = lb;

            boolean here = pt != null && !finished && (state == State.AT_POINT || Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < HERE_IN);

            // ---- controls that change the point ----
            if (pt != null && !finished) {
                boolean aPressed = aEdge, bPressed = gamepad1.bWasPressed();
                if (aPressed && !here) {
                    aPressed = false;
                    notice = "A ignored: the robot is not at point " + pt.no + " yet: HOLD the RIGHT TRIGGER to drive there (B = skip, X = back)";
                    noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                    RunLog.event("A ignored: the robot is not at point " + pt.no + " (B skips it, X goes back)");
                }
                if (aPressed && pt.kind == Kind.SPEED && pt.nectarSalvos == 0 && !pt.warnedNoNectar) {
                    pt.warnedNoNectar = true;
                    aPressed = false;
                    notice = "No NECTAR salvo at this point yet (left bumper = the nectar pass): A again takes it without one";
                    noticeUntilNs = System.nanoTime() + 7_000_000_000L;
                }
                if (aPressed || bPressed) {
                    boolean skip = bPressed && !aPressed;
                    pt.status = skip ? 'S' : 'G';
                    pt.doneHeadingDeg = Math.toDegrees(pt.headingRad) + pt.angleTrim;
                    pt.doneX = pose.position.x;
                    pt.doneY = pose.position.y;
                    pt.doneSpeed = pollenSpeed(pt);
                    pt.doneNectar = !skip && pt.nectarSalvos > 0 ? pt.doneSpeed + pt.nectarDelta : Double.NaN;
                    RunLog.event(resultLine(pt, pose));
                    if (!skip && pt.no > MARK_NUMBER_BASE) RunLog.event(mapPointLine(pt));
                    if (nectarMode) setNectarMode(mechanisms, false, "the point is done");
                    int next = idx + 1;
                    if (next >= list.size()) {
                        finished = true;
                        current = null;
                        reaim = null;
                        drive.stop();
                        RunLog.event("PLAN COMPLETE: every point visited");
                    } else {
                        idx = next;
                        state = State.DRIVING;
                        planned = false;
                        current = null;
                        reaim = null;
                        pt = list.get(idx);
                    }
                } else if (xEdge && idx > 0) {
                    if (nectarMode) setNectarMode(mechanisms, false, "back one point");
                    idx--;
                    state = State.DRIVING;
                    planned = false;
                    current = null;
                    reaim = null;
                    pt = list.get(idx);
                    RunLog.event("BACK to point " + pt.no);
                }
            }
            if (pt != null) {
                if (lbTap) {
                    if (pt.kind == Kind.ARC) {
                        notice = "The arc is POLLEN only (the aim does not depend on the element): no nectar pass here";
                        noticeUntilNs = System.nanoTime() + 5_000_000_000L;
                    } else {
                        setNectarMode(mechanisms, !nectarMode, nectarMode ? "left bumper" : "left bumper, point " + pt.no);
                        notice = nectarMode ? "NECTAR pass: load a nectar; D-pad up / down trim its delta, the aim is locked to the pollen aim; Y fires; left bumper = back to pollen" : "POLLEN pass";
                        noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                    }
                }
                if (gamepad1.dpadUpWasPressed()) {
                    if (nectarMode) pt.nectarDelta += SPEED_STEP;
                    else if (pt.group >= 0) groupTrim[pt.group] += SPEED_STEP;
                    else pt.speedTrim += SPEED_STEP;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    if (nectarMode) pt.nectarDelta -= SPEED_STEP;
                    else if (pt.group >= 0) groupTrim[pt.group] -= SPEED_STEP;
                    else pt.speedTrim -= SPEED_STEP;
                }
                boolean trimmed = false;
                boolean leftPressed = gamepad1.dpadLeftWasPressed(), rightPressed = gamepad1.dpadRightWasPressed();
                if ((leftPressed || rightPressed) && nectarMode) {
                    notice = "AIM LOCKED in the nectar pass (only its speed is trimmed): left bumper goes back to the pollen pass";
                    noticeUntilNs = System.nanoTime() + 4_000_000_000L;
                } else {
                    if (leftPressed) {
                        pt.angleTrim = Math.min(MAX_ANGLE_TRIM_DEG, pt.angleTrim + ANGLE_STEP_DEG);
                        trimmed = true;
                    }
                    if (rightPressed) {
                        pt.angleTrim = Math.max(-MAX_ANGLE_TRIM_DEG, pt.angleTrim - ANGLE_STEP_DEG);
                        trimmed = true;
                    }
                }
                if (trimmed && here && !deadMan) {
                    double target = pt.headingRad + Math.toRadians(pt.angleTrim);
                    reaim = new DriveToPose(drive, new Pose2d(pose.position.x, pose.position.y, target)).withTolerance(1.0, REAIM_TOL_DEG).withMaxOutput(REAIM_POWER).withTimeout(2.5).withStiction(true);
                    reaimTarget = target;
                    reaimFrom = pose.heading.toDouble();
                    reaimClock.reset();
                    RunLog.event(String.format(Locale.US, "TRIM point %d: aim residual %+.1f deg (start %+.1f), speed %.0f ticks/s (aim heading %.1f deg)", pt.no, pt.angleTrim, pt.startResid, pollenSpeed(pt), Math.toDegrees(target)));
                }
            }

            // ---- the mechanisms ----
            mechanisms.setManualOuttake(gamepad1.left_trigger > TRIGGER_THRESHOLD);
            if (gamepad1.backWasPressed()) mechanisms.clearPusherStall();
            if (gamepad1.back) {
                if (!backDown) {
                    backDown = true;
                    reseeded = false;
                    backHold.reset();
                }
                if (!reseeded && backHold.seconds() >= RESEED_HOLD_SEC) {
                    drive.setPose(startPose());
                    reseeded = true;
                    RunLog.event("POSE reseeded to the start pose");
                }
            } else {
                backDown = false;
            }
            if (pt != null && gamepad1.yWasPressed() && here) {
                if (nectarMode) pt.nectarSalvos++;
                else pt.salvos++;
                int salvoNo = pt.salvos + pt.nectarSalvos;
                RunLog.event(String.format(Locale.US, "FIRE point %d (%s) salvo %d%s: pose (%.1f, %.1f, %.1f deg), aim heading %.1f deg (residual %+.1f), theta %.1f deg, %.1f in from %s, setpoint %.0f (pollen %.0f%s)",
                        pt.no, pt.label, salvoNo, nectarMode ? " NECTAR (nectar salvo " + pt.nectarSalvos + ", delta " + String.format(Locale.US, "%+.0f", pt.nectarDelta) + ")" : "", pose.position.x, pose.position.y, pose.heading.toDegrees(),
                        Math.toDegrees(pt.headingRad) + pt.angleTrim, pt.angleTrim, pt.thetaDeg, pt.cell.distanceFrom(pose), pt.cell, setpointOf(pt), pollenSpeed(pt), pt.group >= 0 ? String.format(Locale.US, ", arc trim %+.0f", groupTrim[pt.group]) : "")
                        + String.format(Locale.US, " | the slot counter holds %d", mechanisms.getHeldCount()));
                mechanisms.requestLaunch();
            }

            // ---- the drive ----
            String driveMode = "idle";
            boolean auto = deadMan && !finished && pt != null;
            if (auto) {
                reaim = null;
                double targetH = pt.headingRad + Math.toRadians(pt.angleTrim);
                double headingErrDeg = Math.abs(Math.toDegrees(Rotation2d.normalize(targetH - pose.heading.toDouble())));
                boolean atSpot = Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < 1.5 && headingErrDeg < 3.0;
                if (state == State.AT_POINT && atSpot && !planned) {
                    drive.stop();
                    driveMode = "at the point";
                } else {
                    if (!planned) {
                        legs.clear();
                        legIsVia.clear();
                        legIdx = 0;
                        blocked = false;
                        current = null;
                        double h0 = pose.heading.toDouble();
                        if (Math.hypot(pose.position.x - pt.x, pose.position.y - pt.y) < 1.0) {
                            legs.add(new Pose2d(pt.x, pt.y, targetH));
                            legIsVia.add(false);
                            routeNote = "at the point: settling the heading";
                        } else {
                            HiveRoute.Plan plan = HiveRoute.plan(pose.position.x, pose.position.y, h0, pt.x, pt.y, params);
                            if (plan.ok) {
                                double[][] w = plan.waypoints;
                                for (int k = 1; k < w.length; k++) {
                                    boolean last = k == w.length - 1;
                                    double h = last ? targetH : Math.atan2(w[k + 1][1] - w[k][1], w[k + 1][0] - w[k][0]);
                                    legs.add(new Pose2d(w[k][0], w[k][1], h));
                                    legIsVia.add(!last);
                                }
                                routeNote = "route: " + plan.description;
                            } else if (LaunchGrid.straightHopClear(pose.position.x, pose.position.y, h0, pt.x, pt.y, targetH, FieldGeometry.HALF_IN - WALL_MARGIN_IN, params)) {
                                legs.add(new Pose2d(pt.x, pt.y, targetH));
                                legIsVia.add(false);
                                routeNote = "DIRECT hop (the router refused: " + plan.refusal + ")";
                            } else if (FORCE_DRIVE) {
                                legs.add(new Pose2d(pt.x, pt.y, targetH));
                                legIsVia.add(false);
                                routeNote = "FORCED straight drive, NOT checked against the supports or flower stands (the router refused: " + plan.refusal + "): watch it, let go of the trigger to stop";
                            } else {
                                blocked = true;
                                routeNote = "BLOCKED: " + plan.refusal + " and a straight hop is not clear: drive by hand";
                            }
                        }
                        planned = true;
                        state = State.DRIVING;
                        RunLog.event(String.format(Locale.US, "DRIVE to point %d (%.1f, %.1f) from (%.1f, %.1f, %.0f deg): %s", pt.no, pt.x, pt.y, pose.position.x, pose.position.y, pose.heading.toDegrees(), routeNote));
                    }
                    if (blocked) {
                        drive.stop();
                        driveMode = "blocked";
                    } else if (legIdx < legs.size()) {
                        if (current == null) {
                            current = new DriveToPose(drive, legs.get(legIdx)).withMaxOutput(HOP_POWER).withDistanceTimeout(1.0, 22.0, 1.5, 0.5, 8.0).withStiction(true);
                            if (legIsVia.get(legIdx)) current.withTolerance(3.0, 12.0).withSettle(0.0);
                        }
                        if (!current.run(packet)) {
                            current = null;
                            legIdx++;
                        }
                        driveMode = "auto leg " + Math.min(legIdx + 1, legs.size()) + "/" + legs.size();
                    }
                    if (!blocked && legIdx >= legs.size()) {
                        state = State.AT_POINT;
                        drive.stop();
                        RunLog.event(String.format(Locale.US, "ARRIVED at point %d: pose (%.1f, %.1f, %.1f deg) for (%.1f, %.1f, %.1f deg)", pt.no, pose.position.x, pose.position.y, pose.heading.toDegrees(), pt.x, pt.y, Math.toDegrees(targetH)));
                        legs.clear();
                        legIsVia.clear();
                        legIdx = 0;
                        planned = false;
                    }
                }
            } else {
                if (planned) RunLog.event("DRIVE paused: the trigger was released");
                current = null;
                legs.clear();
                legIsVia.clear();
                legIdx = 0;
                planned = false;
                blocked = false;
                if (reaim != null && sticksMoved) reaim = null;
                if (reaim != null) {
                    if (!reaim.run(packet)) {
                        reaim = null;
                        double endErr = Math.toDegrees(Rotation2d.normalize(reaimTarget - pose.heading.toDouble()));
                        double turned = Math.toDegrees(Rotation2d.normalize(pose.heading.toDouble() - reaimFrom));
                        double asked = Math.toDegrees(Rotation2d.normalize(reaimTarget - reaimFrom));
                        boolean ok = Math.abs(endErr) <= Math.max(REAIM_TOL_DEG, 0.25) + 0.15;
                        notice = String.format(Locale.US, "RE-AIM %s: asked %+.2f deg, turned %+.2f deg, %.2f deg left, %.1f s", ok ? "OK" : "STUCK", asked, turned, endErr, reaimClock.seconds());
                        noticeUntilNs = System.nanoTime() + 6_000_000_000L;
                        RunLog.event(notice);
                    }
                    driveMode = "turning to the trimmed aim";
                } else {
                    double scale = gamepad1.right_bumper ? PRECISION_SCALE : 1.0;
                    drive.setDrivePowers(new PoseVelocity2d(
                            new Vector2d(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale),
                            -gamepad1.right_stick_x * TURN_SCALE * scale));
                    driveMode = sticksMoved ? "by hand" : "idle";
                }
            }

            // ---- the speed and the mechanisms update ----
            double setpoint = 0.0;
            double targetHeadingDeg = Double.NaN;
            if (pt != null) {
                setpoint = setpointOf(pt);
                targetHeadingDeg = Math.toDegrees(pt.headingRad) + pt.angleTrim;
                mechanisms.setManualSetpoint(setpoint);
            }
            mechanisms.setSpinRequested(spinning);
            mechanisms.update(pose);
            RunLog.tick();

            logX = pose.position.x;
            logY = pose.position.y;
            logHeadingDeg = pose.heading.toDegrees();
            logTargetHeadingDeg = targetHeadingDeg;
            logPoint = pt == null ? 0 : pt.no;
            logTheta = pt == null ? Double.NaN : pt.thetaDeg;
            logDist = pt == null ? Double.NaN : pt.distIn;
            logState = finished ? "finished" : state.name();
            logAngleTrim = pt == null ? 0.0 : pt.angleTrim;
            logSpeedTrim = pt == null ? 0.0 : pt.group >= 0 ? groupTrim[pt.group] : pt.speedTrim;
            logSetpoint = setpoint;
            logNectar = nectarMode ? 1 : 0;
            logNectarDelta = pt == null ? 0.0 : pt.nectarDelta;

            // ---- the screen ----
            if (pt != null && !finished && state != State.AT_POINT && !here) telemetry.addLine("*** HOLD THE RIGHT TRIGGER to drive to point " + pt.no + " (nothing moves by itself) ***");
            if (System.nanoTime() < noticeUntilNs) telemetry.addLine("*** " + notice + " ***");
            telemetry.addData("Right trigger", "%.2f (the drive needs more than %.2f) %s", gamepad1.right_trigger, TRIGGER_THRESHOLD, deadMan ? "DOWN" : "up");
            if (pt != null) {
                telemetry.addData("Point", "%d: %s (%d of %d) at (%.1f, %.1f)   theta %.0f deg, %.1f in from %s   %s", pt.no, pt.label, idx + 1, list.size(), pt.x, pt.y, pt.thetaDeg, pt.distIn, pt.cell,
                        finished ? "PLAN COMPLETE" : state == State.AT_POINT ? "AT THE POINT" : "hold RIGHT TRIGGER to drive here");
                if (!pt.verdict.isEmpty()) telemetry.addData("WARNING", "this point is outside the grid's rules: " + pt.verdict);
                telemetry.addData("Route", routeNote);
                telemetry.addData("Aim", "heading %.1f deg = bearing %.1f %+.1f residual (start %+.1f); robot is at %.1f (error %.1f)", targetHeadingDeg, Math.toDegrees(pt.headingRad), pt.angleTrim, pt.startResid,
                        pose.heading.toDegrees(), Math.toDegrees(Rotation2d.normalize(Math.toRadians(targetHeadingDeg) - pose.heading.toDouble())));
                telemetry.addData("Pass (left bumper)", pt.kind == Kind.ARC ? "POLLEN only (the arc is the angle map)" : nectarMode ? "NECTAR: servo at the nectar position, aim LOCKED, D-pad up / down trim the nectar delta" : "POLLEN (left bumper = the nectar pass at this point)");
                telemetry.addData("Speed", "%.0f ticks/s = pollen %.0f%s%s   (fly_vel %.0f)", setpoint, pollenSpeed(pt), pt.group >= 0 ? String.format(Locale.US, " (start %.0f %+.0f, ONE trim for the whole %s arc)", groupBase[pt.group], groupTrim[pt.group], pt.group == 0 ? "rear" : "audience")
                                : String.format(Locale.US, " (start %.0f %+.0f trim)", pt.startSpeed, pt.speedTrim), nectarMode || pt.nectarSalvos > 0 ? String.format(Locale.US, " + nectar delta %+.0f (assumed %+.0f)", pt.nectarDelta, Mechanisms.NECTAR_SPEED_DELTA) : "",
                        mechanisms.flywheel == null ? 0.0 : mechanisms.flywheel.getVelocity());
                telemetry.addData("Salvos here", "pollen %d%s, nectar %d   status %s", pt.salvos, pt.salvos == 0 ? " (none yet)" : "", pt.nectarSalvos, pt.status == 'G' ? "GOOD" : pt.status == 'S' ? "SKIPPED" : "not done");
            }
            StringBuilder row = new StringBuilder();
            for (int i = 0; i < list.size(); i++) {
                char c = list.get(i).status == ' ' ? '.' : list.get(i).status;
                row.append(i == idx ? "[" + c + "]" : String.valueOf(c));
            }
            telemetry.addData("Progress (G good, S skipped)", row.toString());
            telemetry.addData("Drive", driveMode);
            telemetry.addData("Pose x / y (in), heading (deg)", "%.1f / %.1f / %.1f", pose.position.x, pose.position.y, pose.heading.toDegrees());
            mechanisms.log(telemetry);
            if (list.isEmpty() || finished) telemetry.addLine("FREE: drive by hand, HOLD LB + press A to mark a point here (it turns to the TeleOp's aim)");
            telemetry.addLine("RT hold drive, Y fire, A next, B skip, X back, D-pad up/down speed, left/right aim, LB tap pollen / nectar pass, LB hold + A mark a point here, LB hold + X remove it, LT outtake, Back clear fault (hold = reseed pose)");
            telemetry.update();
            dashboard.sendTelemetryPacket(packet);
        }
        for (String line : tableLines()) RunLog.event(line);
        StringBuilder angles = new StringBuilder(), speeds = new StringBuilder();
        for (P q : list) {
            if (q.no <= MARK_NUMBER_BASE || q.status != 'G') continue;
            angles.append(' ').append(angleEntry(q));
            speeds.append(' ').append(speedEntry(q));
        }
        if (angles.length() > 0) RunLog.event("MAP POINTS for LaunchMaps1D | angle table {map angle deg, residual at 38 in deg}:" + angles + " | speed points {distance in, pollen speed ticks/s}:" + speeds);
        if (nectarMode) setNectarMode(mechanisms, false, "the opmode is ending");
        drive.stop();
        mechanisms.setIntakeAlwaysOn(false);
        mechanisms.setIntakeRequested(false);
        mechanisms.setManualOuttake(false);
        mechanisms.stopFlywheel();
        mechanisms.update(drive.getPose());
    }

    /** A marked point's entry for the angle table: its map angle and its residual turned to the table's 38 in value. */
    private static String angleEntry(P q) {
        return String.format(Locale.US, "{%.1f, %+.2f},", LaunchMaps1D.mapAngleDeg(q.cell, q.x, q.y), LaunchMaps1D.residualAtArcRadiusDeg(q.angleTrim, q.distIn));
    }

    /** A marked point's entry for the speed fit: its distance and pollen speed. */
    private static String speedEntry(P q) {
        return String.format(Locale.US, "{%.1f, %.0f},", q.distIn, q.doneSpeed);
    }

    private String mapPointLine(P q) {
        return String.format(Locale.US, "MAP POINT point %d (%s, %d pollen salvo(s)%s): angle table %s speed point %s   (at (%.1f, %.1f) for %s; aim residual %+.2f deg from the bearing at %.1f in, the map %+.2f; pollen speed %.0f, the map %.0f)",
                q.no, q.label, q.salvos, q.salvos == 0 ? ", UNVERIFIED" : "", angleEntry(q), speedEntry(q), q.x, q.y, q.cell, q.angleTrim, q.distIn, LaunchMaps1D.residualFromBearingDeg(q.cell, q.x, q.y), q.doneSpeed, LaunchMaps1D.speedFor(q.distIn));
    }

    private String resultLine(P q, Pose2d pose) {
        String head = String.format(Locale.US, "%s POINT %d of %d (%s): spot (%.1f, %.1f), theta %.1f deg, %.1f in from %s, ", q.kind == Kind.ARC ? "ARC" : "SPEED", q.no, list.size(), q.label, q.x, q.y, q.thetaDeg, q.distIn, q.cell);
        if (q.status == 'S') return head + "SKIPPED (no shot scored)" + String.format(Locale.US, ", %d salvo(s) fired, pose (%.1f, %.1f, %.1f deg)", q.salvos + q.nectarSalvos, pose.position.x, pose.position.y, pose.heading.toDegrees());
        String aim = String.format(Locale.US, "AIM RESIDUAL %+.2f deg from the bearing (the start value was %+.2f; heading %.1f deg)", q.angleTrim, q.startResid, q.doneHeadingDeg);
        String speed = q.group >= 0 ? String.format(Locale.US, "pollen speed %.0f ticks/s (start %.0f %+.0f, the arc's one trim)", q.doneSpeed, groupBase[q.group], groupTrim[q.group])
                : String.format(Locale.US, "pollen speed %.0f ticks/s (start %.0f %+.0f trim)", q.doneSpeed, q.startSpeed, q.speedTrim);
        String nectar = q.kind == Kind.ARC ? "" : q.nectarSalvos == 0 ? " | NECTAR not tested" : String.format(Locale.US, " | NECTAR speed %.0f ticks/s (pollen %.0f %+.0f delta, assumed %+.0f), %d nectar salvo(s)", q.doneNectar, q.doneSpeed, q.nectarDelta, Mechanisms.NECTAR_SPEED_DELTA, q.nectarSalvos);
        return head + "GOOD: " + aim + ", " + speed + nectar + String.format(Locale.US, ", %d pollen salvo(s)%s, pose (%.1f, %.1f, %.1f deg)", q.salvos, q.salvos == 0 ? " (UNVERIFIED)" : "", pose.position.x, pose.position.y, pose.heading.toDegrees());
    }

    /** The tables for pasting, one line per cell and map. Angle map: {theta, distance, aim residual, pollen speed, status, salvos}. Speed map: {theta, distance, pollen speed, nectar speed, nectar delta, pollen salvos, nectar salvos}. */
    private List<String> tableLines() {
        List<String> out = new ArrayList<>();
        for (HiveTarget c : new HiveTarget[]{HiveTarget.BLUE_REAR, HiveTarget.BLUE_AUDIENCE}) {
            StringBuilder arc = new StringBuilder("ARC TABLE " + c + " (angle around the target deg, distance in, aim residual deg from the bearing, pollen speed ticks/s, status G good / S skipped / - not done, pollen salvos; x, y):");
            StringBuilder spd = new StringBuilder("SPEED TABLE " + c + " (angle around the target deg, distance in, pollen speed, nectar speed, nectar delta, pollen salvos, nectar salvos, status; x, y):");
            boolean anyArc = false, anySpeed = false;
            for (P q : list) {
                if (q.cell != c) continue;
                char s = q.status == ' ' ? '-' : q.status;
                if (q.kind == Kind.ARC) {
                    anyArc = true;
                    arc.append(String.format(Locale.US, " {%.1f, %.1f, %+.2f, %.0f, '%c', %d; %.1f, %.1f},", q.thetaDeg, q.distIn, q.angleTrim, q.status == 'G' ? q.doneSpeed : Double.NaN, s, q.salvos, q.x, q.y));
                } else {
                    anySpeed = true;
                    spd.append(String.format(Locale.US, " {%.1f, %.1f, %.0f, %.0f, %+.0f, %d, %d, '%c'; %.1f, %.1f},", q.thetaDeg, q.distIn, q.status == 'G' ? q.doneSpeed : Double.NaN, q.doneNectar, q.nectarDelta, q.salvos, q.nectarSalvos, s, q.x, q.y));
                }
            }
            if (anyArc) out.add(arc.toString());
            if (anySpeed) out.add(spd.toString());
        }
        return out;
    }
}
