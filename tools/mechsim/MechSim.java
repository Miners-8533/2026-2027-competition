import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.math.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.ElementCounter;
import org.firstinspires.ftc.teamcode.subsystems.FeedWheel;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPosition;
import org.firstinspires.ftc.teamcode.subsystems.HiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.Mechanisms;
import org.firstinspires.ftc.teamcode.subsystems.Pusher;
import org.firstinspires.ftc.teamcode.util.RunLog;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * The PC test of the mechanisms (tools/mechsim, specs/tools.md): the REAL Mechanisms, Pusher, Flywheel, Intake, Ramp and ElementCounter (the robot's own source, compiled with the real FTC SDK jars on the PC)
 * on FAKE hardware, driven by a script, on SIMULATED time (the ElapsedTime and Clock stubs). It writes a TRACE of what the code did: every log event with its time, and every few loops one row of the
 * coordinator's sample columns and one of what was sent to the hardware. A trace that is kept as the GOLDEN one is the record of today's behavior; after a refactor `check` runs the same scenarios and says
 * where a trace differs. A difference is a change of behavior: fix the edit, or say the change was meant and `record` the new golden trace.
 *
 *   list      run &lt;scenario&gt;   print the trace
 *   check [scenario] [--structural]   compare with the golden trace(s): SAME, VALUES (the same decisions, other values or timings) or DECISIONS DIFFER; exit code 1 unless SAME (--structural accepts VALUES)
 *   record [scenario] --note "why"   write the golden trace again (only when a change of behavior is MEANT); the reason and how far the trace moved go to golden/CHANGES.md
 *
 * THE PLANT is deliberately simple and deterministic: the pusher turns at a fixed speed per unit of power above a dead band, the flywheel follows the power map of the 2026-12-05 power run with a lag,
 * the elements ride a track whose four sensors read the empty baseline or a pollen/nectar colour. It has to be good enough that the code goes through its states without a fault, not to be the robot.
 */
public class MechSim {

    static final double DT = 0.040;               // the loop time of the TeleOp (40 to 45 ms in the 2026-12 logs)
    static final int ROW_EVERY = 5;               // a sample row every this many loops (0.2 s)

    // ------------------------------------------------------------------------------------------------ fake devices

    /** A motor with an encoder: the plant moves it in {@link Rig#physics}. */
    static final class Motor implements InvocationHandler {
        final String name;
        double power = 0.0, ticks = 0.0, vel = 0.0, amps = 0.0;
        DcMotor.RunMode mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        DcMotorEx proxy;

        Motor(String name) {
            this.name = name;
            proxy = (DcMotorEx) Proxy.newProxyInstance(MechSim.class.getClassLoader(), new Class<?>[]{DcMotorEx.class}, this);
        }

        @Override
        public Object invoke(Object p, Method m, Object[] a) {
            switch (m.getName()) {
                case "setPower": power = (Double) a[0]; return null;
                case "getPower": return power;
                case "getCurrentPosition": return (int) Math.round(ticks);
                case "getVelocity": return vel;
                case "getCurrent": return amps;
                case "setMode": mode = (DcMotor.RunMode) a[0]; if (mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER) ticks = 0.0; return null;
                case "getMode": return mode;
                case "toString": return "Motor(" + name + ")";
                case "hashCode": return System.identityHashCode(p);
                case "equals": return p == a[0];
                default: return defaultFor(m.getReturnType());
            }
        }
    }

    static final class ServoDev implements InvocationHandler {
        double position = Double.NaN;
        Servo proxy;

        ServoDev() {
            proxy = (Servo) Proxy.newProxyInstance(MechSim.class.getClassLoader(), new Class<?>[]{Servo.class}, this);
        }

        @Override
        public Object invoke(Object p, Method m, Object[] a) {
            switch (m.getName()) {
                case "setPosition": position = (Double) a[0]; return null;
                case "getPosition": return Double.isNaN(position) ? 0.0 : position;
                case "hashCode": return System.identityHashCode(p);
                case "equals": return p == a[0];
                default: return defaultFor(m.getReturnType());
            }
        }
    }

    static final class CrServo implements InvocationHandler {
        double power = 0.0;
        CRServo proxy;

        CrServo() {
            proxy = (CRServo) Proxy.newProxyInstance(MechSim.class.getClassLoader(), new Class<?>[]{CRServo.class}, this);
        }

        @Override
        public Object invoke(Object p, Method m, Object[] a) {
            switch (m.getName()) {
                case "setPower": power = (Double) a[0]; return null;
                case "getPower": return power;
                case "hashCode": return System.identityHashCode(p);
                case "equals": return p == a[0];
                default: return defaultFor(m.getReturnType());
            }
        }
    }

    static final class Beam implements InvocationHandler {
        boolean blocked = false;
        DigitalChannel proxy;

        Beam() {
            proxy = (DigitalChannel) Proxy.newProxyInstance(MechSim.class.getClassLoader(), new Class<?>[]{DigitalChannel.class}, this);
        }

        @Override
        public Object invoke(Object p, Method m, Object[] a) {
            switch (m.getName()) {
                case "getState": return !blocked;   // BeamBreak.BLOCKED_IS_HIGH is false: a broken beam reads LOW
                case "getConnectionInfo": return "fake";
                case "hashCode": return System.identityHashCode(p);
                case "equals": return p == a[0];
                default: return defaultFor(m.getReturnType());
            }
        }
    }

    /** A track colour sensor (colour and distance in one object, as the REV Color Sensor V3 is). */
    static final class Sensor implements InvocationHandler {
        double r, g, b, alpha, distCm;
        Object proxy;

        Sensor() {
            proxy = Proxy.newProxyInstance(MechSim.class.getClassLoader(), new Class<?>[]{NormalizedColorSensor.class, DistanceSensor.class}, this);
        }

        @Override
        public Object invoke(Object p, Method m, Object[] a) {
            switch (m.getName()) {
                case "getNormalizedColors": {
                    NormalizedRGBA c = new NormalizedRGBA();
                    c.red = (float) (r * alpha);
                    c.green = (float) (g * alpha);
                    c.blue = (float) (b * alpha);
                    c.alpha = (float) alpha;
                    return c;
                }
                case "getDistance": return ((DistanceUnit) a[0]).fromUnit(DistanceUnit.CM, distCm);
                case "hashCode": return System.identityHashCode(p);
                case "equals": return p == a[0];
                default: return defaultFor(m.getReturnType());
            }
        }
    }

    static Object defaultFor(Class<?> t) {
        if (t == boolean.class) return false;
        if (t == int.class) return 0;
        if (t == long.class) return 0L;
        if (t == double.class) return 0.0;
        if (t == float.class) return 0.0f;
        if (t == short.class) return (short) 0;
        if (t == byte.class) return (byte) 0;
        if (t == char.class) return (char) 0;
        return null;
    }

    // ------------------------------------------------------------------------------------------------ the track

    enum Kind { POLLEN, NECTAR }

    /** One element: enters at time {@code enter}, rides to the sensor index {@code rest} (0 = CS1 ... 3 = CS4) at {@link #SPEED} sensors per second and stays there until it is launched. */
    static final class Element {
        final double enter;
        final Kind kind;
        final int rest;
        boolean gone = false;

        Element(double enter, Kind kind, int rest) {
            this.enter = enter;
            this.kind = kind;
            this.rest = rest;
        }

        static final double SPEED = 4.0;

        /** Position in sensor units: -1 = at the entrance, 0 = under CS1 ... 3 = under CS4. */
        double position(double t) {
            if (t < enter) return Double.NaN;
            return Math.min(rest, -1.0 + (t - enter) * SPEED);
        }
    }

    // ------------------------------------------------------------------------------------------------ the rig

    static final class Rig {
        final HardwareMap hw = new HardwareMap();
        final Motor intake = new Motor("intake"), fly = new Motor("fly_motor_enc"), gate = new Motor("gate");
        final ServoDev left = new ServoDev(), right = new ServoDev(), flyPos = new ServoDev();
        final CrServo feed = new CrServo();
        final Beam beam = new Beam();
        final Sensor[] sensors = {new Sensor(), new Sensor(), new Sensor(), new Sensor()};
        final List<Element> elements = new ArrayList<>();
        final double[][] baseShares;
        final double[] baseAlpha, baseDist;
        Mechanisms mech;
        Pose2d pose = new Pose2d(56.0, 36.0, Math.toRadians(135.0));
        double t = 0.0;
        int loop = 0;
        /** The arm cannot go forward until this time (a scenario's jam). */
        double gateJammedUntil = -1.0;
        final List<String> trace = new ArrayList<>();

        Rig() {
            try {
                baseShares = (double[][]) field(ElementCounter.class, "BASE_SHARES");
                baseAlpha = (double[]) field(ElementCounter.class, "BASE_ALPHA");
                baseDist = (double[]) field(ElementCounter.class, "BASE_DIST");
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
            hw.put("intake", intake.proxy);
            hw.put("fly_motor_enc", fly.proxy);
            hw.put("gate", gate.proxy);
            hw.put("depolLeft", left.proxy);
            hw.put("depolRight", right.proxy);
            hw.put(FlywheelPosition.SERVO_NAME, flyPos.proxy);
            hw.put(FeedWheel.DEVICE_NAME, feed.proxy);
            hw.put("beamBreak", beam.proxy);
            for (int i = 0; i < 4; i++) hw.put(ElementCounter.NAMES[i], sensors[i].proxy);
            readSensors();
        }

        static Object field(Class<?> c, String name) throws ReflectiveOperationException {
            Field f = c.getDeclaredField(name);
            f.setAccessible(true);
            return f.get(null);
        }

        /** The mechanisms as the competition TeleOp sets them up (TeleOpCompetition lines 336 to 477, 2026-12-07): same calls, same order. */
        void buildLikeTeleOp(boolean blue) {
            try {   // the PC run is the competition robot's chassis profile: the stub Settings answers with its first hub id
                Field ids = org.firstinspires.ftc.teamcode.drive.ChassisProfile.class.getDeclaredField("hubIds");
                ids.setAccessible(true);
                android.provider.Settings.Secure.id = ((List<?>) ids.get(org.firstinspires.ftc.teamcode.drive.ChassisProfile.ROBOT_1)).get(0).toString();
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException(e);
            }
            mech = Mechanisms.fromHardware(hw, Pusher.Reference.CONTINUE, false);
            mech.stowRampAtStart();
            mech.holdFlywheelPollenAtStart();
            mech.setOpenCell(blue ? HiveTarget.BLUE_REAR : HiveTarget.RED_AUDIENCE);
            mech.setBlueAlliance(blue);
            mech.setAutoTarget(true);
            mech.setEntryFullActionsAllowed(false);   // TeleOpCompetition.FULL_AUTO
            mech.setIntakeAlwaysOn(true);
            mech.setBeamThreadAllowed(false);         // the thread reads the wall clock: left out of the PC test
            mech.setFullFlagLogAllowed(true);
            mech.setLoadKeeperAllowed(true);
            mech.setMixedSalvoAllowed(true);
            mech.setSeededBandAllowed(true);
            mech.setAutoStopAfterSalvo(false);
            mech.setSpinRequested(true);
            mech.setLaunchGrid(true, "TeleOp - Competition at Start");
        }

        /** The arm's angle past the HOLD, unwrapped, degrees (the plant's own: the zero is where the pusher started). */
        double armDeg() {
            return Pusher.ENCODER_SIGN * gate.ticks * 360.0 / Pusher.TICKS_PER_REV;
        }

        void readSensors() {
            double arm = ((armDeg() % 360.0) + 360.0) % 360.0;
            for (int i = 0; i < 4; i++) {
                Sensor s = sensors[i];
                s.r = baseShares[i][0];
                s.g = baseShares[i][1];
                s.b = baseShares[i][2];
                s.alpha = baseAlpha[i];
                s.distCm = baseDist[i];
                for (Element e : elements) {
                    if (e.gone) continue;
                    double p = e.position(t);
                    if (Double.isNaN(p) || Math.abs(p - i) > 0.45) continue;
                    if (e.kind == Kind.POLLEN) {   // the median pollen read of each sensor in the TeleOps of 2026-12-08 (TR lines; colour shift 0.16 / 0.17 / 0.12 / 0.21 from the empty baselines)
                        double[][] pollen = {{0.267, 0.493, 0.240}, {0.289, 0.480, 0.231}, {0.280, 0.476, 0.243}, {0.291, 0.530, 0.175}};
                        s.r = pollen[i][0]; s.g = pollen[i][1]; s.b = pollen[i][2];
                    } else {
                        s.r = 0.40; s.g = 0.30; s.b = 0.30;
                    }
                    s.alpha = baseAlpha[i] * 1.8;
                    s.distCm = baseDist[i] * 0.6;
                    if (i == 3 && e.kind == Kind.POLLEN) {   // CS4's alpha and distance as logged (TR 4 P ... 193 2.41)
                        s.alpha = 0.193; s.distCm = 2.41;
                    }
                }
            }
            if (Math.abs(arm - 326.7) <= 16.5) {   // CS4 sees the pusher arm over 33 deg (the 2026-11-19 reading: rgb 0.21 / 0.42 / 0.37 at 2.5 to 3.0 cm)
                Sensor s = sensors[3];
                s.r = 0.215; s.g = 0.415; s.b = 0.370; s.alpha = 0.30; s.distCm = 2.75;
            }
        }

        /** The plant: the motors move, the elements ride, the sensors and the beam read what is there. */
        void physics() {
            // the pusher: a fixed speed per unit of power above a dead band (320 deg/s at 0.30 power, the 2026-11 sweep), the encoder sign of the robot
            double p = gate.power, dead = 0.04;
            double degPerSec = Math.abs(p) > dead ? Math.signum(p) * (Math.abs(p) - dead) * (320.0 / (0.30 - dead)) : 0.0;
            boolean jammed = t < gateJammedUntil && p > dead;   // a jam: the arm cannot go forward (a pollen across its path); backward it is free
            if (jammed) degPerSec = 0.0;
            gate.vel = Pusher.ENCODER_SIGN * degPerSec * Pusher.TICKS_PER_REV / 360.0;
            gate.ticks += gate.vel * DT;
            gate.amps = jammed ? 3.0 : Math.abs(p) * 4.0;   // a stalled motor draws well over JAM_AMPS (1.2)
            // the flywheel: the power map of the 2026-12-05 run (235.2 ticks/s per volt above 1.56 V), first order, 0.5 s
            double volts = RunLog.volts;
            double target = Math.max(0.0, 235.2 * (Math.max(0.0, fly.power) * volts - 1.56));
            fly.vel += (target - fly.vel) * (1.0 - Math.exp(-DT / 0.5));
            fly.ticks += fly.vel * DT;
            fly.amps = Math.abs(fly.power) * 6.0;
            intake.amps = Math.abs(intake.power) * 2.0;
            // elements leave when the arm has swept them past the exit: the launch moves a 360 deg arm (the pusher's angle past HOLD)
            // (the first scenario launches by the code's own salvo; elements are removed when a salvo is done, see Scenario.afterSalvo)
            readSensors();
            beam.blocked = false;
            for (Element e : elements) {
                if (e.gone) continue;
                double pos = e.position(t);
                if (!Double.isNaN(pos) && pos < 0.0) beam.blocked = true;
            }
        }

        void step() {
            ElapsedTime.now = t;
            physics();
            mech.update(pose);
            if (loop % ROW_EVERY == 0) {
                trace.add(String.format(Locale.US, "R,%.3f,%s", t, mech.sampleRow()));
                trace.add(String.format(Locale.US, "H,%.3f,intake %.2f  fly %.2f (%.0f t/s)  gate %.2f (%.1f deg)  ramp %.2f/%.2f  fly_pos %.2f  feed %.2f  beam %s  elements %s", t, intake.power, fly.power, fly.vel, gate.power,
                        armDeg(), left.position, right.position, flyPos.position, feed.power, beam.blocked ? "BLOCKED" : "clear", elementText()));
            }
            loop++;
            t += DT;
        }

        String elementText() {
            StringBuilder s = new StringBuilder();
            for (Element e : elements) {
                double p = e.position(t);
                if (e.gone) s.append('x');
                else if (Double.isNaN(p)) s.append('_');
                else s.append(e.kind == Kind.POLLEN ? 'P' : 'N').append(String.format(Locale.US, "%.1f", p));
                s.append(' ');
            }
            return s.toString().trim();
        }
    }

    // ------------------------------------------------------------------------------------------------ the scenarios

    interface Scenario {
        String name();

        String about();

        /** Called every loop before the mechanisms update: the script (driver presses, elements entering). Returns false when the run is over. */
        boolean script(Rig r);
    }

    /** Four pollen enter one by one and ride to their places; the driver then asks for a launch; the code's own salvo runs; the run ends when it is done (or after 40 s). */
    static final class LoadFourAndFire implements Scenario {
        boolean fired = false;
        double doneAt = -1.0;

        public String name() { return "load4-fire"; }

        public String about() { return "four pollen enter one by one, the driver asks for a launch (blue rear cell, from the Solo spot), the salvo runs; 40 s at most"; }

        public boolean script(Rig r) {
            if (r.loop == 0) {
                r.elements.add(new Element(3.0, Kind.POLLEN, 3));
                r.elements.add(new Element(4.5, Kind.POLLEN, 2));
                r.elements.add(new Element(6.0, Kind.POLLEN, 1));
                r.elements.add(new Element(7.5, Kind.POLLEN, 0));
            }
            if (!fired && r.t >= 12.0) {
                fired = true;
                RunLog.event("SCRIPT driver presses launch");
                r.mech.requestLaunch();
            }
            if (fired && doneAt < 0.0) {
                for (String l : RunLog.LINES) if (l.contains("SALVO done")) doneAt = r.t;
                if (doneAt >= 0.0) for (Element e : r.elements) e.gone = true;   // the salvo has launched them all
            }
            if (doneAt >= 0.0 && r.t - doneAt > 3.0) return false;   // three more seconds: the counter and the intake settle
            return r.t < 40.0;
        }
    }

    /**
     * The common shape of the scenarios that follow: elements enter one by one (a spec of {enter time, kind, resting sensor}), the driver (the script) does one thing at {@code actAt}, and the run ends a few
     * seconds after the code says {@code doneText} in an event (the elements are then taken off the track: the salvo launched them). {@link #each} is called every loop for what a scenario does besides.
     */
    abstract static class Loaded implements Scenario {
        private final String name, about, doneText;
        private final double actAt, tail, maxT;
        private final Object[][] load;
        private boolean acted = false;
        private double doneAt = -1.0;

        Loaded(String name, String about, Object[][] load, double actAt, String doneText, double tail, double maxT) {
            this.name = name;
            this.about = about;
            this.load = load;
            this.actAt = actAt;
            this.doneText = doneText;
            this.tail = tail;
            this.maxT = maxT;
        }

        /** The driver's action, once, at {@code actAt}. */
        abstract void act(Rig r);

        /** Called every loop (the plant's jam, for instance). */
        void each(Rig r) {
        }

        public String name() { return name; }

        public String about() { return about; }

        public boolean script(Rig r) {
            if (r.loop == 0) for (Object[] e : load) r.elements.add(new Element((Double) e[0], (Kind) e[1], (Integer) e[2]));
            if (!acted && r.t >= actAt) {
                acted = true;
                act(r);
            }
            each(r);
            if (acted && doneAt < 0.0) {
                for (String l : RunLog.LINES) if (l.contains(doneText)) doneAt = r.t;
                if (doneAt >= 0.0) for (Element e : r.elements) e.gone = true;   // launched
            }
            if (doneAt >= 0.0 && r.t - doneAt > tail) return false;
            return r.t < maxT;
        }
    }

    static final Kind P = Kind.POLLEN, N = Kind.NECTAR;

    /** Pollen, nectar, pollen, pollen: the track reads a mixed load and the driver's launch becomes a salvo element by element (MixedSalvo). */
    static final class MixedLoadFire extends Loaded {
        MixedLoadFire() {
            super("mixed-fire", "pollen, nectar, pollen, pollen enter one by one (the track reads a mixed load), the driver asks for a launch: the mixed salvo, element by element; 45 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, N, 2}, {6.0, P, 1}, {7.5, P, 0}}, 12.0, "SALVO done", 3.0, 45.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch");
            r.mech.requestLaunch();
        }
    }

    /** As load4-fire, but the arm cannot go forward for 0.8 s once it is 200 deg past the HOLD, in the salvo: the jam resolution (back off, run up again). */
    static final class JamInSalvo extends Loaded {
        private boolean jammed = false;

        JamInSalvo() {
            super("jam-salvo", "four pollen, a launch; the arm is blocked for 0.8 s at about 200 deg past the HOLD, 60 deg into the sweep from the pre-ready angle (a pollen across its path): the automatic jam resolution; 45 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, P, 2}, {6.0, P, 1}, {7.5, P, 0}}, 12.0, "SALVO done", 3.0, 45.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch");
            r.mech.requestLaunch();
        }

        void each(Rig r) {
            if (!jammed && r.t > 12.0 && r.armDeg() >= 200.0 && r.armDeg() < 300.0) {
                jammed = true;
                r.gateJammedUntil = r.t + 0.8;
                RunLog.event("SCRIPT the arm is blocked for 0.8 s at " + String.format(Locale.US, "%.0f", r.armDeg()) + " deg");
            }
        }
    }

    /** The operator's EJECT (gamepad 2 LB + A): one full sweep at the nectar position and speed, empties a track the robot cannot read as a launchable load (here a pollen, a nectar and a pollen). */
    static final class EjectLoad extends Loaded {
        EjectLoad() {
            super("eject", "pollen, nectar, pollen enter; the operator ejects: one full sweep at the nectar servo position and speed; 45 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, N, 2}, {6.0, P, 1}}, 10.0, "SALVO done", 3.0, 45.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT operator presses eject");
            r.mech.requestEject();
        }
    }

    /**
     * Four pollen, as load4-fire, but the arm's move to the ready angle carries the stack forward so that CS1 reads empty there (the TeleOp of 2026-12-08 02:27: the robot then said 3 held and LAUNCHED 3).
     * The fourth pollen is only hidden from CS1 (the plant has no positions between the sensors): the launch should still be a load of 4 (Mechanisms.CARRY_LOAD_AT_READY, 2026-12-08).
     */
    static final class ReadyCarry extends Loaded {
        private boolean hidden = false;

        ReadyCarry() {
            super("ready-carry", "four pollen; the move to the ready angle leaves CS1 empty (the stack carried forward), the driver asks for a launch: the load held before the move is launched and counted (4); 45 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, P, 2}, {6.0, P, 1}, {7.5, P, 0}}, 12.0, "SALVO done", 3.0, 45.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch");
            r.mech.requestLaunch();
        }

        void each(Rig r) {
            if (!hidden) for (String l : RunLog.LINES) if (l.contains("PRE-READY move done")) {
                hidden = true;
                for (Element e : r.elements) if (e.rest == 0) e.gone = true;
                RunLog.event("SCRIPT the ready move carried the last pollen past CS1: CS1 reads empty");
                break;
            }
        }
    }

    /** Two pollen (not full, so no pre-ready move): the driver's launch starts from the HOLD; the pollen-only fast launch and its fast approach to four pollen's ready angle (2026-12-09). */
    static final class TwoPollenFire extends Loaded {
        TwoPollenFire() {
            super("load2-fire", "two pollen enter (not full: the arm stays at the HOLD), the driver asks for a launch: pollen-only fast launch, the fast approach to 85 deg, then the sweep; 40 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, P, 2}}, 10.0, "SALVO done", 3.0, 40.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch");
            r.mech.requestLaunch();
        }
    }

    /**
     * The launch pressed before the aim lock is ALIGNED (2026-12-09, TeleOpCompetition.LAUNCH_READIES_WHILE_ALIGNING): two pollen, the driver's press queues the launch with the start held (the pollen-only flag fixes
     * the load at once), a nectar enters 0.4 s later, the load is fixed again (the flag's veto, the gate, a mixed salvo or the nectar sweep), the lock aligns 1.2 s after the press and the salvo starts.
     */
    static final class HeldForAim extends Loaded {
        boolean released = false;

        HeldForAim() {
            super("held-aim", "two pollen; the driver presses launch before the lock is ALIGNED (start held), a nectar enters 0.4 s later, the lock aligns at 1.2 s: the load is fixed again and the salvo starts at ALIGNED; 40 s at most",
                    new Object[][]{{3.0, P, 3}, {4.5, P, 2}, {10.4, N, 1}}, 10.0, "SALVO done", 3.0, 40.0);
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch, the lock is not ALIGNED yet");
            r.mech.requestLaunchHeld();
        }

        @Override
        void each(Rig r) {
            if (!released && r.t >= 11.2) {
                released = true;
                RunLog.event("SCRIPT the lock is ALIGNED");
                r.mech.releaseLaunchStart("aligned after 1.20 s");
            }
        }
    }

    /**
     * AIM-WAIT APPROACH (2026-12-09): four pollen on a full track, the driver presses launch before the lock is ALIGNED, the lock aligns at alignAt (or the launch is
     * dropped at dropAt). Early: the arm is still on its way to 85 and goes straight on into the salvo; late: it waits at 85 and the salvo starts from there; dropped: it goes back to the HOLD.
     */
    static final class AimApproach extends Loaded {
        final double alignAt, dropAt;
        boolean done = false;

        AimApproach(String name, String about, double alignAt, double dropAt) {
            super(name, about, new Object[][]{{3.0, P, 3}, {4.5, P, 2}, {6.0, P, 1}, {7.5, P, 0}}, 10.0, dropAt > 0 ? "AIM-WAIT APPROACH return" : "SALVO done", 3.0, 40.0);
            this.alignAt = alignAt;
            this.dropAt = dropAt;
        }

        void act(Rig r) {
            RunLog.event("SCRIPT driver presses launch, the lock is not ALIGNED yet");
            r.mech.requestLaunchHeld();
        }

        @Override
        void each(Rig r) {
            if (done) return;
            if (alignAt > 0 && r.t >= alignAt) {
                done = true;
                RunLog.event("SCRIPT the lock is ALIGNED");
                r.mech.releaseLaunchStart(String.format(java.util.Locale.US, "aligned after %.2f s", alignAt - 10.0));
            } else if (dropAt > 0 && r.t >= dropAt) {
                done = true;
                RunLog.event("SCRIPT the lock is released before ALIGNED");
                r.mech.cancelHeldLaunch("the driver released the lock");
            }
        }
    }

    static List<Scenario> scenarios() {
        return Arrays.<Scenario>asList(new LoadFourAndFire(), new MixedLoadFire(), new JamInSalvo(), new EjectLoad(), new ReadyCarry(), new TwoPollenFire(), new HeldForAim(),
                new AimApproach("aim-early", "four pollen, launch pressed before ALIGNED, aligned 0.12 s later: the arm, still on its way to 85 deg, goes straight on into the salvo; 40 s at most", 10.12, -1.0),
                new AimApproach("aim-late", "four pollen, launch pressed before ALIGNED, aligned 0.6 s later: the arm waits at 85 deg and the salvo starts from there; 40 s at most", 10.6, -1.0),
                new AimApproach("aim-drop", "four pollen, launch pressed before ALIGNED, the lock released at 0.7 s: the launch is dropped and the arm goes back to the HOLD; 40 s at most", -1.0, 10.7));
    }

    // ------------------------------------------------------------------------------------------------ run, record, check

    /** Runs one scenario from a clean state and returns its trace. */
    static List<String> run(Scenario s) {
        RunLog.clear();
        ElapsedTime.now = 0.0;
        Rig r = new Rig();
        r.buildLikeTeleOp(true);
        int events = 0;
        List<String> out = new ArrayList<>();
        out.add("# MechSim trace of '" + s.name() + "': " + s.about());
        out.add("# R rows: " + Mechanisms.SAMPLE_COLUMNS);
        while (s.script(r)) {
            r.step();
            // events are interleaved in time order: the ones this loop wrote go out before the next loop's rows
            while (events < RunLog.LINES.size()) r.trace.add(RunLog.LINES.get(events++));
            if (r.loop > 5000) break;
        }
        while (events < RunLog.LINES.size()) r.trace.add(RunLog.LINES.get(events++));
        out.addAll(r.trace);
        return out;
    }

    static Path goldenPath(Scenario s) {
        return Paths.get("tools", "mechsim", "golden", s.name() + ".trace");
    }

    static final Path CHANGES = Paths.get("tools", "mechsim", "golden", "CHANGES.md");

    /**
     * The STRUCTURAL form of a trace: the decisions without the values. The event lines only (not the R and H rows, the TR read lines, the TRACK RAW and COUNTER EMPTY health lines), each without its time and with
     * every number replaced by #. Two traces with the same structural form made the same decisions in the same order; they may differ in the values (a tuned speed or power, a timing). A different structural form is
     * a different decision: an event that appeared, vanished or moved.
     */
    static List<String> structural(List<String> trace) {
        List<String> out = new ArrayList<>();
        for (String l : trace) {
            if (!l.startsWith("E,")) continue;
            int second = l.indexOf(',', 2);
            if (second < 0) continue;
            String text = l.substring(second + 1);
            if (text.startsWith("TR ") || text.startsWith("TRACK RAW") || text.startsWith("COUNTER EMPTY")) continue;
            out.add(text.replaceAll("-?\\d+(\\.\\d+)?", "#"));
        }
        return out;
    }

    /** A line diff by the longest common subsequence: lines only in a (golden) are "-", only in b (now) "+". */
    static List<String> lineDiff(List<String> a, List<String> b) {
        int n = a.size(), m = b.size();
        int[][] lcs = new int[n + 1][m + 1];
        for (int i = n - 1; i >= 0; i--)
            for (int j = m - 1; j >= 0; j--)
                lcs[i][j] = a.get(i).equals(b.get(j)) ? lcs[i + 1][j + 1] + 1 : Math.max(lcs[i + 1][j], lcs[i][j + 1]);
        List<String> out = new ArrayList<>();
        int i = 0, j = 0;
        while (i < n || j < m) {
            if (i < n && j < m && a.get(i).equals(b.get(j))) {
                i++;
                j++;
            } else if (j < m && (i == n || lcs[i][j + 1] >= lcs[i + 1][j])) {
                out.add("+ " + b.get(j++));
            } else {
                out.add("- " + a.get(i++));
            }
        }
        return out;
    }

    static int exactDiffs(List<String> gold, List<String> now) {
        int diffs = 0;
        for (int i = 0; i < Math.max(now.size(), gold.size()); i++) {
            String a = i < gold.size() ? gold.get(i) : "(none)", b = i < now.size() ? now.get(i) : "(none)";
            if (!a.equals(b)) diffs++;
        }
        return diffs;
    }

    public static void main(String[] args) throws IOException {
        String mode = args.length > 0 ? args[0] : "list";
        String only = null, note = null;
        boolean structuralOnly = false;
        for (int k = 1; k < args.length; k++) {
            if (args[k].equals("--structural")) structuralOnly = true;
            else if (args[k].equals("--note") && k + 1 < args.length) note = args[++k];
            else if (only == null) only = args[k];
        }
        List<Scenario> all = scenarios();
        int bad = 0;
        for (Scenario s : all) {
            if (only != null && !s.name().equals(only)) continue;
            switch (mode) {
                case "list":
                    System.out.println(s.name() + ": " + s.about());
                    break;
                case "run":
                    for (String l : run(s)) System.out.println(l);
                    break;
                case "record": {
                    List<String> t = run(s);
                    Path g = goldenPath(s);
                    String change;
                    String why = note;
                    if (Files.exists(g)) {
                        if (why == null || why.trim().isEmpty()) {
                            System.out.println("NOT RECORDED " + s.name() + ": a golden trace exists, so say why it changes: record " + s.name() + " --note \"what changed and why\"");
                            bad++;
                            break;
                        }
                        List<String> old = Files.readAllLines(g, StandardCharsets.UTF_8);
                        int exact = exactDiffs(old, t), struct = lineDiff(structural(old), structural(t)).size();
                        if (exact == 0) {
                            System.out.println("UNCHANGED " + s.name() + ": the new trace equals the golden one, nothing to record");
                            break;
                        }
                        change = String.format(Locale.US, "%d lines differ from the previous trace; the decisions: %s", exact, struct == 0 ? "the same, only values and timings moved" : struct + " event lines differ");
                    } else {
                        why = why == null ? "first recording" : why;
                        change = "first recording, " + t.size() + " lines";
                    }
                    Files.createDirectories(g.getParent());
                    Files.write(g, t, StandardCharsets.UTF_8);
                    String entry = "- " + java.time.LocalDate.now() + " | " + s.name() + " | " + why.trim() + " | " + change + "\n";
                    if (!Files.exists(CHANGES)) {
                        Files.write(CHANGES, ("# Changes to the golden traces\n\nOne line each time a golden trace was recorded again: the date, the scenario, the reason given, and how far the new trace is from the old one"
                                + " (exact lines, and the decisions without their values). The diff of the `.trace` file in the same commit shows the rest.\n\n").getBytes(StandardCharsets.UTF_8));
                    }
                    Files.write(CHANGES, entry.getBytes(StandardCharsets.UTF_8), java.nio.file.StandardOpenOption.APPEND);
                    System.out.println("recorded " + g + " (" + t.size() + " lines): " + change);
                    break;
                }
                case "check": {
                    List<String> now = run(s);
                    Path g = goldenPath(s);
                    if (!Files.exists(g)) {
                        System.out.println("NO GOLDEN TRACE for " + s.name() + " (record it first)");
                        bad++;
                        break;
                    }
                    List<String> gold = Files.readAllLines(g, StandardCharsets.UTF_8);
                    int exact = exactDiffs(gold, now);
                    List<String> sd = lineDiff(structural(gold), structural(now));
                    if (exact == 0) {
                        System.out.println("SAME    " + s.name());
                        break;
                    }
                    if (sd.isEmpty()) {
                        System.out.println("VALUES  " + s.name() + ": the same decisions in the same order, " + exact + " lines differ in values or timing" + (structuralOnly ? " (accepted: --structural)" : ""));
                        int shown = 0;
                        for (int i = 0; i < Math.max(now.size(), gold.size()) && shown < 4; i++) {
                            String a = i < gold.size() ? gold.get(i) : "(none)", b = i < now.size() ? now.get(i) : "(none)";
                            if (!a.equals(b)) {
                                System.out.println("  line " + (i + 1) + "\n    golden: " + a + "\n    now:    " + b);
                                shown++;
                            }
                        }
                        if (!structuralOnly) bad++;
                    } else {
                        System.out.println("DECISIONS DIFFER " + s.name() + ": " + sd.size() + " event lines appeared, vanished or moved (numbers shown as #; - golden only, + now only):");
                        for (int i = 0; i < Math.min(sd.size(), 14); i++) System.out.println("  " + sd.get(i));
                        if (sd.size() > 14) System.out.println("  ... " + (sd.size() - 14) + " more");
                        System.out.println("  (" + exact + " lines differ in all, values and timings included)");
                        bad++;
                    }
                    break;
                }
                default:
                    System.out.println("modes: list | run <scenario> | record [scenario] --note \"why\" | check [scenario] [--structural]");
            }
        }
        if (bad > 0) System.exit(1);
    }
}
