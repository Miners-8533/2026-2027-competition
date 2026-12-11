package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.List;
import java.util.Locale;

/**
 * Keeps a MIXED load of pollen and nectar in order on the track, for the competition TeleOp (written 2026-12-05, ported from the Mixed Salvo Test; in the TeleOp from the 20:13 run that evening, hub clock). Three jobs, all from the track sensors CS1 to CS4 (CS5 is not used):
 *
 * 1. NECTAR WAIT POSITION. A nectar firmly seen (a sensor reads red or blue nectar for NECTAR_WAIT_CONFIRM_SEC, OTHER does not count) moves the arm NECTAR_WAIT_DEG (30) forward of the HOLD so the track is longer and the last element is
 *    not forced out into the intake. The arm goes back to the HOLD when the track reads empty again. The move starts from the HOLD or from up to NECTAR_WAIT_BEYOND_DEG past the wait angle; an arm pushed more than NECTAR_WAIT_DRIFT_DEG off it goes back.
 * 2. TRACK FULL BY WIDTH. The track holds arc length, not four elements (four pollen 230 deg, one nectar and three pollen 257, two nectars and two pollen 285: over the 270 below, so it reads as full with three elements; the intent is that every order of 2 + 2 works, and the orders with a nectar last do, specs/load.md section 2): when the load the sensors read plus one more pollen would pass
 *    TRACK_CAPACITY_DEG (270, a first guess) the intake is stopped ({@link #isWidthFull}). Since 2026-12-07 the owner gives the answer instead (Mechanisms.FULL_BY_FIT, the one rule for full, with the same capacity); isWidthFull is what is used with that switch off.
 * 3. AUTO CLEAR of a fourth element that does not fit (three nectars and another element, or two nectars with a pollen last, as the sensors read it): the feed wheel runs backward with the intake stopped for CLEAR_WHEEL_BACK_SEC, the wheel
 *    stops and the intake runs out CLEAR_INTAKE_OUT_SEC, then the wheel runs forward again. One try per load. The other elements stay for the launch.
 *
 * The owner (Mechanisms) calls {@link #update} every loop with what the robot is doing and applies {@link #intakeOverride} and {@link #feedWheelOverride}; this class only moves the arm (position moves) when nothing else is.
 */
@Config
public class LoadKeeper {
    public static boolean ENABLED = true;
    public static boolean NECTAR_WAIT_ENABLED = true;
    public static double NECTAR_WAIT_DEG = 30.0;
    /** The arm within this many degrees of the wait angle counts as waiting. */
    public static double NECTAR_WAIT_TOL_DEG = 3.0;
    public static double NECTAR_WAIT_DRIFT_DEG = 10.0;
    public static double NECTAR_WAIT_BEYOND_DEG = 20.0;
    public static double NECTAR_WAIT_CONFIRM_SEC = 0.2;

    public static boolean CAPACITY_STOP_ENABLED = true;
    public static double TRACK_CAPACITY_DEG = 270.0;
    /**
     * TEMPORARY TEST (2026-12-08, user; built, NOT run): allow a load of TWO NECTARS AND TWO POLLEN WITH A POLLEN LAST (NNPP, NPNP, PNNP, first out first), to see on the robot whether they launch in the competition
     * TeleOp. Two things change while this is true: two nectars and one pollen (any order) are NOT full ({@link #fitsNoMore}), so the intake keeps running for a fourth; and two nectars with a pollen fourth is
     * not a problem load ({@link #isProblemLoad}), so the auto clear does not push that pollen back out. Two and two are 285 deg against the 270 capacity; in the Mixed Salvo Test PNNP failed three times and
     * NNPP passed once (MixedSalvoTest.TRACK_CAPACITY_DEG). A fourth NECTAR after two nectars and a pollen is still a problem load and is cleared. False: as before (full at two nectars and a pollen, the
     * pollen fourth cleared).
     */
    public static boolean ALLOW_TWO_NECTARS_LAST_POLLEN = true;

    public static boolean AUTO_CLEAR_ENABLED = true;
    public static double AUTO_CLEAR_HOLD_SEC = 0.5;
    public static double CLEAR_WHEEL_BACK_SEC = 2.0;
    public static double CLEAR_INTAKE_OUT_SEC = 0.10;
    public static double CLEAR_SETTLE_SEC = 0.5;

    private enum Clear { NONE, WHEEL_BACK, INTAKE_OUT, SETTLE }

    private final ElapsedTime clock = new ElapsedTime(), waitClock = new ElapsedTime(), clearClock = new ElapsedTime(), problemClock = new ElapsedTime();
    private boolean waitMoving = false, weWait = false, waitToHold = false, beyondLogged = false, widthFull = false, widthLogged = false, triedClear = false, triedLogged = false, problemOn = false;
    private double nectarSince = Double.NaN;
    private Clear clear = Clear.NONE;
    private String status = "off";

    /** True while the track is full by width: the intake stops. */
    public boolean isWidthFull() {
        return widthFull;
    }

    /** True while the arm is being moved to or from the wait position by this class. */
    public boolean isArmBusy() {
        return waitMoving;
    }

    public boolean isClearing() {
        return clear != Clear.NONE;
    }

    /** True while the arm rests at the nectar wait position (set by this class). */
    public boolean isWaiting() {
        return weWait && !waitMoving;
    }

    public String getStatus() {
        return status;
    }

    /** The intake mode this class wants now (OFF or OUT during a clear), or null for no opinion. */
    public Intake.Mode intakeOverride() {
        switch (clear) {
            case WHEEL_BACK: case SETTLE: return Intake.Mode.OFF;
            case INTAKE_OUT: return Intake.Mode.OUT;
            default: return null;
        }
    }

    /** The feed wheel's signed power (negative = away from the hold) this class wants now, or NaN for no opinion (the wheel runs as the intake says). */
    public double feedWheelOverride() {
        switch (clear) {
            case WHEEL_BACK: return -FeedWheel.POWER;
            case INTAKE_OUT: return 0.0;
            default: return Double.NaN;
        }
    }

    /** A salvo starts: the arm is going away from the wait position, and the next load gets a new try at a clear. */
    public void onLaunch() {
        weWait = false;
        waitMoving = false;
        nectarSince = Double.NaN;
        triedClear = false;
        triedLogged = false;
        problemOn = false;
        clear = Clear.NONE;
    }

    /** The arm was moved by something else (a check, a re-home, a reject, a lock): the wait is forgotten. */
    public void onArmTaken(String why) {
        if (waitMoving || weWait || clear != Clear.NONE) RunLog.event("LOAD KEEPER: " + why + "; the nectar wait position and any clear are dropped");
        weWait = false;
        waitMoving = false;
        waitToHold = false;
        clear = Clear.NONE;
        nectarSince = Double.NaN;
    }

    /** THE RULE FOR FULL (specs/load.md): one more pollen would not fit. Anything that is not an N counts as a pollen, the narrower element; a pusher arm is left out. */
    public static boolean fitsNoMore(String letters) {
        if (letters == null) return false;
        if (ALLOW_TWO_NECTARS_LAST_POLLEN && isTwoNectarsOnePollen(letters)) return false;   // TEMPORARY TEST: room for a pollen fourth
        double held = widthOfLetters(letters);
        return held > 0.0 && held + MixedSalvo.W_POLLEN_DEG > TRACK_CAPACITY_DEG;
    }

    /** The owner's answer to "is the robot full" and the load it judged (Mechanisms.FULL_BY_FIT), set every loop; null = this class works it out from the steady sensor reading, as before 2026-12-07. */
    private Boolean ownerFull = null;
    private String ownerLetters = "";

    public void setOwnerFull(Boolean full, String letters) {
        ownerFull = full;
        ownerLetters = letters == null ? "" : letters;
    }

    /** The arc of a load string: N a nectar, anything else (P, ?) a pollen; the arm (A) is not an element. */
    public static double widthOfLetters(String letters) {
        double w = 0.0;
        for (int i = 0; i < letters.length(); i++) {
            char c = letters.charAt(i);
            if (c == 'A') continue;
            w += c == 'N' ? MixedSalvo.W_NECTAR_DEG : MixedSalvo.W_POLLEN_DEG;
        }
        return w;
    }

    /** A load of four that does not fit (three or more nectars, or two nectars with the fourth not a nectar), as the sensors read it (first out first); a pusher arm in it is not judged. */
    public static boolean isProblemLoad(String letters) {
        if (letters.length() != 4 || letters.indexOf('A') >= 0) return false;
        int n = 0;
        for (int i = 0; i < letters.length(); i++) if (letters.charAt(i) == 'N') n++;
        return n >= 3 || (n == 2 && letters.charAt(3) != 'N' && !ALLOW_TWO_NECTARS_LAST_POLLEN);
    }

    /** Three elements, two of them nectars (the rest counts as a pollen); a pusher arm in it is not judged. */
    private static boolean isTwoNectarsOnePollen(String letters) {
        if (letters.length() != 3 || letters.indexOf('A') >= 0) return false;
        int n = 0;
        for (int i = 0; i < letters.length(); i++) if (letters.charAt(i) == 'N') n++;
        return n == 2;
    }

    /** The LoadTracker's verdict on nectar (null = no tracker: the instant sensor reading is used). Set by the owner every loop. */
    private Boolean trackerNectar = null;

    public void setTrackerNectar(Boolean trackerHasNectar) {
        trackerNectar = trackerHasNectar;
    }

    /**
     * One call per loop.
     *
     * @param counter  the track sensors
     * @param pusher   the arm
     * @param steady   the load string the sensors have read steadily (ElementCounter.sensedLetters, first out first)
     * @param idle     no launch queued, no salvo, reject, manual outtake, calibration, counter override or lock: the robot is free to wait and to clear
     * @param armFree  no pusher check running or pending, no re-home
     */
    public void update(ElementCounter counter, Pusher pusher, String steady, boolean idle, boolean armFree) {
        if (!ENABLED || counter == null || pusher == null || !counter.isValid() || !pusher.isCalibrated()) {
            status = "off";
            widthFull = false;
            if (clear != Clear.NONE) clear = Clear.NONE;
            return;
        }
        double now = clock.seconds();
        String judged = ownerFull != null ? ownerLetters : steady;
        double held = widthOfLetters(judged);
        widthFull = CAPACITY_STOP_ENABLED && (ownerFull != null ? ownerFull : fitsNoMore(steady));
        if (widthFull && !widthLogged) {
            widthLogged = true;
            RunLog.event(String.format(Locale.US, "TRACK FULL BY WIDTH: the held elements take %.0f deg (load %s) and one more pollen (%.1f) would pass the capacity %.0f: the intake stops", held, judged, MixedSalvo.W_POLLEN_DEG, TRACK_CAPACITY_DEG));
        }
        if (!widthFull) widthLogged = false;
        if (steady.length() < 4) {
            triedClear = false;
            triedLogged = false;
        }

        // a clear in progress
        if (clear != Clear.NONE) {
            if (!idle) {
                RunLog.event("CLEAR 4TH dropped: the robot is busy again (" + clear + ")");
                clear = Clear.NONE;
                status = "clear dropped";
                return;
            }
            switch (clear) {
                case WHEEL_BACK:
                    if (clearClock.seconds() >= CLEAR_WHEEL_BACK_SEC) {
                        clear = Clear.INTAKE_OUT;
                        clearClock.reset();
                        RunLog.event(String.format(Locale.US, "CLEAR 4TH step 2: the wheel stops, the intake runs out %.2f s (stack %s)", CLEAR_INTAKE_OUT_SEC, counter.slotsCompact()));
                    }
                    break;
                case INTAKE_OUT:
                    if (clearClock.seconds() >= CLEAR_INTAKE_OUT_SEC) {
                        clear = Clear.SETTLE;
                        clearClock.reset();
                        RunLog.event("CLEAR 4TH step 3: the intake stops, the wheel runs forward again");
                    }
                    break;
                default:
                    if (clearClock.seconds() >= CLEAR_SETTLE_SEC) {
                        clear = Clear.NONE;
                        RunLog.event(String.format(Locale.US, "CLEAR 4TH done: the fourth is held back (stack %s, sensors read %s, count %d, CS1 %s); the rest wait for the launch", counter.slotsCompact(), counter.sensedLetters(), counter.count(), counter.slot(0)));
                    }
                    break;
            }
            status = "clearing: " + clear;
            return;
        }

        // the arm's wait position
        boolean armOk = idle && armFree && pusher.isStopped() && !pusher.isStalled() && !pusher.isGaveUp();
        boolean nectar = trackerNectar != null ? trackerNectar : counter.hasNectar();
        if (!nectar) nectarSince = Double.NaN;
        else if (Double.isNaN(nectarSince)) nectarSince = now;
        boolean firm = nectar && now - nectarSince >= NECTAR_WAIT_CONFIRM_SEC;
        double nowDeg = pusher.getAnglePastHoldDeg();
        List<FlywheelPosition.Element> load = MixedSalvo.fromLetters(steady);
        double waitDeg = load.isEmpty() ? NECTAR_WAIT_DEG : Math.min(NECTAR_WAIT_DEG, MixedSalvo.launchReadyDeg(load));

        if (waitMoving) {
            if (!pusher.isPositionMoveActive()) {
                waitMoving = false;
                if (waitToHold) {
                    waitToHold = false;
                    weWait = false;
                    RunLog.event(String.format(Locale.US, "NECTAR WAIT left: the arm is %.1f deg past the HOLD (%s)", pusher.getAnglePastHoldDeg(), pusher.getLastResult()));
                } else {
                    weWait = true;
                    RunLog.event(String.format(Locale.US, "NECTAR WAIT reached: the arm is %.1f deg past the HOLD (%s), the stack %s", pusher.getAnglePastHoldDeg(), pusher.getLastResult(), counter.slotsCompact()));
                }
            } else if (!idle) {
                // a launch or a reject is queued: that move finishes (the launch waits for the arm to stop), nothing new starts
            }
            status = waitToHold ? "returning to HOLD" : "moving to the wait position";
            return;
        }

        if (NECTAR_WAIT_ENABLED && armOk) {
            if (firm && !weWait && Math.abs(nowDeg - waitDeg) <= NECTAR_WAIT_TOL_DEG) {
                weWait = true;
                RunLog.event(String.format(Locale.US, "NECTAR WAIT: the track sensors read nectar (%s): the arm already rests at %.1f deg past the HOLD (wait angle %.0f), no move", counter.slotsCompact(), nowDeg, waitDeg));
            } else if (firm && !weWait && nowDeg > waitDeg + NECTAR_WAIT_BEYOND_DEG) {
                if (!beyondLogged) {
                    beyondLogged = true;
                    RunLog.event(String.format(Locale.US, "NECTAR WAIT NOT POSSIBLE: the arm rests at %.1f deg past the HOLD, beyond the wait angle %.0f", nowDeg, waitDeg));
                }
            } else if (firm && !weWait && nowDeg >= Math.min(0.0, Pusher.HOLD_REST_OFFSET_DEG) - NECTAR_WAIT_TOL_DEG) {
                beyondLogged = false;
                RunLog.event(String.format(Locale.US, "NECTAR WAIT: the track sensors read nectar (%s, load %s): the arm goes from %.1f to %.0f deg past the HOLD (NECTAR_WAIT_DEG %.0f, the load's launch-ready angle %.0f)", counter.slotsCompact(), steady.isEmpty() ? "-" : steady, nowDeg, waitDeg,
                        NECTAR_WAIT_DEG, MixedSalvo.launchReadyDeg(load)));
                pusher.startPositionMove(pusher.getNearestHoldTicks() + waitDeg * Pusher.TICKS_PER_REV / 360.0);
                waitMoving = true;
                waitClock.reset();
                status = "moving to the wait position";
                return;
            } else if (weWait && firm && Math.abs(nowDeg - waitDeg) > NECTAR_WAIT_DRIFT_DEG && waitClock.seconds() > 1.0) {
                waitClock.reset();
                RunLog.event(String.format(Locale.US, "NECTAR WAIT: the arm has left the wait position (%.1f deg past the HOLD, wait angle %.0f): it goes back", nowDeg, waitDeg));
                pusher.startPositionMove(pusher.getNearestHoldTicks() + waitDeg * Pusher.TICKS_PER_REV / 360.0);
                waitMoving = true;
                return;
            }
            if (weWait && !nectar && steady.isEmpty() && counter.count() == 0) {
                RunLog.event("NECTAR WAIT over: no nectar is sensed and the track reads empty: the arm goes back to the HOLD");
                pusher.startPositionMove(pusher.getNearestRestTicks());
                waitMoving = true;
                waitToHold = true;
                status = "returning to HOLD";
                return;
            }
        }

        // the automatic clear of a fourth element that does not fit
        boolean problem = AUTO_CLEAR_ENABLED && idle && armOk && isProblemLoad(steady) && (trackerNectar != null || counter.sensedLetters().equals(steady));
        if (!problem) {
            problemOn = false;
        } else {
            if (!problemOn) {
                problemOn = true;
                problemClock.reset();
            }
            if (problemClock.seconds() >= AUTO_CLEAR_HOLD_SEC) {
                if (triedClear) {
                    if (!triedLogged) {
                        triedLogged = true;
                        RunLog.event(String.format(Locale.US, "AUTO CLEAR: the sensors still read the problem load %s after one clear; not trying again by itself", steady));
                    }
                } else {
                    RunLog.event(String.format(Locale.US, "AUTO CLEAR 4TH: the steady load %s (stack %s, count %d) does not fit and has read the same for %.1f s: feed wheel backward %.1f s with the intake stopped, then the intake out %.2f s, then the wheel forward again; the rest stay for the launch",
                            steady, counter.slotsCompact(), counter.count(), AUTO_CLEAR_HOLD_SEC, CLEAR_WHEEL_BACK_SEC, CLEAR_INTAKE_OUT_SEC));
                    triedClear = true;
                    clear = Clear.WHEEL_BACK;
                    clearClock.reset();
                    problemOn = false;
                }
            }
        }
        status = weWait ? "waiting at " + String.format(Locale.US, "%.0f deg", NECTAR_WAIT_DEG) : widthFull ? "full by width" : "idle";
    }
}
