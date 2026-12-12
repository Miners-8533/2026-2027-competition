package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * The per-element speed record and the boost windows of one salvo, from the arm's angle (2026-12-06; used by {@link MixedSalvo} and by the one-sweep salvos of {@link Mechanisms}).
 * The element k (0 = first out) is predicted to leave at {@link MixedSalvo#predictedExitDeg}; the boost values and the windows are the statics of MixedSalvo (BOOST_*, MEAS_*).
 * It only sets the flywheel's boost ({@link Flywheel#setBoost}), which does something only in the SEEDED BAND control law. Under the SEEDED_V2 law (2026-12-10, {@link LaunchLaw}; built, not run)
 * it runs a {@link BoostPulser} instead: a full-power pulse per element from its predicted exit, sized from the measured loss; the salvo's elements line gets a PULSES segment.
 */
public class ElementTracker {
    private final Flywheel fly;
    private List<FlywheelPosition.Element> order = new ArrayList<>();
    private double[] pre = new double[0], low = new double[0], target = new double[0];
    private boolean[] set = new boolean[0], closed = new boolean[0];
    private boolean active = false;
    // the per-element EXIT lines (2026-12-10, launch consistency study; logging only): one line as the arm passes each element's predicted exit
    private boolean[] crossed = new boolean[0];
    private double lastExitT = Double.NaN;
    private Supplier<String> context = null;
    private String label = "SALVO";
    private final BoostPulser pulser;
    private boolean pulsing = false;   // this record runs the V2 pulses (the flywheel was in SEEDED_V2 at begin)

    /** Extra text for the EXIT lines (the arm speed, battery, heading: what the owner knows), or null. */
    public void setExitContext(Supplier<String> context) {
        this.context = context;
    }

    /** The name in the EXIT lines ("SALVO", "MIXED SALVO"). */
    public void setLabel(String label) {
        this.label = label;
    }

    public ElementTracker(Flywheel fly) {
        this.fly = fly;
        this.pulser = new BoostPulser(fly);
    }

    public boolean isActive() {
        return active;
    }

    private boolean drives = true;   // this record sets the flywheel's boost / pulses; false = it only logs (an opmode that runs its own boost, or a law without one)

    /** Starts a record for this load (first out first) that drives the boost. */
    public void begin(List<FlywheelPosition.Element> load) {
        begin(load, true);
    }

    /** Starts a record for this load (first out first); drivesBoost false = the per-element lines only, the flywheel's boost and pulses are left alone (2026-12-10: the one-sweep record runs in every law). */
    public void begin(List<FlywheelPosition.Element> load, boolean drivesBoost) {
        drives = drivesBoost;
        order = new ArrayList<>(load);
        int n = order.size();
        pre = new double[n];
        low = new double[n];
        target = new double[n];
        set = new boolean[n];
        closed = new boolean[n];
        crossed = new boolean[n];
        lastExitT = Double.NaN;
        active = n > 0;
        pulsing = active && drives && fly.isSeededV2();
        if (pulsing) {
            double[] exits = new double[n];
            boolean[] nec = new boolean[n], skip = new boolean[n];
            for (int k = 0; k < n; k++) {
                exits[k] = MixedSalvo.predictedExitDeg(order, k);
                nec[k] = order.get(k) == FlywheelPosition.Element.NECTAR;
                skip[k] = !MixedSalvo.BOOST_BEFORE_DOWN_STEP && nec[k] && k + 1 < n && order.get(k + 1) == FlywheelPosition.Element.POLLEN;   // a nectar followed by a pollen: no pulse (the target steps down)
            }
            if (Flywheel.V2_PULSE_FRESH_VOLTS) {
                double before = fly.getBatteryVolts();
                double fresh = RunLog.readBatteryNow();
                fly.setPulseVolts(fresh);
                RunLog.event(String.format(Locale.US, "PULSE VOLTS fresh %.2f V at the salvo start (the once-a-second reading %.2f V)", fresh, before));
            } else {
                fly.setPulseVolts(Double.NaN);
            }
            pulser.begin(exits, nec, skip);
        }
    }

    /** Call every loop while the arm moves: angle = degrees past the HOLD the salvo counts from. boostAllowed false (a WAIT) keeps the boost off. */
    public void update(double angleDeg, double pollenSpeed, double nectarSpeed, boolean boostAllowed) {
        if (!active || Double.isNaN(angleDeg)) return;
        double vel = fly.getVelocity(), filt = fly.getFilteredVelocity();
        boolean boostOn = false, boostNectar = false;
        double margin = Double.NaN;
        for (int k = 0; k < order.size(); k++) {
            double e = MixedSalvo.predictedExitDeg(order, k);
            boolean nectar = order.get(k) == FlywheelPosition.Element.NECTAR;
            target[k] = nectar ? nectarSpeed : pollenSpeed;
            if (!set[k] && angleDeg >= e - MixedSalvo.MEAS_PRE_DEG) {
                set[k] = true;
                pre[k] = filt;
                low[k] = vel;
            }
            if (!crossed[k] && angleDeg >= e) {
                crossed[k] = true;
                double t = RunLog.seconds();
                String ctx = context == null ? null : context.get();
                RunLog.event(String.format(Locale.US, "%s EXIT %d %c at the predicted %.0f deg (arm %.1f): flywheel raw %.0f, filtered %.0f, target %.0f (%+.0f raw), read %.0f ms before this line, %s since the last exit%s",
                        label, k + 1, nectar ? 'N' : 'P', e, angleDeg, vel, filt, target[k], vel - target[k], fly.getReadAgeMs(),
                        Double.isNaN(lastExitT) ? "first" : String.format(Locale.US, "%.3f s", t - lastExitT), ctx == null ? "" : " | " + ctx));
                lastExitT = t;
            }
            if (set[k] && !closed[k]) {
                low[k] = Math.min(low[k], vel);
                if (angleDeg >= e + MixedSalvo.MEAS_POST_DEG) closed[k] = true;
            }
            double before = nectar ? MixedSalvo.BOOST_PRE_NECTAR_DEG : MixedSalvo.BOOST_PRE_POLLEN_DEG;
            double after = nectar ? MixedSalvo.BOOST_POST_NECTAR_DEG : MixedSalvo.BOOST_POST_POLLEN_DEG;
            if (!MixedSalvo.BOOST_BEFORE_DOWN_STEP && nectar && k + 1 < order.size() && order.get(k + 1) == FlywheelPosition.Element.POLLEN) continue;   // a nectar followed by a pollen: no boost
            if (angleDeg >= e - before && angleDeg <= e + after) {
                boostOn = true;
                boostNectar |= nectar;
                double m = nectar ? MixedSalvo.BOOST_MARGIN_NECTAR : MixedSalvo.BOOST_MARGIN_POLLEN;
                if (Double.isNaN(margin) || m > margin) margin = m;
            }
        }
        if (!drives) return;
        if (pulsing) {
            fly.setBoost(false);
            pulser.update(angleDeg, MixedSalvo.BOOST_ENABLED && boostAllowed);
            return;
        }
        boolean boost = MixedSalvo.BOOST_ENABLED && boostAllowed && boostOn;
        fly.setBoostMargin(boost ? margin : Double.NaN);
        fly.setBoostKind(boostNectar);
        fly.setBoost(boost);
    }

    /** Ends the record: boost off and one log line (nothing is logged if no element was reached and the record is empty). */
    public void finish(String what) {
        if (!active) return;
        active = false;
        if (drives) {
            fly.setBoost(false);
            fly.setBoostMargin(Double.NaN);
        }
        String pulses = null;
        if (pulsing) {
            pulser.end();
            pulses = pulser.summary();
            pulsing = false;
        }
        StringBuilder b = new StringBuilder();
        for (int k = 0; k < order.size(); k++) {
            b.append(String.format(Locale.US, "%s%d %c: %s", k > 0 ? "   " : "", k + 1, order.get(k) == FlywheelPosition.Element.NECTAR ? 'N' : 'P',
                    set[k] ? String.format(Locale.US, "met %.0f (%+.0f of target %.0f), dip %.0f", pre[k], pre[k] - target[k], target[k], pre[k] - low[k]) : "not reached"));
        }
        RunLog.event(what + " elements (speed met, against the target of its type; dip = met less the lowest speed to " + String.format(Locale.US, "%.0f", MixedSalvo.MEAS_POST_DEG)
                + " deg after the exit; control " + fly.getControlMode() + ", boost " + (!drives ? "not driven here" : MixedSalvo.BOOST_ENABLED ? (pulses != null ? "V2 pulses" : "on") : "off") + "): " + b
                + (pulses == null ? "" : " | PULSES " + pulses + String.format(Locale.US, " | V2 trim %+.3f, averaged error %+.1f", fly.getV2Trim(), fly.getV2AvgError())));
    }

    /** Ends the record without a log line (boost off). */
    public void abort() {
        active = false;
        if (drives) {
            fly.setBoost(false);
            fly.setBoostMargin(Double.NaN);
        }
        if (pulsing) {
            pulser.end();
            pulsing = false;
        }
    }
}
