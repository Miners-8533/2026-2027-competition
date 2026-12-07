package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.util.RunLog;

import java.util.Locale;

/**
 * The CS1 FULL FLAG of the Intake Count Study (2026-12-04 hypothesis, the user), as a class of its own so the Mixed Salvo Test logs it the same way (written 2026-12-05; in the Mixed Salvo Test runs of that evening and night): with the feed wheel running, CS1's slot reading an
 * element (not the pusher arm) for DWELL_SEC without one clear reading in between means the track is FULL. Three flags are kept and logged side by side so they can be compared with the truth afterwards:
 * RAW (CS1 alone), GATED (CS1 and every sensor in GATE_MASK also read an element for the dwell: the wheel can fool CS1 alone, 2026-12-05) and CONF (CS1 only, the dwell starts at the first pollen / red / blue read of the stretch).
 * The truth is NOT passed in: the labels of a hand-labelled test come a long time after the elements, so a flag is judged per load by {@link #judgeLoad}, which the opmode calls with the number of labels when it launches.
 * Every stretch in which CS1 read an element is logged (CS1 OCCUPIED, CS1 CLEAR with its length), and each flag going up or down with the clock. Nothing acts on the flag. The values below start as the study's.
 */
public final class Cs1FullFlag {
    /** CS1 must read an element for this many seconds, without a clear reading, before a flag goes up. */
    public static double DWELL_SEC = 1.0;
    /** The sensors that must also read an element for the GATED flag: a bit per sensor, 1 = CS1, 2 = CS2, 4 = CS3, 8 = CS4. 12 = CS3 and CS4. */
    public static int GATE_MASK = 12;

    private boolean occ = false, raw = false, gated = false, conf = false, gateOk = true, rejectedLogged = false, stretchColoured = false, ignoringPrev = false;
    private double occSince = Double.NaN, gateSince = Double.NaN, confSince = Double.NaN, lastT = Double.NaN, stretchStart = Double.NaN;
    private int lastReads = -1, episodes = 0;
    // since the last launch (one load)
    private boolean loadRaw = false, loadGated = false, loadConf = false;
    private double loadRawT = Double.NaN, loadGatedT = Double.NaN, loadConfT = Double.NaN;
    private int loadStretches = 0, loadRejected = 0;
    // totals
    private int loads = 0, fullLoads = 0, fullSeen = 0, fullMissed = 0, notFullLoads = 0, falseUp = 0, rawFalse = 0, confFalse = 0, rawSeen = 0, confSeen = 0;

    /** The flags going up and down are logged with this clock (the opmode's seconds since Start, the same clock as the label lines). */
    public boolean isGated() {
        return gated;
    }

    public boolean isRaw() {
        return raw;
    }

    public boolean isConf() {
        return conf;
    }

    public boolean isOccupied() {
        return occ;
    }

    public boolean gateOpen() {
        return gateOk;
    }

    /** The log columns: occupied, raw, gated, conf (1 / 0). */
    public String columns() {
        return (occ ? 1 : 0) + "," + (raw ? 1 : 0) + "," + (gated ? 1 : 0) + "," + (conf ? 1 : 0);
    }

    /**
     * One call per loop.
     *
     * @param t        the opmode clock, seconds
     * @param reads    the counter's read count of CS1 (changes when CS1 has a new reading)
     * @param slot     CS1's classification
     * @param gate     every sensor in GATE_MASK reads an element (not the arm)
     * @param ignoring true while a salvo runs, the arm moves or just after (CS1 is not judged then)
     */
    public void update(double t, int reads, ElementCounter.Slot slot, boolean gate, boolean ignoring) {
        gateOk = gate;
        double dt = Double.isNaN(lastT) ? 0.0 : t - lastT;
        lastT = t;
        if (ignoring) {
            if (occ) endStretch(t, "a salvo began or has just ended");
            lastReads = reads;
            ignoringPrev = true;
            return;
        }
        ignoringPrev = false;
        if (reads != lastReads) {
            lastReads = reads;
            boolean now = slot != ElementCounter.Slot.EMPTY && slot != ElementCounter.Slot.PUSHER_ARM;
            if (now && !occ) {
                occ = true;
                occSince = t;
                rejectedLogged = false;
                gateSince = Double.NaN;
                confSince = Double.NaN;
                stretchColoured = false;
                episodes++;
                loadStretches++;
                RunLog.event(String.format(Locale.US, "CS1 OCCUPIED #%d at clock %.3f s: slot %s", episodes, t, slot));
            } else if (!now && occ) {
                endStretch(t, "CS1 read clear");
            }
        }
        if (occ && Double.isNaN(confSince) && (slot == ElementCounter.Slot.POLLEN || slot == ElementCounter.Slot.RED_NECTAR || slot == ElementCounter.Slot.BLUE_NECTAR)) {
            confSince = t;
            stretchColoured = true;
        }
        if (occ && !conf && !Double.isNaN(confSince) && t - confSince >= DWELL_SEC) {
            conf = true;
            if (!loadConf) {
                loadConf = true;
                loadConfT = t;
            }
            RunLog.event(String.format(Locale.US, "CS1 FULL CONF on at clock %.3f s (the first colour read of the stretch was %.1f s ago)", t, t - confSince));
        }
        if (occ && !raw && t - occSince >= DWELL_SEC) {
            raw = true;
            if (!loadRaw) {
                loadRaw = true;
                loadRawT = t;
            }
            RunLog.event(String.format(Locale.US, "CS1 FULL RAW on at clock %.3f s: CS1 alone for %.1f s, the gate %s (GATE_MASK %d)", t, t - occSince, gateOk ? "open" : "CLOSED", GATE_MASK));
        }
        if (occ && gateOk) {
            if (Double.isNaN(gateSince)) gateSince = t;
        } else {
            gateSince = Double.NaN;
        }
        boolean ready = !Double.isNaN(gateSince) && t - gateSince >= DWELL_SEC;
        if (raw && !ready && !rejectedLogged && !gated) {
            rejectedLogged = true;
            loadRejected++;
            RunLog.event(String.format(Locale.US, "CS1 FULL REJECTED by the gate at clock %.3f s: CS1 has read an element for %.1f s but the sensors in mask %d do not agree", t, t - occSince, GATE_MASK));
        }
        if (occ && !gated && ready) {
            gated = true;
            if (!loadGated) {
                loadGated = true;
                loadGatedT = t;
            }
            RunLog.event(String.format(Locale.US, "CS1 FULL on at clock %.3f s (the flag with the gate): CS1 and the gate sensors for %.1f s", t, t - gateSince));
        }
    }

    private void endStretch(double t, String why) {
        double len = t - occSince;
        RunLog.event(String.format(Locale.US, "CS1 CLEAR #%d after %.2f s (%s): raw %s, gated %s, conf %s", episodes, len, why, raw ? "WAS UP" : "never up", gated ? "WAS UP" : "never up", conf ? "WAS UP" : "never up"));
        if (gated) RunLog.event(String.format(Locale.US, "CS1 FULL off at clock %.3f s (%s)", t, why));
        raw = false;
        gated = false;
        conf = false;
        gateSince = Double.NaN;
        confSince = Double.NaN;
        occ = false;
    }

    /**
     * A launch begins with this many labelled elements (the load): judges the flags of this load, logs the verdicts and starts the next load. A full load is ElementCounter.CAPACITY labels. A flag that went up with a smaller load is a FALSE full; a full load
     * whose flag never went up was MISSED. The flags are judged for the whole stretch since the last launch, not at the moment of each press, because the labels come late.
     */
    public void judgeLoad(double t, int labels) {
        judge(t, labels >= ElementCounter.CAPACITY, String.format(Locale.US, "labels %d of %d", labels, ElementCounter.CAPACITY));
    }

    /**
     * The same with "full" decided by the caller (2026-12-06, the competition TeleOp: there are no labels in a match, so the launched load's WIDTH says whether the track was full: three nectar, or two nectar and a pollen,
     * fill it with fewer than four elements, which a count of labels calls not full). what: the words for the log (the load and how full was decided).
     */
    public void judge(double t, boolean full, String what) {
        loads++;
        if (full) fullLoads++;
        else notFullLoads++;
        if (full) {
            if (loadGated) fullSeen++;
            else fullMissed++;
            if (loadRaw) rawSeen++;
            if (loadConf) confSeen++;
        } else {
            if (loadGated) falseUp++;
            if (loadRaw) rawFalse++;
            if (loadConf) confFalse++;
        }
        RunLog.event(String.format(Locale.US, "CS1 FULL CHECK at clock %.3f s: %s (%s); flags since the last launch: gated %s%s, raw %s%s, conf %s%s; %d CS1 stretches, %d rejected by the gate -> %s",
                t, what, full ? "FULL" : "not full", loadGated ? "UP" : "never up", at(loadGatedT), loadRaw ? "UP" : "never up", at(loadRawT), loadConf ? "UP" : "never up", at(loadConfT),
                loadStretches, loadRejected, full ? (loadGated ? "FULL SEEN" : "FULL MISSED") : (loadGated ? "FALSE FULL" : "correctly not full")));
        loadRaw = loadGated = loadConf = false;
        loadRawT = loadGatedT = loadConfT = Double.NaN;
        loadStretches = 0;
        loadRejected = 0;
    }

    private static String at(double t) {
        return Double.isNaN(t) ? "" : String.format(Locale.US, " (at %.1f s)", t);
    }

    /** A new load starts (the track is empty again): nothing from the salvo counts for the next load. */
    public void newLoad() {
        loadRaw = loadGated = loadConf = false;
        loadRawT = loadGatedT = loadConfT = Double.NaN;
        loadStretches = 0;
        loadRejected = 0;
    }

    public String summary() {
        return String.format(Locale.US, "%d loads (%d full, %d not full); gated flag: full seen %d, full missed %d, false up %d; raw flag: up with a full load %d, up falsely %d; conf flag: up with a full load %d, up falsely %d; %d CS1 stretches in all (gate mask %d, dwell %.1f s)",
                loads, fullLoads, notFullLoads, fullSeen, fullMissed, falseUp, rawSeen, rawFalse, confSeen, confFalse, episodes, GATE_MASK, DWELL_SEC);
    }
}
