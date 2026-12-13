package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.RunLog;

/**
 * Auton - Volts (user, 2026-12-13; built, NOT run): Supremo with its audience-cell partial salvo TUCKED IN clear of a partner rammed into the audience flower. The keep-out is an 18 x 18 in robot
 * centred 9 in from the flower centre (blue x 50.45 to 68.45, y 14.4 to 32.4); at Supremo's spot (56, 36) our corner reaches about 1 in into it. Volts launches from (V_AUD_X, V_AUD_Y) = (56, 44.3):
 * our nearest corner 1.0 in from the keep-out, aimed at the cell (the 2-D grid there blends the measured (55.8, 35.9) with two ESTIMATED points: 1437 ticks/s, aim correction -0.9 deg). The east
 * helper moves to (V_HELPER_X, V_HELPER_Y) = (36, 44) so the drive in keeps 1.0 in (0.7 from (36, 40)); the drive out to the swoop start keeps 1.0 in. Everything else is Supremo (its switches).
 * 2026-12-13 later (user): the spot 1 in more toward the loading zone, (56, 45.3) (about 2 in from the keep-out), and a FULL garden salvo there (V_FULL_AUD_SALVO): nothing is kept, so the
 * mixed salvo after the swoop assumes V_QP_ASSUMED_LOAD "NP" (quick pick on) or V_ASSUMED_LOAD "N" (the sensors check it). In the ZERO case nothing is kept for the rear cell either (an empty salvo).
 * 2026-12-13 later still (user): after the swoop the FULL blind pick (V_FULL_BLIND_PICK: Clover's seam ram, turn, press and slide into the garden corner, the return pass) in place of the
 * quick pick, the mixed salvo (assumed V_BP_ASSUMED_LOAD "NP", sensor-checked) as soon as it reaches the rear spot (the 15.4 s floor has passed), the Blue Wall flower and its salvo into the rear cell,
 * then the PARK (V_PARK_AFTER_FLOWER: no blind gather). Estimate: mixed salvo 17.0-18.5 s, flower salvo 24.4-25.9 s, parked about 28.5-29.
 * Picture: robot-logs/plots/flower-side/supremo_tucked_spot.png.
 */
@Autonomous(name = "Auton - Volts", group = "Auto")
public class AutonDuoVolts extends AutonDuoSupremo {

    @Override
    protected String autoName() {
        return "Auton - Volts";
    }

    @Override
    protected double audLaunchX() {
        logOnce();
        return DuoAutos.V_AUD_X;
    }

    @Override
    protected double audLaunchY() {
        return DuoAutos.V_AUD_Y;
    }

    @Override
    protected double helperX() {
        return DuoAutos.V_HELPER_X;
    }

    @Override
    protected double helperY() {
        return DuoAutos.V_HELPER_Y;
    }

    @Override
    protected boolean fullAudienceSalvo() {
        return DuoAutos.V_FULL_AUD_SALVO;
    }

    @Override
    protected String mixedAssumedLoad() {
        if (!DuoAutos.V_FULL_AUD_SALVO) return super.mixedAssumedLoad();
        if (DuoAutos.V_FULL_BLIND_PICK) return DuoAutos.V_BP_ASSUMED_LOAD;
        return DuoAutos.S_QUICK_PICK ? DuoAutos.V_QP_ASSUMED_LOAD : DuoAutos.V_ASSUMED_LOAD;
    }

    @Override
    protected boolean fullBlindPick() {
        return DuoAutos.V_FULL_BLIND_PICK;
    }

    @Override
    protected boolean parkAfterFlower() {
        return DuoAutos.V_PARK_AFTER_FLOWER;
    }

    private void logOnce() {
        RunLog.event(String.format(java.util.Locale.US, "AUTO VOLTS: Supremo with the audience spot tucked in at (%.1f, %.1f) and the helper at (%.1f, %.1f) (blue frame), clear of a partner in the audience flower; %s",
                DuoAutos.V_AUD_X, DuoAutos.V_AUD_Y, DuoAutos.V_HELPER_X, DuoAutos.V_HELPER_Y, DuoAutos.V_FULL_AUD_SALVO ? "a FULL garden salvo there (nothing kept), the mixed salvo assumed " + mixedAssumedLoad() : "the partial as Supremo") + (DuoAutos.V_FULL_BLIND_PICK ? "; the FULL blind pick after the swoop" : "") + (DuoAutos.V_PARK_AFTER_FLOWER ? "; the park after the flower salvo" : ""));
    }
}
