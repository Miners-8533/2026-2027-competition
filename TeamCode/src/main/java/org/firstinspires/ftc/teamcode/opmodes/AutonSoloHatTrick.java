package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * AUTON - SOLO HAT TRICK (2026-12-08, the user's design; built, NOT run): three tips with no partner (the partner only stays out of the way).
 *
 *   1. Solo's preload into the first cell (blue rear): tip 1.
 *   2. Solo's garden, QUICKER: the squaring at the walls is replaced by a straight push on into the corner (AutonSolo.quickGarden(), at most HT_GARDEN_PUSH_SEC).
 *   3. Solo's garden salvo and audience flower salvo into the second cell (blue audience) from (56, 36): tip 2, so the first cell is up again.
 *   4. The SEAM: four pollen in a line along the center tile seam (x = 0) from our alliance wall inward; front to the wall, pressed on it; launch from the rear launch spot (-48, 36) into the first cell.
 *   5. The alliance-wall flower (Solo's final gather); launch from the rear launch spot into the first cell: tip 3.
 *   6. The park is tried last (through (-20, 44) to (22, 55.1) at 30 deg); the user expects it rarely to fit.
 *
 * Every number is AutonSolo's (the HT_ values for the new part), so a Solo change before the audience flower salvo changes this auto too. See AutonSolo's HT_ parameters for the details.
 */
@Disabled   // hidden from the Driver Station since 2026-12-11 (user: only Solo, Daryl and Supremo shown); remove this line and the import to use it again
@Autonomous(name = "Auton - Solo Hat Trick", group = "Auto")
public class AutonSoloHatTrick extends AutonSolo {

    @Override
    protected String autoName() {
        return "Auton - Solo Hat Trick";
    }

    @Override
    protected boolean hatTrickFinish() {
        return true;
    }

    @Override
    protected boolean quickGarden() {
        return true;
    }

    /** The Hat Trick keeps its quick garden: the garden slide is Solo's only for now (2026-12-08, user). */
    @Override
    protected boolean slideGarden() {
        return false;
    }
}
