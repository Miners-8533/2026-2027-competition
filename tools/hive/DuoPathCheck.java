import org.firstinspires.ftc.teamcode.drive.HiveRoute;
import org.firstinspires.ftc.teamcode.drive.HiveRoute.Params;
import org.firstinspires.ftc.teamcode.drive.HiveRoute.Rect;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks on a PC that the legs of the autos (Daryl, Blaser's Gambit, Solo, and from 2026-12-08 the Solo Hat Trick's new legs; blue frame, the defaults of DuoAutos and AutonSolo as they stood on 2026-12-07, the Hat Trick's of 2026-12-08) keep the robot's footprint
 * (17.48 x 13.70 in, the heading turning evenly along each leg) off the hive's support rails, and report the least clearance on each leg. Red is the same turned 180 deg, so blue is enough.
 * Exit code 0 = no leg touches a support (and no leg touches a flower stand it is not meant to touch).
 * Run with tools/hive/run-check.cmd. The numbers below are COPIES of the poses in AutonSolo, AutonDuoDaryl, AutonBlasersGambit and DuoAutos: change both together. The legs are listed auto by auto in main(),
 * 64 in all (Solo 14, Daryl 18 (the 2026-12-10 plan), Blaser's Gambit 14, Solo Hat Trick 9 legs of its own, the Pinpoint Drift Test 9 checks including its spin circle; Solo's garden is the slide since 2026-12-08). The six autos deleted 2026-12-07 (Garden Side, Flower Side, Primary, Cybugs, Boomerang, Triple Tip; tag autos-before-delete-2026-12-07) are no longer checked.
 *
 * Which clearance is checked against what: a leg is checked against the supports AND the four flower stands grown by 2 in (the stands are 5.8 x 4.8 in; the robot's planned path should keep 2 in off
 * them), except the legs that end in, or start at, a flower on purpose (the rams and the back-outs, and the Gambit's start next to the audience flower), which are checked against the supports only.
 * A leg passes when the least clearance is more than 0.5 in.
 *
 * KNOWN THIN MARGINS (2026-12-07): two legs fail that rule under the evenly turning heading and are listed with thinLeg() instead: Solo's and Daryl's first leg after the garden squaring, from the
 * squared pose at the Blue Wall to the helper point. The robot starts flush against the Blue Wall and turns 90 deg (Daryl, to 180) or 128 deg (Solo, to the aim heading) while it drives past the Blue
 * Wall flower's stand; with the heading turning evenly along the leg a front corner passes within 0.0 in of the stand grown by 2 in. A thinLeg() still fails when the robot's footprint comes within
 * 0.5 in of the REAL stand or of a support, so the 2 in of growth is what is given up, not the stand. Both legs are far from the supports (7.2 and 10.2 in). The even turn is the pessimistic model here: the
 * logged poses of the same legs (the Daryl runs of 2026-11-21 16:59 and 17:05, eight Solo runs of 2026-11-07 and 2026-11-21) show the robot turning within about the first 20 in of the leg and dropping
 * toward the hive at once (Daryl 17:05: heading 92 deg at x -63, 133 deg at x -57, 175 deg at x -46, y 43.6 in at x -26.7, against 52.9 in on the straight line), and their least clearance to the real stand was 11.0 to 14.2 in
 * (a throwaway script of 2026-12-07 over the 'S' rows, the Pinpoint's own pose at 0.1 s). This check does not read logs; the numbers above are why the two legs are accepted. Before 2026-12-07 this file
 * avoided the Daryl leg by starting it from an assumed pose 24 in on with the turn already done ("turned 90 -> 180 in the first 25 in"); that assumption is gone and the real leg is checked instead.
 */
public class DuoPathCheck {

    static final double DEPTH = 17.48, WIDTH = 13.70, FROM_BACK = 7.598;
    /** The field half-width the autos use (FieldGeometry.HALF_IN). */
    static final double HALF = 71.0;
    static int fails = 0, thin = 0, legs = 0;

    /**
     * The launch spots' aim headings, from the 2-D launch grid (LaunchGridMap.lookup: the bearing to the cell plus the grid's residual at the spot), as on 2026-12-07: the audience cell at (56, 36) is
     * -146.02 + 3.94 = -142.09 deg, the rear cell at (-55.6, 26.2) is -21.53 + 5.45 = -16.08 deg. The audience-cell data are still the 2026-11-18 table: when LaunchGridData is regenerated with the audience
     * cell mirrored from the rear cell (specs/aiming.md), look the two numbers up again (the legs are not sensitive to a few degrees: a check of 2026-12-07 with both aims moved by +-10 deg changed no least clearance by more than 0.5 in and every leg still passed).
     */
    static final double AUD_AIM = -142.09, REAR_AIM = -16.08;

    /** Poses are {x, y, heading deg}. Returns the least clearance of the footprint to the rectangles along the leg (heading turning evenly), and prints nothing. */
    static double least(double[] a, double[] b, List<Rect> rects) {
        double len = Math.hypot(b[0] - a[0], b[1] - a[1]);
        double turn = ((b[2] - a[2]) % 360.0 + 540.0) % 360.0 - 180.0;
        double least = 1e9;
        int steps = Math.max(2, (int) (Math.max(len, Math.abs(turn) / 4.0) / 0.5));
        for (int i = 0; i <= steps; i++) {
            double t = i / (double) steps;
            double x = a[0] + (b[0] - a[0]) * t, y = a[1] + (b[1] - a[1]) * t, h = Math.toRadians(a[2] + turn * t);
            double c = Math.cos(h), s = Math.sin(h);
            for (double u = -FROM_BACK; u <= DEPTH - FROM_BACK + 1e-9; u += 1.0) {
                for (double v : new double[]{-WIDTH / 2.0, WIDTH / 2.0}) least = Math.min(least, clearance(x + u * c - v * s, y + u * s + v * c, rects));
            }
            for (double v = -WIDTH / 2.0; v <= WIDTH / 2.0 + 1e-9; v += 1.0) {
                for (double u : new double[]{-FROM_BACK, DEPTH - FROM_BACK}) least = Math.min(least, clearance(x + u * c - v * s, y + u * s + v * c, rects));
            }
        }
        return least;
    }

    static void leg(String name, double[] a, double[] b, List<Rect> rects) {
        double least = least(a, b, rects);
        boolean ok = least > 0.5;
        legs++;
        if (!ok) fails++;
        System.out.printf("%s %-50s least clearance to a support rail %5.1f in%n", ok ? "pass:" : "FAIL:", name, least);
    }

    /**
     * A leg with a KNOWN THIN MARGIN (see the class comment): it prints "thin:" and does not fail while it clears the rect lists in {@code floor} (the supports and the REAL flower stands) by more than 0.5 in.
     * If it passes the full rule after all (a pose changed), it prints "pass:" like any leg.
     */
    static void thinLeg(String name, double[] a, double[] b, List<Rect> rule, List<Rect> floor, List<Rect> supportsOnly) {
        double full = least(a, b, rule), real = least(a, b, floor), supports = least(a, b, supportsOnly);
        legs++;
        if (full > 0.5) {
            System.out.printf("pass: %-50s least clearance to a support rail %5.1f in%n", name, full);
        } else if (real > 0.5) {
            thin++;
            System.out.printf("thin: %-50s clearance to the stands grown 2 in %4.1f in (rule: more than 0.5), to the REAL stand %4.1f in, to the supports %4.1f in - KNOWN THIN MARGIN, not a failure%n", name, full, real, supports);
        } else {
            fails++;
            System.out.printf("FAIL: %-50s touches the real stand or a support: %4.1f in (to the stands grown 2 in %4.1f in)%n", name, real, full);
        }
    }

    /**
     * A leg that starts wherever the leg before it may have ended (2026-12-11, Solo's S2 legs that do not stop or settle): the start anywhere on a circle of radius tolIn around {@code a} (16 points,
     * the centre too) at the heading +-hdgTolDeg, checked to {@code b}. Prints the least clearance of all of them.
     */
    static void legFromNear(String name, double[] a, double tolIn, double hdgTolDeg, double[] b, List<Rect> rects) {
        double least = least(a, b, rects);
        for (int k = 0; k < 16; k++) {
            double ang = 2.0 * Math.PI * k / 16.0;
            for (double dh : new double[]{-hdgTolDeg, 0.0, hdgTolDeg}) {
                least = Math.min(least, least(pose(a[0] + tolIn * Math.cos(ang), a[1] + tolIn * Math.sin(ang), a[2] + dh), b, rects));
            }
        }
        boolean ok = least > 0.5;
        legs++;
        if (!ok) fails++;
        System.out.printf("%s %-50s least clearance to a support rail %5.1f in (any start within %.1f in, %.0f deg)%n", ok ? "pass:" : "FAIL:", name, least, tolIn, hdgTolDeg);
    }

    static double clearance(double px, double py, List<Rect> rects) {
        double least = 1e9;
        for (Rect r : rects) least = Math.min(least, r.distanceTo(px, py));
        return least;
    }

    static double[] pose(double x, double y, double headingDeg) {
        return new double[]{x, y, headingDeg};
    }

    public static void main(String[] args) {
        Params p = new Params();
        p.marginIn = 0.0;
        p.underHive = false;
        List<Rect> real = HiveRoute.keepOuts(p, false);                  // the supports only
        List<Rect> withFlowers = new ArrayList<>(real);                  // the supports and the four flower stands grown 2 in
        for (Rect f : HiveRoute.flowerKeepOuts(2.0)) withFlowers.add(f);
        List<Rect> withRealStands = new ArrayList<>(real);               // the supports and the four flower stands as they are
        for (Rect f : HiveRoute.flowerKeepOuts(0.0)) withRealStands.add(f);

        // ---- the poses, blue frame (the same numbers as DuoAutos and AutonSolo) ----
        double startX = HALF - FROM_BACK;                                // back flush to a wall: 63.402
        double flushX = -(HALF - WIDTH / 2.0), flushY = HALF - (DEPTH - FROM_BACK);   // squared on the rear wall and the Blue Wall after the garden: (-64.15, 61.118), heading 90
        double squareX = flushX + 3.0;                                   // SQUARE_GAP_IN 3.0: the squaring approach, (-61.15, 58.5)
        double[] rearStart = pose(-startX, 16.0, 0.0);                   // Solo START_Y_IN and Daryl G_START_Y_IN
        double[] audStart = pose(startX, 7.5, 180.0);                    // Blaser's Gambit B_START_Y_IN
        double[] gardenPre = pose(-59.8, 46.0, 105.0), gardenEnd = pose(-59.8, 58.5, 105.0), squarePre = pose(squareX, 58.5, 90.0), flush = pose(flushX, flushY, 90.0);
        double[] aud = pose(56.0, 36.0, AUD_AIM);                        // the audience-cell launch spot of all three autos (AutonSolo.LAUNCH_X/Y and THIRD_*, DuoAutos.D_LAUNCH_*, B_AUD_LAUNCH_*)
        double[] soloHelper = pose(36.0, 40.0, AUD_AIM), eastHelper = pose(36.0, 40.0, 180.0);   // AutonSolo's helper is taken at the aim heading, the east helper (DuoAutos.P_EAST_HELPER_*) at 180
        double[] flowerPre = pose(38.0, 26.3, 0.0), flowerRam = pose(67.3, 26.3, 0.0), flowerAt = pose(55.3, 26.3, 0.0), flowerBack = pose(46.3, 26.3, 0.0);   // the audience flower (FLOWER_AT 55.3, ram 12 in past, back-out 9 in)
        double[] wallPre = pose(-26.3, 38.0, 90.0), wallRam = pose(-26.3, 67.3, 90.0), wallAt = pose(-26.3, 55.3, 90.0), wallBack = pose(-26.3, 46.3, 90.0);   // the same turned 90 deg: the Blue Wall flower
        double[] rear = pose(-55.6, 26.2, REAR_AIM);                     // the rear-cell launch spot (DuoAutos.D_REAR_LAUNCH_*, B_REAR_LAUNCH_*)
        double[] via = pose(-20.0, 44.0, 30.0), duoPark = pose(22.0, 55.1, 30.0), soloPark = pose(22.0, 55.1, 90.0);   // the park through the via point (Daryl, Gambit) and Solo's park (22, 55.1, 90)

        // ---- Solo (AutonSolo defaults: GARDEN_ONE_LEG, GARDEN_SQUARING, THIRD_SALVO_ENABLED, FINAL_FLOWER_ENABLED, no park via point) ----
        double[] slidePre = pose(flushX + 0.5, 35.0, 90.0);              // AutonSolo GARDEN_SLIDE (2026-12-08): the pre-position at the side-flush x + GARDEN_SLIDE_PRE_GAP_IN, GARDEN_SLIDE_PRE_Y
        leg("S start -> garden slide pre-position (heading 90)", rearStart, slidePre, withFlowers);
        leg("S garden slide along the rear wall into the corner", slidePre, flush, withFlowers);   // the press target is 3 in into the rear wall and 2 in past the Blue Wall: it ends at the flush pose
        thinLeg("S squared on the wall -> helper (aim heading)", flush, soloHelper, withFlowers, withRealStands, real);
        // 2026-12-11: the audience flower at FLOWER_APPROACH_DEG +5 (since 2026-12-09), the wall flower on FINAL_FLOWER_DX_IN +3.8 (x -22.5), and the S2 legs that end early (helpers within
        // D2_PASS_TOL_IN 4.0, back-outs within D2_BACKOUT_PASS_TOL_IN 2.5, pre-positions within 2.5 in / 4 deg with no settle): each following leg from anywhere in that tolerance
        double[] sFlowerPre = pose(38.0, 26.3, 5.0), sFlowerRam = pose(67.3, 26.3, 5.0);
        double[] sWallPre = pose(-22.5, 38.0, 95.0), sWallRam = pose(-22.5, 67.3, 95.0), sWallAt = pose(-22.5, 55.3, 90.0), sWallBack = pose(-22.5, 46.3, 90.0);
        legFromNear("S helper -> launch spot 1", soloHelper, 4.0, 10.0, aud, withFlowers);
        leg("S launch spot 1 -> flower pre (+5 deg)", aud, sFlowerPre, withFlowers);
        legFromNear("S flower pre -> ram target (supports only)", sFlowerPre, 2.5, 4.0, sFlowerRam, real);
        leg("S flower back-out (supports only)", flowerAt, flowerBack, real);
        legFromNear("S flower back-out -> launch spot 2", flowerBack, 2.5, 10.0, aud, withFlowers);
        leg("S launch spot 2 -> final helper", aud, eastHelper, withFlowers);
        legFromNear("S final helper -> wall flower pre (x -22.5)", eastHelper, 4.0, 10.0, sWallPre, withFlowers);
        legFromNear("S wall flower pre -> ram target (supports only)", sWallPre, 2.5, 4.0, sWallRam, real);
        leg("S wall flower back-out (supports only)", sWallAt, sWallBack, real);
        legFromNear("S wall flower back-out -> third launch spot", sWallBack, 2.5, 10.0, aud, withFlowers);
        leg("S third launch spot -> park (22, 55.1, 90)", aud, soloPark, withFlowers);

        // ---- Duo Daryl, the 2026-12-10 plan (AutonDuoDaryl, DuoAutos D2_*: the garden slide, the audience flower on y 24.3 at +5 deg, the nectar swoop, the rear via point, the wall flower
        // at 95 deg, the park). The old plan's legs (garden squaring, east helper -> wall flower) went with it. NOTE: the legs are checked as straight lines turning evenly; the 02:41 run's long leg
        // from the swoop ran a diagonal and then along x (both axes saturated) and its front corner rode the hive's foot bar where the straight line cleared it: a pass here is "probably clear" ----
        double[] dFlowerPre = pose(38.0, 24.3, 5.0), dFlowerRam = pose(67.3, 24.3, 5.0), dFlowerAt = pose(55.3, 24.3, 0.0), dFlowerBack = pose(46.3, 24.3, 0.0);   // D2_FLOWER_Y 24.3, D_FLOWER_APPROACH_DEG 5
        double[] swoopStart = pose(44.0, 61.0, 180.0), swoopEnd = pose(14.0, 61.0, 180.0), rearVia = pose(-20.0, 44.0, 180.0);   // D2_SWOOP_*, D2_REAR_VIA at heading 180
        double[] dWallPre = pose(-22.5, 38.0, 95.0), dWallRam = pose(-22.5, 67.3, 95.0);   // the wall flower at +5 deg (rotated: 95), on D2_WALL_FLOWER_X -22.5 (94a1ee1; -26.3 here until 2026-12-11)
        double[] dWallAt = pose(-22.5, 55.3, 90.0), dWallBack = pose(-22.5, 46.3, 90.0);
        leg("D start -> garden slide pre-position (heading 90)", rearStart, slidePre, withFlowers);
        leg("D garden slide along the rear wall into the corner", slidePre, flush, withFlowers);
        thinLeg("D squared in the corner -> east helper", flush, eastHelper, withFlowers, withRealStands, real);
        leg("D east helper -> audience launch spot", eastHelper, aud, withFlowers);
        leg("D audience launch spot -> flower pre (y 24.3, +5 deg)", aud, dFlowerPre, withFlowers);
        leg("D flower pre -> ram target (supports only)", dFlowerPre, dFlowerRam, real);
        leg("D flower back-out (supports only)", dFlowerAt, dFlowerBack, real);
        leg("D flower back-out -> audience launch spot", dFlowerBack, aud, withFlowers);
        leg("D audience launch spot -> swoop start", aud, swoopStart, withFlowers);
        leg("D nectar swoop", swoopStart, swoopEnd, withFlowers);
        leg("D swoop end -> rear via point", swoopEnd, rearVia, withFlowers);
        leg("D rear via point -> rear launch spot", rearVia, rear, withFlowers);
        leg("D rear launch spot -> wall flower pre (95 deg)", rear, dWallPre, withFlowers);
        leg("D wall flower pre -> ram target (supports only)", dWallPre, dWallRam, real);
        leg("D wall flower back-out (supports only)", dWallAt, dWallBack, real);
        legFromNear("D wall flower back-out -> rear launch spot", dWallBack, 2.5, 10.0, rear, withFlowers);
        leg("D rear launch spot -> park via point", rear, via, withFlowers);
        leg("D park via point -> park", via, duoPark, withFlowers);

        // ---- Blaser's Gambit (DuoAutos B_* defaults; the garden in one leg from the rear launch spot, the squaring approach at x -61.15) ----
        leg("B start -> flower pre (supports only)", audStart, flowerPre, real);   // starts at the audience flower: the stand is not checked
        leg("B flower pre -> ram target (supports only)", flowerPre, flowerRam, real);
        leg("B flower back-out (supports only)", flowerAt, flowerBack, real);
        leg("B flower back-out -> audience launch spot", flowerBack, aud, withFlowers);
        leg("B audience launch spot -> east helper", aud, eastHelper, withFlowers);
        leg("B east helper -> wall flower pre", eastHelper, wallPre, withFlowers);
        leg("B wall flower pre -> ram target (supports only)", wallPre, wallRam, real);
        leg("B wall flower back-out (supports only)", wallAt, wallBack, real);
        leg("B wall flower back-out -> rear launch spot", wallBack, rear, withFlowers);
        leg("B rear launch spot -> garden end (one leg)", rear, gardenEnd, withFlowers);
        leg("B garden end -> square approach", gardenEnd, squarePre, withFlowers);
        leg("B squared on the wall -> rear launch spot", flush, rear, withFlowers);
        leg("B rear launch spot -> park via point", rear, via, withFlowers);
        leg("B park via point -> park", via, duoPark, withFlowers);

        // ---- Solo Hat Trick (AutonSolo HT_* defaults, 2026-12-08): Solo up to the audience flower salvo with the quick garden push instead of the squaring, then the seam and the rear cell. Only its NEW legs are
        // listed: Solo's legs up to launch spot 2, the wall flower ram and back-out, and Daryl's via -> park are the same legs, checked above ----
        double[] gardenPush = pose(-61.7, 59.7, 105.0);                  // GARDEN_DEEPER_X / GARDEN_DEEPER_END_Y at GARDEN_HEADING_DEEPER_DEG: the quick garden's push end
        double[] seamPre = pose(0.0, 44.0, 90.0), seamPress = pose(0.0, flushY + 2.0, 90.0), seamFlush = pose(0.0, flushY, 90.0);   // HT_SEAM_X, HT_SEAM_PRE_Y; the press target HT_SEAM_OVERSHOOT_IN past the front-flush pose
        leg("H start -> garden end (one leg)", rearStart, gardenEnd, withFlowers);   // Solo's leg before the garden slide (the Hat Trick keeps it)
        leg("H garden end -> quick garden push end", gardenEnd, gardenPush, withFlowers);
        leg("H quick garden push end -> helper (aim heading)", gardenPush, soloHelper, withFlowers);
        leg("H launch spot 2 -> seam pre-position", aud, seamPre, withFlowers);
        leg("H seam pickup (pre -> press target)", seamPre, seamPress, withFlowers);
        double[] htRear = pose(-48.0, 36.0, -30.6);                     // HT_REAR_LAUNCH_X / Y (2026-12-08, user): the grid's rear spot 19; heading from the 1-D maps (bearing -41.3 + residual 10.7)
        leg("H seam at the wall -> rear launch spot 1", seamFlush, htRear, withFlowers);
        leg("H rear launch spot 1 -> wall flower pre", htRear, wallPre, withFlowers);
        leg("H wall flower back-out -> rear launch spot 2", wallBack, htRear, withFlowers);
        leg("H rear launch spot 2 -> park via point", htRear, via, withFlowers);

        // ---- Pinpoint Drift Test (PinpointDriftTest defaults, 2026-12-08): corner (back to the rear wall, left side to the Blue Wall, heading 0), the spin spot, the laps ----
        double cornerX = -(HALF - FROM_BACK), cornerY = HALF - WIDTH / 2.0;   // (-63.40, 64.15)
        double[] pCornerPre = pose(cornerX + 3.0, cornerY - 3.0, 0.0), pSpin = pose(-48.0, 36.0, 0.0);
        double[] pRear = pose(-48.0, 36.0, -30.6), pHelper = pose(36.0, 40.0, -142.09), pAud = pose(56.0, 36.0, -142.09), pEast = pose(36.0, 40.0, 180.0);
        leg("P corner approach -> spin spot", pCornerPre, pSpin, withFlowers);
        leg("P spin spot -> corner approach", pSpin, pCornerPre, withFlowers);
        double spinR = Math.hypot(DEPTH - FROM_BACK, WIDTH / 2.0) + 0.5;   // the farthest corner of the footprint from the origin, plus 0.5 in
        double spinClear = clearance(pSpin[0], pSpin[1], withFlowers) - spinR;
        legs++;
        if (spinClear <= 0.5) fails++;
        System.out.printf("%s %-50s least clearance to a support rail %5.1f in%n", spinClear > 0.5 ? "pass:" : "FAIL:", "P spin in place at the spin spot (whole circle)", spinClear);
        leg("P corner approach -> rear launch spot", pCornerPre, pRear, withFlowers);
        leg("P rear launch spot -> helper", pRear, pHelper, withFlowers);
        leg("P helper -> audience launch spot", pHelper, pAud, withFlowers);
        leg("P audience launch spot -> east helper", pAud, pEast, withFlowers);
        leg("P east helper -> rear launch spot", pEast, pRear, withFlowers);
        leg("P rear launch spot -> corner approach", pRear, pCornerPre, withFlowers);

        System.out.println(fails == 0
                ? "All " + legs + " Solo, Daryl, Blaser's Gambit and Solo Hat Trick legs clear of the supports (" + thin + " with a known thin margin to a flower stand, see the class comment)."
                : fails + " of " + legs + " leg(s) touch a support or a flower stand.");
        System.exit(fails == 0 ? 0 : 1);
    }
}
