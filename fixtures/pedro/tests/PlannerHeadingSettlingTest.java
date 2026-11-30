package org.firstinspires.ftc.teamcode.ftcplan;

import org.junit.Test;
import static org.junit.Assert.*;

/** Radians and radians/second; no follower or robot hardware is constructed. */
public class PlannerHeadingSettlingTest {
    @Test public void stationaryRobotCanSettleWithEitherSignOfFiniteFit() {
        assertTrue(PlannerHeadingSettling.isSettled(0, .1, .01, .03));
        assertTrue(PlannerHeadingSettling.isSettled(0, -.1, -.01, .03));
        assertTrue(PlannerHeadingSettling.isSettled(0, 0, 0, .03));
    }

    @Test public void signedFitCannotDeclareRapidRotationSettled() {
        // The old signed expression was 5*(-.1) + 25*.01 = -.25 <= .03.
        assertFalse(PlannerHeadingSettling.isSettled(5, -.1, .01, .03));
        assertFalse(PlannerHeadingSettling.isSettled(-5, -.1, .01, .03));
    }

    @Test public void angularSpeedLimitAppliesEvenToZeroOrCancellingFit() {
        double limit = PlannerHeadingSettling.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND;
        assertTrue(PlannerHeadingSettling.isSettled(limit, 0, 0, .03));
        assertFalse(PlannerHeadingSettling.isSettled(limit + 1e-6, 0, 0, .03));
        assertFalse(PlannerHeadingSettling.isSettled(-limit - 1e-6, -.1, .01, .03));
    }

    @Test public void magnitudeBoundMustAlsoFitInsideHeadingTolerance() {
        assertFalse(PlannerHeadingSettling.isSettled(.05, -1, 0, .03));
        assertFalse(PlannerHeadingSettling.isSettled(.05, 0, -20, .03));
        assertTrue(PlannerHeadingSettling.isSettled(.05, -.5, -1, .03));
    }

    @Test public void coefficientAndVelocitySignsCannotCancelTheSettlingBound() {
        for (double velocity : new double[] {-.05, .05}) {
            for (double linear : new double[] {-1, 1}) {
                for (double quadratic : new double[] {-1, 1}) {
                    assertFalse(PlannerHeadingSettling.isSettled(velocity, linear, quadratic, .03));
                }
            }
        }
    }

    @Test public void invalidObservationOrToleranceCannotPass() {
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertFalse(PlannerHeadingSettling.isSettled(invalid, .1, .01, .03));
            assertFalse(PlannerHeadingSettling.isSettled(0, invalid, .01, .03));
            assertFalse(PlannerHeadingSettling.isSettled(0, .1, invalid, .03));
            assertFalse(PlannerHeadingSettling.isSettled(0, .1, .01, invalid));
        }
        assertFalse(PlannerHeadingSettling.isSettled(0, .1, .01, 0));
        assertFalse(PlannerHeadingSettling.isSettled(0, .1, .01, -.03));
    }
}
