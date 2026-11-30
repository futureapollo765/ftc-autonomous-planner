package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.drivetrain.DrivePowers;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

/** Pure checks against Pedro 3.0.2's final wheel equations; no Android hardware is constructed. */
public class PlannerPedroPowerTest {
    private static final double EPSILON = 1e-12;

    /** Pinned Mecanum.applyDrive output, immediately before CachedMotor.setPower. */
    private static double[] finalWheels(DrivePowers powers) {
        double f = powers.forward(), s = powers.strafe(), t = powers.turn();
        double[] wheels = {f - s - t, f + s + t, f + s - t, f - s + t};
        double divisor = 1;
        for (double wheel : wheels) divisor = Math.max(divisor, Math.abs(wheel));
        for (int i = 0; i < wheels.length; i++) wheels[i] /= divisor;
        return wheels;
    }

    private static void assertWheels(double[] expected, DrivePowers request, double cap) {
        assertArrayEquals(expected, finalWheels(PlannerPedroRobot.limitedPowers(request, cap)), EPSILON);
    }

    @Test public void neutralProducesZeroAtEveryCap() {
        for (double cap : new double[] {0, 0.05, 0.2, 1}) {
            assertWheels(new double[] {0, 0, 0, 0}, DrivePowers.zero(), cap);
        }
    }

    @Test public void forwardAndBackwardHaveEqualPowersBoundedByTheCap() {
        assertWheels(new double[] {0.2, 0.2, 0.2, 0.2}, new DrivePowers(1, 0, 0), 0.2);
        assertWheels(new double[] {-0.2, -0.2, -0.2, -0.2}, new DrivePowers(-1, 0, 0), 0.2);
    }

    @Test public void positiveStrafeIsLeftInPedrosBodyCoordinates() {
        assertWheels(new double[] {-0.2, 0.2, 0.2, -0.2}, new DrivePowers(0, 1, 0), 0.2);
        assertWheels(new double[] {0.2, -0.2, -0.2, 0.2}, new DrivePowers(0, -1, 0), 0.2);
    }

    @Test public void pureTurnIsCappedEvenWithoutAnyTranslation() {
        assertWheels(new double[] {-0.2, 0.2, -0.2, 0.2}, new DrivePowers(0, 0, 1), 0.2);
        assertWheels(new double[] {0.2, -0.2, 0.2, -0.2}, new DrivePowers(0, 0, -1), 0.2);
    }

    @Test public void combinedForwardLeftAndTurnPreserveNormalizedWheelRatios() {
        DrivePowers original = new DrivePowers(1, 1, 1);
        assertWheels(new double[] {-0.2 / 3, 0.2, 0.2 / 3, 0.2 / 3}, original, 0.2);
        assertWheels(new double[] {0.2 / 3, -0.2, -0.2 / 3, -0.2 / 3},
                new DrivePowers(-1, -1, -1), 0.2);
        assertEquals(1, original.forward(), 0);
        assertEquals(1, original.strafe(), 0);
        assertEquals(1, original.turn(), 0);
    }

    @Test public void asymmetricCombinedCommandRetainsZeroWheelAndUnequalRatios() {
        assertWheels(new double[] {0.6 / 7, 0.8 / 7, 0.2, 0},
                new DrivePowers(0.7, 0.4, -0.3), 0.2);
    }

    @Test public void smallRequestsBelowCapAreNotBoostedOrUnnecessarilyScaled() {
        DrivePowers limited = PlannerPedroRobot.limitedPowers(new DrivePowers(0.03, 0.02, 0.01), 0.2);
        assertEquals(0.03, limited.forward(), 0);
        assertEquals(0.02, limited.strafe(), 0);
        assertEquals(0.01, limited.turn(), 0);
        assertArrayEquals(new double[] {0, 0.06, 0.04, 0.02}, finalWheels(limited), EPSILON);
    }

    @Test public void unitCapMatchesPedrosNormalNormalization() {
        assertWheels(new double[] {-1.0 / 3, 1, 1.0 / 3, 1.0 / 3},
                new DrivePowers(1, 1, 1), 1);
    }

    @Test public void liveCapReductionAndZeroTakeEffectOnTheNextCommand() {
        DrivePowers request = new DrivePowers(0.8, -0.6, 0.9);
        double[] previous = finalWheels(PlannerPedroRobot.limitedPowers(request, 0.2));
        double[] reduced = finalWheels(PlannerPedroRobot.limitedPowers(request, 0.05));
        double[] stopped = finalWheels(PlannerPedroRobot.limitedPowers(request, 0));
        for (int i = 0; i < previous.length; i++) {
            assertEquals(previous[i] * 0.25, reduced[i], EPSILON);
            assertEquals(0, stopped[i], 0);
        }
    }

    @Test public void allMixedSignsStayWithinTheFinalPerWheelLimit() {
        double[] values = {-1, -0.35, 0, 0.35, 1};
        for (double forward : values) {
            for (double strafe : values) {
                for (double turn : values) {
                    DrivePowers request = new DrivePowers(forward, strafe, turn);
                    for (double cap : new double[] {0, 0.05, 0.2, 1}) {
                        for (double wheel : finalWheels(PlannerPedroRobot.limitedPowers(request, cap))) {
                            assertTrue(Double.isFinite(wheel));
                            assertTrue(Math.abs(wheel) <= cap + EPSILON);
                        }
                    }
                }
            }
        }
    }

    @Test public void allocatorUsesTheActualRemainingWheelBudgetWithNonzeroCurrent() {
        assertEquals(.1, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.19, 0, 0), new DrivePowers(.1, 0, 0), .2), EPSILON);
        assertEquals(1, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.2, 0, 0), new DrivePowers(-.1, 0, 0), .2), 0);
        assertEquals(.5, PlannerPedroRobot.limitedScaling(
                DrivePowers.zero(), new DrivePowers(-.4, 0, 0), .2), EPSILON);
        assertEquals(1, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.02, .01, 0), new DrivePowers(.03, .01, .01), .2), 0);
    }

    @Test public void allocatorIntersectsAllFourMixedWheelIntervals() {
        DrivePowers current = new DrivePowers(.08, .03, .02);
        DrivePowers delta = new DrivePowers(.10, -.04, .08);
        double lambda = PlannerPedroRobot.limitedScaling(current, delta, .2);
        assertEquals(.5, lambda, EPSILON);
        DrivePowers combined = new DrivePowers(current.forward() + lambda * delta.forward(),
                current.strafe() + lambda * delta.strafe(), current.turn() + lambda * delta.turn());
        assertArrayEquals(new double[] {.06, .20, .08, .18}, finalWheels(combined), EPSILON);
        // Nonzero lower bounds also matter when a current request begins outside the envelope.
        assertEquals(1, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.3, 0, 0), new DrivePowers(-.2, 0, 0), .2), 0);
        assertEquals(0, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.3, 0, 0), new DrivePowers(.1, 0, 0), .2), 0);
    }

    @Test public void zeroWheelBudgetAllowsOnlyAnUnchangedZeroRequest() {
        assertEquals(1, PlannerPedroRobot.limitedScaling(DrivePowers.zero(), DrivePowers.zero(), 0), 0);
        assertEquals(0, PlannerPedroRobot.limitedScaling(
                DrivePowers.zero(), new DrivePowers(.1, .2, .3), 0), 0);
        assertEquals(0, PlannerPedroRobot.limitedScaling(
                new DrivePowers(.01, 0, 0), DrivePowers.zero(), 0), 0);
    }

    @Test public void allocatorRejectsInvalidCapComponentsAndOverflow() {
        for (double invalid : new double[] {-.01, 1.01, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                    () -> PlannerPedroRobot.limitedScaling(DrivePowers.zero(), DrivePowers.zero(), invalid));
        }
        assertThrows(IllegalStateException.class,
                () -> PlannerPedroRobot.limitedScaling(null, DrivePowers.zero(), .2));
        assertThrows(IllegalStateException.class,
                () -> PlannerPedroRobot.limitedScaling(DrivePowers.zero(), null, .2));
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            for (DrivePowers invalidRequest : new DrivePowers[] {
                    new DrivePowers(invalid, 0, 0), new DrivePowers(0, invalid, 0),
                    new DrivePowers(0, 0, invalid)}) {
                assertThrows(IllegalStateException.class,
                        () -> PlannerPedroRobot.limitedScaling(invalidRequest, DrivePowers.zero(), .2));
                assertThrows(IllegalStateException.class,
                        () -> PlannerPedroRobot.limitedScaling(DrivePowers.zero(), invalidRequest, .2));
            }
        }
        assertThrows(IllegalStateException.class, () -> PlannerPedroRobot.limitedScaling(
                new DrivePowers(Double.MAX_VALUE, Double.MAX_VALUE, 0), DrivePowers.zero(), .2));
    }

    @Test public void rejectsInvalidLimitsBeforeReturningAnyHardwareCommand() {
        for (double invalid : new double[] {-0.01, 1.01, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                    () -> PlannerPedroRobot.limitedPowers(new DrivePowers(1, 1, 1), invalid));
        }
    }

    @Test public void rejectsNonfiniteComponentsAndOverflowRatherThanLeavingCachedOutputs() {
        assertThrows(IllegalStateException.class, () -> PlannerPedroRobot.limitedPowers(null, 0.2));
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalStateException.class,
                    () -> PlannerPedroRobot.limitedPowers(new DrivePowers(invalid, 0, 0), 0.2));
            assertThrows(IllegalStateException.class,
                    () -> PlannerPedroRobot.limitedPowers(new DrivePowers(0, invalid, 0), 0.2));
            assertThrows(IllegalStateException.class,
                    () -> PlannerPedroRobot.limitedPowers(new DrivePowers(0, 0, invalid), 0.2));
        }
        assertThrows(IllegalStateException.class, () -> PlannerPedroRobot.limitedPowers(
                new DrivePowers(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE), 0.2));
    }
}
