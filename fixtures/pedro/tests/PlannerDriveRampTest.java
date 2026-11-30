package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.drivetrain.DrivePowers;
import org.junit.Test;
import static org.junit.Assert.*;

/** Startup demand is accumulated from command time, independent of encoder movement. */
public class PlannerDriveRampTest {
    @Test public void stationaryRequestReachesFullPowerAfterOneSecondWithoutSensorFeedback() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        DrivePowers request = new DrivePowers(1, 0, 0);
        assertPowers(0, 0, 0, ramp.apply(request, 0, 1));
        for (int frame = 1; frame <= 100; frame++) {
            DrivePowers actual = ramp.apply(request, .01, 1);
            assertPowers(frame / 100.0, 0, 0, actual);
            assertWheelBounds(actual, 1);
        }
    }

    @Test public void diagonalTranslationKeepsItsRatioAndDoesNotRampHeadingCorrection() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        DrivePowers actual = ramp.apply(new DrivePowers(.6, .3, .1), .2, 1);
        assertPowers(.2 * 2 / 3, .2 / 3, .1, actual);
        assertWheelBounds(actual, 1);
    }

    @Test public void smallerRequestsAndZeroStopImmediatelyThenRestartFromZero() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        ramp.apply(new DrivePowers(1, 0, 0), 1, 1);
        assertPowers(.05, 0, 0, ramp.apply(new DrivePowers(.05, 0, 0), .01, 1));
        assertPowers(0, 0, 0, ramp.apply(DrivePowers.zero(), 0, 1));
        assertPowers(0, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), 0, 1));
        assertPowers(.01, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), .01, 1));
    }

    @Test public void rotationOnlyResetsTranslationStartupWithoutDelayingTheTurn() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        ramp.apply(new DrivePowers(1, 0, 0), 1, 1);
        assertPowers(0, 0, -.15, ramp.apply(new DrivePowers(0, 0, -.15), .01, 1));
        assertPowers(0, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), 0, 1));
    }

    @Test public void liveCapReductionAndZeroCapApplyImmediately() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        DrivePowers request = new DrivePowers(1, 0, 0);
        assertPowers(1, 0, 0, ramp.apply(request, 1, 1));
        assertPowers(.2, 0, 0, ramp.apply(request, 0, .2));
        assertPowers(0, 0, 0, ramp.apply(request, 0, 0));
    }

    @Test public void combinedCommandsRespectFourWheelEnvelopeAfterRamp() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        DrivePowers request = new DrivePowers(.8, -.4, .15);
        for (int frame = 0; frame < 100; frame++) {
            DrivePowers actual = ramp.apply(request, .02, .2);
            assertWheelBounds(actual, .2);
            assertEquals(-2, actual.forward() / actual.strafe(), 1e-12);
            assertTrue(actual.turn() > 0);
        }
    }

    @Test public void increasingLiveCapRampsFromThePreviousCapInsteadOfPrechargingToUnity() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        DrivePowers request = new DrivePowers(1, 0, 0);
        assertPowers(.2, 0, 0, ramp.apply(request, 10, .2));
        assertEquals(.2, ramp.translationBudget(), 0);
        assertPowers(.2, 0, 0, ramp.apply(request, 0, 1));
        assertPowers(.3, 0, 0, ramp.apply(request, .1, 1));
    }

    @Test public void nativeBrakingBypassesStartupRampAndResetsItsBudget() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        assertPowers(.02, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), .02, 1));
        assertPowers(-.4, 0, .1, ramp.apply(new DrivePowers(-.4, 0, .1), 0, 1, true));
        assertEquals(0, ramp.translationBudget(), 0);
        assertPowers(0, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), 0, 1));
        assertPowers(.01, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), .01, 1));
    }

    @Test public void explicitResetRequiresANewStartupRamp() {
        PlannerDriveRamp ramp = new PlannerDriveRamp(.5);
        ramp.apply(new DrivePowers(1, 0, 0), 2, 1);
        ramp.reset();
        assertEquals(.5, ramp.powerPerSecond(), 0);
        assertEquals(0, ramp.translationBudget(), 0);
        assertPowers(0, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), 0, 1));
        assertPowers(.05, 0, 0, ramp.apply(new DrivePowers(1, 0, 0), .1, 1));
    }

    @Test public void invalidRateTimeCapAndNonfiniteCommandsAreRejected() {
        for (double value : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            expectFailure(() -> new PlannerDriveRamp(value));
        }
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        for (double value : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
            expectFailure(() -> ramp.apply(new DrivePowers(1, 0, 0), value, 1));
        }
        for (double value : new double[] {-1, 1.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            expectFailure(() -> ramp.apply(new DrivePowers(1, 0, 0), .01, value));
        }
        expectFailure(() -> ramp.apply(new DrivePowers(Double.NaN, 0, 0), .01, 1));
        expectFailure(() -> ramp.apply(new DrivePowers(0, Double.POSITIVE_INFINITY, 0), .01, 1));
        expectFailure(() -> ramp.apply(new DrivePowers(0, 0, Double.NEGATIVE_INFINITY), .01, 1));
    }

    private static void expectFailure(Runnable operation) {
        try {
            operation.run();
            fail("Invalid drive-ramp input must be rejected");
        } catch (RuntimeException expected) {
            // A rejected input never reaches the motor endpoint.
        }
    }

    private static void assertPowers(double forward, double strafe, double turn, DrivePowers actual) {
        assertEquals(forward, actual.forward(), 1e-12);
        assertEquals(strafe, actual.strafe(), 1e-12);
        assertEquals(turn, actual.turn(), 1e-12);
    }

    private static void assertWheelBounds(DrivePowers actual, double cap) {
        double f = actual.forward(), s = actual.strafe(), t = actual.turn();
        for (double wheel : new double[] {f-s-t, f+s+t, f+s-t, f-s+t}) {
            assertTrue(Double.isFinite(wheel));
            assertTrue(Math.abs(wheel) <= cap + 1e-12);
        }
    }
}
