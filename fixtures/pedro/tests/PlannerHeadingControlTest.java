package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import static org.junit.Assert.*;

public class PlannerHeadingControlTest {
    private double kpLimit, deadband, maxFeedback;

    @Before public void saveConfiguration() {
        kpLimit = PlannedPedroConfig.HEADING_KP_LIMIT;
        deadband = PlannedPedroConfig.HEADING_DEADBAND_DEGREES;
        maxFeedback = PlannedPedroConfig.MAX_HEADING_FEEDBACK;
        PlannedPedroConfig.HEADING_KP_LIMIT = 1.5;
        PlannedPedroConfig.HEADING_DEADBAND_DEGREES = .25;
        PlannedPedroConfig.MAX_HEADING_FEEDBACK = .15;
    }

    @After public void restoreConfiguration() {
        PlannedPedroConfig.HEADING_KP_LIMIT = kpLimit;
        PlannedPedroConfig.HEADING_DEADBAND_DEGREES = deadband;
        PlannedPedroConfig.MAX_HEADING_FEEDBACK = maxFeedback;
    }

    @Test public void preservesRequestedGainButLimitsTheSlopeAndReportsNativeSettings() {
        PlannerHeadingControl controller = new PlannerHeadingControl(1000.0, 1.5, .25, .15);
        assertEquals(1000.0, controller.requestedP(), 0);
        assertEquals(1.5, controller.effectiveP(), 0);
        assertEquals(.25, controller.deadbandDegrees(), 1e-15);
        assertEquals(.15, controller.maxFeedback(), 0);
        assertEquals(.8, new PlannerHeadingControl(.8, 1.5, .25, .15).effectiveP(), 0);
    }

    @Test public void subDegreeNoiseIsZeroInsideTheDeadbandAndContinuousAtItsEdge() {
        PlannerHeadingControl controller = new PlannerHeadingControl(1000.0, 1.5, .25, .15);
        for (double degrees : new double[] {-.25, -.1, -.05, 0, .05, .1, .25}) {
            assertEquals(0, controller.calculate(99, Math.toRadians(degrees)), 1e-15);
        }
        double edge = Math.toRadians(.25);
        assertEquals(1.5e-8, controller.calculate(0, edge + 1e-8), 1e-15);
        assertEquals(-1.5e-8, controller.calculate(0, -edge - 1e-8), 1e-15);
    }

    @Test public void signedCorrectionsAreBoundedAndUseShortestWrappedRadians() {
        PlannerHeadingControl controller = new PlannerHeadingControl(1000.0, 1.5, .25, .15);
        double expected = 1.5 * Math.toRadians(.75);
        assertEquals(expected, controller.calculate(0, Math.toRadians(1)), 1e-15);
        assertEquals(-expected, controller.calculate(0, Math.toRadians(-1)), 1e-15);
        assertEquals(-expected, controller.calculate(0, Math.toRadians(359)), 1e-14);
        assertEquals(expected, controller.calculate(0, Math.toRadians(-359)), 1e-14);
        assertEquals(.15, controller.calculate(0, Math.PI / 2), 0);
        assertEquals(-.15, controller.calculate(0, -Math.PI / 2), 0);
    }

    @Test public void repeatedPresentAndProjectedEvaluationsCannotAdvanceHiddenState() {
        PlannerHeadingControl controller = new PlannerHeadingControl(1000.0, 1.5, .25, .15);
        double first = controller.calculate(0, .04);
        controller.calculate(100, -.2);
        controller.calculate(0, .5, 999);
        assertEquals(first, controller.calculate(0, .04), 0);
        assertEquals(first, controller.calculate(0, .04, -999), 0);
    }

    @Test public void postProfileStabilizationCapturesLimitsWithoutChangingTheRawSelectedGain() {
        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
        // Simulate the selected controller already being overwritten by a saved raw profile.
        config.headingFeedback.set(Controller.proportional(500));
        PlannerHeadingControl limited = PlannerPedroRobot.stabilizeHeading(config, 500);
        assertSame(limited, config.headingFeedback.get());
        assertEquals(500, limited.requestedP(), 0);
        assertEquals(1.5, limited.effectiveP(), 0);
        PlannedPedroConfig.HEADING_KP_LIMIT = .25;
        PlannedPedroConfig.HEADING_DEADBAND_DEGREES = 5;
        PlannedPedroConfig.MAX_HEADING_FEEDBACK = .01;
        assertEquals(1.5, limited.effectiveP(), 0);
        assertEquals(.25, limited.deadbandDegrees(), 1e-15);
        assertEquals(.15, limited.maxFeedback(), 0);
    }

    @Test public void invalidParametersAndNonfiniteObservationsFailInsteadOfReturningPower() {
        for (double invalid : new double[] {0, -1, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> new PlannerHeadingControl(invalid, 1.5, .25, .15));
            assertThrows(IllegalArgumentException.class, () -> new PlannerHeadingControl(1, invalid, .25, .15));
            assertThrows(IllegalArgumentException.class, () -> new PlannerHeadingControl(1, 1.5, .25, invalid));
        }
        assertThrows(IllegalArgumentException.class, () -> new PlannerHeadingControl(1, 1.5, .25, 1.01));
        for (double invalid : new double[] {-.01, 180, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> new PlannerHeadingControl(1, 1.5, invalid, .15));
        }
        PlannerHeadingControl controller = new PlannerHeadingControl(1, 1.5, .25, .15);
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalStateException.class, () -> controller.calculate(0, invalid));
            assertThrows(IllegalStateException.class, () -> controller.calculate(invalid, 0));
        }
    }
}
