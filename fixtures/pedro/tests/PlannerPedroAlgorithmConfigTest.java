package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.ForesightConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;
import static org.junit.Assert.*;

/** Synthetic controller inputs and pure Pedro configuration; no Android hardware is constructed. */
public class PlannerPedroAlgorithmConfigTest {
    private static final double EPS = 1e-12;
    private final Map<Field, Object> saved = new LinkedHashMap<>();

    @Before public void saveConfiguration() throws Exception {
        for (Field field : PlannedPedroConfig.class.getFields()) {
            if (!Modifier.isStatic(field.getModifiers()) || Modifier.isFinal(field.getModifiers())) continue;
            Object value = field.get(null);
            if (value instanceof String[]) value = ((String[]) value).clone();
            if (value instanceof int[]) value = ((int[]) value).clone();
            if (value instanceof double[]) value = ((double[]) value).clone();
            saved.put(field, value);
        }
        IMU_ORIENTATION_CONFIRMED = true;
    }

    @After public void restoreConfiguration() throws Exception {
        for (Map.Entry<Field, Object> entry : saved.entrySet()) entry.getKey().set(null, entry.getValue());
    }

    @Test public void defaultsRetainAllSeventeenDistinctFixtureValuesIncludingSignedFits() {
        assertEquals(48.0, MAX_FORWARD_VELOCITY, 0);
        assertEquals(42.0, MAX_STRAFE_VELOCITY, 0);
        assertEquals(28.0, FORWARD_DECELERATION, 0);
        assertEquals(36.0, STRAFE_DECELERATION, 0);
        assertEquals(1000.0, HEADING_P, 0);
        assertEquals(0.32, FORWARD_P, 0);
        assertEquals(0.12, FORWARD_SECONDARY_P, 0);
        assertEquals(0.58, STRAFE_P, 0);
        assertEquals(0.18, STRAFE_SECONDARY_P, 0);
        assertEquals(0.027, COAST_FEEDFORWARD, 0);
        assertEquals(0.019, BRAKE_FEEDFORWARD, 0);
        assertEquals(0.09, HEADING_LINEAR_BRAKE, 0);
        assertEquals(-0.007, HEADING_QUADRATIC_BRAKE, 0);
        assertEquals(0.014, FORWARD_LINEAR_BRAKE, 0);
        assertEquals(-0.006, STRAFE_LINEAR_BRAKE, 0);
        assertEquals(0.004, FORWARD_QUADRATIC_BRAKE, 0);
        assertEquals(0.005, STRAFE_QUADRATIC_BRAKE, 0);
        assertEquals(0, COAST_P, 0);
        PlannedPedroConfig.validate();
    }

    @Test public void factoryUsesBothPiecewiseGainsAndPureNativeFeedforwardAtFixtureSettings() {
        assertMeasuredControllers(PlannerPedroRobot.createAlgorithmConfig(), fixtureResults());
    }

    @Test public void factoryRetainsRouteLimitsAndCapsDecelerationByBothNaturalMeasurements() {
        MAX_WHEEL_VEL = 18.5;
        MAX_PROFILE_ACCEL = 16;
        MIN_PROFILE_ACCEL = -100;
        POSITION_TOLERANCE = 1.25;
        HEADING_TOLERANCE = .07;
        VELOCITY_TOLERANCE = .8;
        PATH_TIMEOUT_SECONDS = 12.345;
        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
        assertEquals(18.5, config.maxVelocityConstraint.get(), 0);
        assertEquals(16, config.maxAccelerationConstraint.get(), 0);
        assertEquals(28.0, config.maxDecelerationConstraint.get(), 0);
        assertEquals(1.25, config.translationalConstraint.get(), 0);
        assertEquals(.07, config.headingConstraint.get(), 0);
        assertEquals(.8, config.velocityConstraint.get(), 0);
        assertEquals(12345, config.timeoutConstraint.get(), EPS);
        assertTrue(config.pathSkip.get());
        assertTrue(config.brakeAtEnd.get());
        MIN_PROFILE_ACCEL = -10;
        assertEquals(10, PlannerPedroRobot.createAlgorithmConfig().maxDecelerationConstraint.get(), 0);
    }

    @Test public void eachFactoryCapturesIndependentDashboardPrimaryAndSecondarySettings() {
        ForesightConfig previous = PlannerPedroRobot.createAlgorithmConfig();
        FORWARD_P = .9;
        FORWARD_SECONDARY_P = .4;
        STRAFE_P = .8;
        STRAFE_SECONDARY_P = .3;
        COAST_P = .05;
        COAST_FEEDFORWARD = .02;
        ForesightConfig updated = PlannerPedroRobot.createAlgorithmConfig();
        assertEquals(.4, updated.forwardTranslational.get().calculate(99, 1), EPS);
        assertEquals(2.7, updated.forwardTranslational.get().calculate(0, 3), EPS);
        assertEquals(.3, updated.strafeTranslational.get().calculate(99, 1), EPS);
        assertEquals(2.4, updated.strafeTranslational.get().calculate(0, 3), EPS);
        assertEquals(.02 * 10 + .05 * 2, updated.coast.get().calculate(10, 2), EPS);
        // Later Dashboard edits must not alter an already constructed controller instance.
        assertEquals(0.12, previous.forwardTranslational.get().calculate(99, 1), EPS);
        assertEquals(0.027 * 10, previous.coast.get().calculate(10, 2), EPS);
    }

    @Test public void signedRegressionFieldsAreFiniteWhileFeedbackAndOptionalCoastPKeepTheirLimits()
            throws Exception {
        for (String name : new String[] {"BRAKE_FEEDFORWARD", "COAST_FEEDFORWARD",
                "FORWARD_LINEAR_BRAKE", "STRAFE_LINEAR_BRAKE",
                "FORWARD_QUADRATIC_BRAKE", "STRAFE_QUADRATIC_BRAKE",
                "HEADING_LINEAR_BRAKE", "HEADING_QUADRATIC_BRAKE"}) {
            Field field = PlannedPedroConfig.class.getField(name);
            double original = field.getDouble(null);
            try {
                field.setDouble(null, -.125);
                PlannedPedroConfig.validate();
                field.setDouble(null, 0);
                PlannedPedroConfig.validate();
                for (double invalid : new double[] {Double.NaN,
                        Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                    field.setDouble(null, invalid);
                    assertThrows(name, IllegalArgumentException.class, PlannedPedroConfig::validate);
                }
            } finally {
                field.setDouble(null, original);
            }
        }
        for (String name : new String[] {"FORWARD_SECONDARY_P", "STRAFE_SECONDARY_P"}) {
            Field field = PlannedPedroConfig.class.getField(name);
            double original = field.getDouble(null);
            try {
                for (double invalid : new double[] {0, -1, Double.NaN,
                        Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                    field.setDouble(null, invalid);
                    assertThrows(name, IllegalArgumentException.class, PlannedPedroConfig::validate);
                }
            } finally {
                field.setDouble(null, original);
            }
        }
        for (double invalid : new double[] {-.01, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            COAST_P = invalid;
            assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        }
    }

    @Test public void savedMeasuredOverlayWinsOverSourceSettingsWithoutChangingRouteConstraints() {
        MAX_PATH_SPEED = .6;
        MAX_WHEEL_VEL = 19;
        MAX_PROFILE_ACCEL = 11;
        MIN_PROFILE_ACCEL = -9;
        POSITION_TOLERANCE = 1.4;
        HEADING_TOLERANCE = .08;
        VELOCITY_TOLERANCE = .7;
        PATH_TIMEOUT_SECONDS = 14;
        COAST_P = .02;
        Map<String, Double> measured = fixtureResults();
        measured.put("maxAchievableForwardVelocity", 50.0);
        measured.put("heading kP", 2.0);
        measured.put("forwardTranslational Primary kP", .7);
        measured.put("forwardTranslational Secondary kP", .2);
        measured.put("coast kV", .04);
        ForesightConfig base = PlannerPedroRobot.createAlgorithmConfig();
        ForesightCalibration overlay = ForesightCalibration.fromResults(
                "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef", measured);
        assertSame(base, overlay.applyTo(base));
        assertMeasuredControllers(base, measured);
        assertEquals(.6, base.maxPathSpeed.get(), 0);
        assertEquals(19, base.maxVelocityConstraint.get(), 0);
        assertEquals(11, base.maxAccelerationConstraint.get(), 0);
        assertEquals(9, base.maxDecelerationConstraint.get(), 0);
        assertEquals(1.4, base.translationalConstraint.get(), 0);
        assertEquals(.08, base.headingConstraint.get(), 0);
        assertEquals(.7, base.velocityConstraint.get(), 0);
        assertEquals(14000, base.timeoutConstraint.get(), 0);
        assertTrue(base.pathSkip.get());
        assertTrue(base.brakeAtEnd.get());
        assertEquals(0.32, FORWARD_P, 0);
        assertEquals(0.12, FORWARD_SECONDARY_P, 0);
        assertEquals(.02, COAST_P, 0);
    }

    private static void assertMeasuredControllers(ForesightConfig config, Map<String, Double> expected) {
        double forwardPrimary = expected.get("forwardTranslational Primary kP");
        double forwardSecondary = expected.get("forwardTranslational Secondary kP");
        double strafePrimary = expected.get("strafeTranslational Primary kP");
        double strafeSecondary = expected.get("strafeTranslational Secondary kP");
        for (double sign : new double[] {-1, 1}) {
            double below = sign * Math.nextDown(2.5), above = sign * Math.nextUp(2.5);
            assertEquals(forwardPrimary * sign * 2.5,
                    config.forwardTranslational.get().calculate(0, sign * 2.5), EPS);
            assertEquals(strafePrimary * sign * 2.5,
                    config.strafeTranslational.get().calculate(0, sign * 2.5), EPS);
            assertEquals(forwardSecondary * below,
                    config.forwardTranslational.get().calculate(99, below), EPS);
            assertEquals(forwardPrimary * above,
                    config.forwardTranslational.get().calculate(0, above), EPS);
            assertEquals(strafeSecondary * below,
                    config.strafeTranslational.get().calculate(99, below), EPS);
            assertEquals(strafePrimary * above,
                    config.strafeTranslational.get().calculate(0, above), EPS);
        }
        assertEquals(expected.get("coast kV") * 9.25,
                config.coast.get().calculate(9.25, -73.5), EPS);
        assertEquals(expected.get("brake kV") * -8.5,
                config.brake.get().calculate(-8.5, 91), EPS);
        assertEquals(expected.get("heading kP") * Math.PI / 6,
                config.headingFeedback.get().calculate(0, Math.PI / 6), EPS);
        assertArrayEquals(new double[] {expected.get("forwardBrakingLinearCoefficient"), 0, 0,
                expected.get("strafeBrakingLinearCoefficient")}, config.linearBrakeCoefficients.get().data, 0);
        assertArrayEquals(new double[] {expected.get("forwardBrakingQuadraticCoefficient"), 0, 0,
                expected.get("strafeBrakingQuadraticCoefficient")}, config.quadraticBrakeCoefficients.get().data, 0);
        assertEquals(expected.get("headingBrakingLinearCoefficient"), config.headingBrakeCoefficients.get().x(), 0);
        assertEquals(expected.get("headingBrakingQuadraticCoefficient"), config.headingBrakeCoefficients.get().y(), 0);
        assertEquals(expected.get("maxAchievableForwardVelocity"), config.maxAchievableForwardVelocity.get(), 0);
        assertEquals(expected.get("maxAchievableStrafeVelocity"), config.maxAchievableStrafeVelocity.get(), 0);
        assertEquals(expected.get("naturalForwardDeceleration"), config.naturalForwardDeceleration.get(), 0);
        assertEquals(expected.get("naturalStrafeDeceleration"), config.naturalStrafeDeceleration.get(), 0);
    }

    private static Map<String, Double> fixtureResults() {
        Map<String, Double> values = new LinkedHashMap<>();
        values.put("maxAchievableForwardVelocity", 48.0);
        values.put("maxAchievableStrafeVelocity", 42.0);
        values.put("naturalForwardDeceleration", 28.0);
        values.put("naturalStrafeDeceleration", 36.0);
        values.put("headingBrakingLinearCoefficient", 0.09);
        values.put("headingBrakingQuadraticCoefficient", -0.007);
        values.put("heading kP", 1000.0);
        values.put("forwardBrakingLinearCoefficient", 0.014);
        values.put("forwardBrakingQuadraticCoefficient", 0.004);
        values.put("strafeBrakingLinearCoefficient", -0.006);
        values.put("strafeBrakingQuadraticCoefficient", 0.005);
        values.put("forwardTranslational Primary kP", 0.32);
        values.put("forwardTranslational Secondary kP", 0.12);
        values.put("strafeTranslational Primary kP", 0.58);
        values.put("strafeTranslational Secondary kP", 0.18);
        values.put("coast kV", 0.027);
        values.put("brake kV", 0.019);
        return values;
    }
}
