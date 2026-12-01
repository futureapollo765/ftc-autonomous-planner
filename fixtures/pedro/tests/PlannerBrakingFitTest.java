package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.PathTracker;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import org.junit.Test;

import java.util.Collections;
import java.util.Map;

import static org.junit.Assert.*;

/** Signed-distance inversion and braking commands from the Java produced by the exporter. */
public class PlannerBrakingFitTest {
    private static final double FORWARD_LINEAR = 0.02;
    private static final double STRAFE_LINEAR = 0.10987268805391862;
    private static final double FORWARD_QUADRATIC = 0.002;
    private static final double STRAFE_QUADRATIC = -1.913245062855528E-4;
    private static final double MAX_FORWARD = 60.0;
    private static final double MAX_STRAFE = 50.0;
    private static final double EXPECTED_SPEED_AT_TENTH_INCH = 0.9115913354086994;
    private static final double BRAKE_FEEDFORWARD = 0.01440460091497818;
    private static final Vector2D FORWARD = Vector2D.cartesian(1, 0);
    private static final Vector2D LEFT = Vector2D.cartesian(0, 1);

    @Test public void concaveStrafeUsesLowPhysicalRootInsteadOfNativeHighRoot() {
        ForesightConfig config = config();
        Foresight nativeAlgorithm = new Foresight(config);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        double velocity = fixed.getVelocityToBrakeInTime(.1, LEFT, 0);
        assertEquals(EXPECTED_SPEED_AT_TENTH_INCH, velocity, 1e-12);
        assertEquals(-EXPECTED_SPEED_AT_TENTH_INCH, fixed.getVelocityToBrakeInTime(-.1, LEFT, 0), 1e-12);
        assertEquals(.1, stoppingDistance(velocity, STRAFE_LINEAR, STRAFE_QUADRATIC), 1e-12);
        assertTrue("The installed native larger root is outside the measured speed range",
                nativeAlgorithm.getVelocityToBrakeInTime(.1, LEFT, 0) > 500);
    }

    @Test public void reverseDistanceAndReverseTravelKeepTheirSigns() {
        PlannerForesight fixed = new PlannerForesight(config(), () -> 1.0);
        double positive = fixed.getVelocityToBrakeInTime(1, LEFT, 0);
        assertEquals(-positive, fixed.getVelocityToBrakeInTime(-1, LEFT, 0), 0);
        assertEquals(positive, fixed.getVelocityToBrakeInTime(1, Vector2D.cartesian(0, -1), 0), 0);
        assertEquals(-positive, fixed.getVelocityToBrakeInTime(-1, Vector2D.cartesian(0, -1), 0), 0);
    }

    @Test public void obliqueAndRotatedTangentsUseBodyFrameWeightedCoefficients() {
        PlannerForesight fixed = new PlannerForesight(config(), () -> 1.0);
        double theta = Math.toRadians(80), heading = .37;
        Vector2D tangent = Vector2D.cartesian(Math.cos(theta + heading), Math.sin(theta + heading));
        double x = Math.cos(theta), y = Math.sin(theta);
        double a = FORWARD_QUADRATIC * x * x * x + STRAFE_QUADRATIC * y * y * y;
        double b = FORWARD_LINEAR * x * x + STRAFE_LINEAR * y * y;
        assertTrue(a < 0);
        double velocity = fixed.getVelocityToBrakeInTime(.75, tangent, heading);
        assertEquals(.75, stoppingDistance(velocity, b, a), 1e-11);
        assertEquals(velocity, fixed.getVelocityToBrakeInTime(.75,
                Vector2D.cartesian(Math.cos(theta), Math.sin(theta)), 0), 1e-11);
        assertTrue(velocity <= directionalLimit(x, y));
    }

    @Test public void almostCancelledObliqueQuadraticHasStableLinearLimitFromEitherSide() {
        double unit = Math.sqrt(.5);
        Vector2D diagonal = Vector2D.cartesian(unit, unit);
        for (double residual : new double[] {-1e-13, 0, 1e-13}) {
            ForesightConfig config = config(.1, .2, 1, -1 + residual);
            PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
            double velocity = fixed.getVelocityToBrakeInTime(.2, diagonal, 0);
            assertTrue(Double.isFinite(velocity));
            assertEquals(.2 / .15, velocity, 1e-10);
        }
    }

    @Test public void positiveQuadraticForwardExactlyPreservesInstalledNativeInversion() {
        ForesightConfig config = config();
        Foresight nativeAlgorithm = new Foresight(config);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        for (double distance : new double[] {-20, -4, -.1, .1, 4, 20}) {
            assertEquals(nativeAlgorithm.getVelocityToBrakeInTime(distance, FORWARD, 0),
                    fixed.getVelocityToBrakeInTime(distance, FORWARD, 0), 0);
        }
    }

    @Test public void oldSignedLinearPositiveQuadraticFitRemainsNative() {
        ForesightConfig config = config(.02, -.01, .003, .004);
        Foresight nativeAlgorithm = new Foresight(config);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        for (double distance : new double[] {-10, -.001, .001, .5, 10}) {
            assertEquals(nativeAlgorithm.getVelocityToBrakeInTime(distance, LEFT, 0),
                    fixed.getVelocityToBrakeInTime(distance, LEFT, 0), 0);
        }
    }

    @Test public void nativeBrakeAggressionDividesRequestedDistanceBeforeInversion() {
        for (double aggression : new double[] {.5, 1, 2}) {
            ForesightConfig config = config();
            config.brakeAggression.set(aggression);
            PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
            for (double sign : new double[] {-1, 1}) {
                double velocity = fixed.getVelocityToBrakeInTime(sign * .2, LEFT, 0);
                assertEquals(sign, Math.signum(velocity), 0);
                assertEquals(.2 / aggression,
                        stoppingDistance(Math.abs(velocity), STRAFE_LINEAR, STRAFE_QUADRATIC), 1e-12);
            }
        }
    }

    @Test public void beyondConcaveModelDomainRemainsFinitePositiveAndAllowsAttainablePathSpeed() {
        ForesightConfig config = config();
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        Foresight nativeAlgorithm = new Foresight(config);
        assertTrue("The native discriminant is negative at this distance",
                Double.isNaN(nativeAlgorithm.getVelocityToBrakeInTime(20, LEFT, 0)));
        for (double distance : new double[] {.001, .1, 1, 10, 20, 1000}) {
            double speed = fixed.getVelocityToBrakeInTime(distance, LEFT, 0);
            assertTrue(Double.isFinite(speed));
            assertTrue(speed > 0 && speed <= MAX_STRAFE);
            assertEquals(-speed, fixed.getVelocityToBrakeInTime(-distance, LEFT, 0), 0);
        }
        assertEquals(MAX_STRAFE, fixed.getVelocityToBrakeInTime(20, LEFT, 0), 0);
    }

    @Test public void vertexBoundsConcaveBranchWhenAttainableSpeedIsHigher() {
        ForesightConfig config = config();
        config.maxAchievableForwardVelocity.set(1000.0);
        config.maxAchievableStrafeVelocity.set(1000.0);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        double vertex = -STRAFE_LINEAR / (2 * STRAFE_QUADRATIC);
        double speed = fixed.getVelocityToBrakeInTime(1000, LEFT, 0);
        assertEquals(vertex, speed, 0);
        assertTrue(stoppingDistance(speed, STRAFE_LINEAR, STRAFE_QUADRATIC) > 0);
    }

    @Test public void exactlyLinearFitAndZeroDistanceDoNotDivideByZero() {
        ForesightConfig config = config(.1, .2, 0, 0);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        assertEquals(2, fixed.getVelocityToBrakeInTime(.2, FORWARD, 0), 0);
        assertEquals(-1, fixed.getVelocityToBrakeInTime(-.2, LEFT, 0), 0);
        assertEquals(MAX_STRAFE, fixed.getVelocityToBrakeInTime(1000, LEFT, 0), 0);
        assertEquals(0, fixed.getVelocityToBrakeInTime(0, LEFT, 0), 0);
        assertEquals(0, fixed.getVelocityToBrakeInTime(-0.0, FORWARD, 0), 0);
    }

    @Test public void nativeRootAffectsBrakingPowerButCoastDoesNotUseItsProfiledMagnitude() {
        ForesightConfig config = config();
        Foresight nativeAlgorithm = new Foresight(config);
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        MotionState state = MotionState.ofTwist(Pose.zero(), Twist.zero());
        Curve curve = new Line(Vector2D.cartesian(0, 0), Vector2D.cartesian(0, 20));
        double nativeTarget = nativeAlgorithm.getVelocityToBrakeInTime(-.1, LEFT, 0);
        double physicalTarget = fixed.getVelocityToBrakeInTime(-.1, LEFT, 0);
        double nativePower = nativeAlgorithm.drive(true, nativeTarget, .02, Math.PI / 2,
                0, state, curve, MECANUM);
        double physicalPower = fixed.drive(true, physicalTarget, .02, Math.PI / 2,
                0, state, curve, MECANUM);
        assertTrue("Raw brake feedforward precedes allocator/clamping", nativePower < -8);
        assertEquals(-BRAKE_FEEDFORWARD * EXPECTED_SPEED_AT_TENTH_INCH, physicalPower, 1e-13);
        // Native coast recomputes its own constraints. A large inverse root is not
        // itself a large coast-power request; do not claim otherwise.
        assertEquals(nativeAlgorithm.drive(false, nativeTarget, .02, Math.PI / 2,
                        0, state, curve, MECANUM),
                fixed.drive(false, physicalTarget, .02, Math.PI / 2,
                        0, state, curve, MECANUM), 0);
        assertEquals(MAX_STRAFE, fixed.targetVelocity(), 1e-12);
    }

    @Test public void terminalStrafeUsesPhysicalBrakePowerDuringPathCalculation() {
        PlannerForesight fixed = new PlannerForesight(config(), () -> 1.0);
        Curve curve = new Line(Vector2D.zero(), Vector2D.cartesian(0, 20));
        PathTracker tracker = new PathTracker(new AtomicPath(curve).constant(0));
        // At 20 in/s, the calibrated braking projection ends exactly 0.1 in past the endpoint.
        double measuredSpeed = 20;
        double remaining = stoppingDistance(measuredSpeed, STRAFE_LINEAR, STRAFE_QUADRATIC) - .1;
        MotionState state = MotionState.ofTwist(new Pose(0, 20 - remaining, 0), new Twist(0, measuredSpeed, 0));
        DrivePowers command = fixed.calculatePath(MECANUM, tracker, state, .02);
        assertTrue(fixed.isBraking());
        assertEquals(-EXPECTED_SPEED_AT_TENTH_INCH, fixed.targetVelocity(), 1e-10);
        assertEquals(0, command.forward(), 1e-12);
        assertEquals(-EXPECTED_SPEED_AT_TENTH_INCH * BRAKE_FEEDFORWARD, command.strafe(), 1e-10);
        assertEquals(0, command.turn(), 1e-12);
    }

    @Test public void invalidMotionAndCalibrationAreRejected() {
        ForesightConfig config = config();
        PlannerForesight fixed = new PlannerForesight(config, () -> 1.0);
        assertThrows(IllegalStateException.class, () -> fixed.getVelocityToBrakeInTime(Double.NaN, LEFT, 0));
        assertThrows(IllegalStateException.class, () -> fixed.getVelocityToBrakeInTime(1, LEFT, Double.POSITIVE_INFINITY));
        assertThrows(IllegalStateException.class, () -> fixed.getVelocityToBrakeInTime(1, null, 0));
        assertThrows(IllegalStateException.class, () -> fixed.getVelocityToBrakeInTime(1, Vector2D.zero(), 0));
        for (double invalid : new double[]{0.0, -1.0, Double.NaN}) {
            config.brakeAggression.set(invalid);
            assertThrows(IllegalArgumentException.class, () -> fixed.getVelocityToBrakeInTime(1, LEFT, 0));
        }
        config.brakeAggression.set(1.0);
        config.maxAchievableStrafeVelocity.set(0.0);
        assertThrows(IllegalArgumentException.class, () -> fixed.getVelocityToBrakeInTime(1, LEFT, 0));
        config.maxAchievableStrafeVelocity.set(MAX_STRAFE);
        config.quadraticBrakeCoefficients.set(Matrix.diag(.001, Double.NaN));
        assertThrows(IllegalStateException.class, () -> fixed.getVelocityToBrakeInTime(1, LEFT, 0));
    }

    @Test(expected = IllegalStateException.class)
    public void fitWithNoIncreasingPositiveBranchIsReportedInsteadOfInvented() {
        new PlannerForesight(config(.1, -.2, .001, -.001), () -> 1.0)
                .getVelocityToBrakeInTime(1, LEFT, 0);
    }

    private static ForesightConfig config() {
        return config(FORWARD_LINEAR, STRAFE_LINEAR, FORWARD_QUADRATIC, STRAFE_QUADRATIC);
    }

    private static ForesightConfig config(double forwardLinear, double strafeLinear,
                                         double forwardQuadratic, double strafeQuadratic) {
        return new ForesightConfig(c -> {
            c.linearBrakeCoefficients.set(Matrix.diag(forwardLinear, strafeLinear));
            c.quadraticBrakeCoefficients.set(Matrix.diag(forwardQuadratic, strafeQuadratic));
            c.brakeAggression.set(1.0);
            c.headingBrakeCoefficients.set(Vector2D.cartesian(.04, 0));
            c.headingFeedback.set(Controller.zero);
            c.forwardTranslational.set(Controller.zero);
            c.strafeTranslational.set(Controller.zero);
            c.naturalForwardDeceleration.set(30.0);
            c.naturalStrafeDeceleration.set(60.0);
            c.maxAchievableForwardVelocity.set(MAX_FORWARD);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE);
            c.coast.set(Controller.proportionalFeedforward(.015));
            c.brake.set(Controller.proportionalFeedforward(BRAKE_FEEDFORWARD));
        });
    }

    private static double stoppingDistance(double speed, double linear, double quadratic) {
        return speed * (linear + quadratic * speed);
    }

    private static double directionalLimit(double x, double y) {
        return 1.0 / (Math.abs(x) / MAX_FORWARD + Math.abs(y) / MAX_STRAFE);
    }

    private static final Drivetrain MECANUM = new Drivetrain() {
        @Override public void drive(DrivePowers powers, boolean manual) { }
        @Override public double maxScaling(DrivePowers current, DrivePowers delta) { return 1; }
        @Override public void stop() { }
        @Override public void stop(boolean brake) { }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
        @Override public double interpolateVelocity(double forward, double strafe, double theta) {
            return 1.0 / (Math.abs(Math.cos(theta)) / forward + Math.abs(Math.sin(theta)) / strafe);
        }
    };
}
