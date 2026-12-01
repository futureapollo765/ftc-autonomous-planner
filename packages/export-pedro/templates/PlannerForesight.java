package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.curves.Curve;

import java.util.function.DoubleSupplier;

/** Applies the path's acceleration to the speed target across successive coasting updates. */
final class PlannerForesight extends Foresight {
    private final DoubleSupplier wheelPowerLimit;
    private boolean continuingCoast;

    PlannerForesight(ForesightConfig config, DoubleSupplier wheelPowerLimit) {
        super(config);
        this.wheelPowerLimit = wheelPowerLimit;
    }

    @Override public double drive(boolean braking, double profiledTargetVelocity, double deltaTime,
                                  double angleToTangent, double tangentialVelocity, MotionState state,
                                  Curve curve, Drivetrain drivetrain) {
        if (!Double.isFinite(deltaTime) || deltaTime < 0 || !Double.isFinite(tangentialVelocity)) {
            throw new IllegalStateException("Invalid path update time or tangential velocity");
        }
        boolean poweredCoast = !braking && wheelPowerLimit.getAsDouble() > 0;
        // In Pedro 3.0.2 this speed argument is used only by coast's acceleration constraint.
        // Re-seeding from a stationary encoder every frame pins the target to a single a*dt.
        // Start from measured motion, then accelerate from Pedro's last constrained target.
        double speedReference = continuingCoast && poweredCoast ? targetVelocity() : tangentialVelocity;
        double power = super.drive(braking, profiledTargetVelocity, Math.min(deltaTime, 0.05),
                angleToTangent, Math.max(0.0, speedReference), state, curve, drivetrain);
        continuingCoast = poweredCoast;
        return power;
    }

    /**
     * Invert the fitted stopping distance on its increasing physical branch.
     * Pedro 3.0.2 selects the larger quadratic root. That is correct for a positive
     * quadratic coefficient, including signed linear fits, but selects the wrong
     * branch for a concave fit. Keep the measured coefficients unchanged.
     */
    @Override public double getVelocityToBrakeInTime(double distanceRemaining,
                                                    Vector2D closestTangent, double heading) {
        if (!Double.isFinite(distanceRemaining) || !Double.isFinite(heading)
                || closestTangent == null || !Double.isFinite(closestTangent.x())
                || !Double.isFinite(closestTangent.y())) {
            throw new IllegalStateException("Invalid braking distance, tangent or heading");
        }
        if (distanceRemaining == 0.0) return 0.0;
        Vector2D direction = closestTangent.toBodyFrame(heading).abs();
        Matrix linear = config.linearBrakeCoefficients.get();
        Matrix quadratic = config.quadraticBrakeCoefficients.get();
        double x = direction.x(), y = direction.y();
        double a = quadratic.get(0, 0) * x * x * x + quadratic.get(1, 1) * y * y * y;
        double b = linear.get(0, 0) * x * x + linear.get(1, 1) * y * y;
        double aggression = config.brakeAggression.get();
        if (!Double.isFinite(a) || !Double.isFinite(b)
                || !Double.isFinite(aggression) || aggression <= 0.0) {
            throw new IllegalStateException("Invalid fitted braking coefficients or aggression");
        }
        // The installed native solver is stable for positive quadratic fits, even
        // when their linear coefficient is negative. Preserve that behavior exactly.
        if (a > 0.0) return super.getVelocityToBrakeInTime(distanceRemaining, closestTangent, heading);
        if (b <= 0.0) {
            throw new IllegalStateException("Braking fit has no increasing positive-speed branch");
        }
        double forwardLimit = config.maxAchievableForwardVelocity.get();
        double strafeLimit = config.maxAchievableStrafeVelocity.get();
        if (!Double.isFinite(forwardLimit) || forwardLimit <= 0.0
                || !Double.isFinite(strafeLimit) || strafeLimit <= 0.0 || x + y <= 0.0) {
            throw new IllegalStateException("Invalid attainable velocity for fitted braking inversion");
        }
        // Same directional speed envelope as Pedro's mecanum drivetrain. Restrict
        // a concave fit to both its increasing branch and the identified speed range.
        double attainableSpeed = 1.0 / (x / forwardLimit + y / strafeLimit);
        double maximumSpeed = a < 0.0 ? Math.min(attainableSpeed, -b / (2.0 * a)) : attainableSpeed;
        double distance = Math.abs(distanceRemaining) / aggression;
        double maximumDistance = maximumSpeed * (b + a * maximumSpeed);
        double speed;
        if (distance >= maximumDistance) {
            // A distance outside the fitted branch permits the available path speed;
            // it must not create NaN, reverse motion, or an unbounded high root.
            speed = maximumSpeed;
        } else if (a == 0.0) {
            speed = distance / b;
        } else {
            // Rationalized low root avoids cancellation when oblique coefficients
            // almost cancel to zero. The discriminant is nonnegative on this branch.
            double discriminant = Math.max(0.0, b * b + 4.0 * a * distance);
            speed = 2.0 * distance / (b + Math.sqrt(discriminant));
        }
        return Math.copySign(Math.min(maximumSpeed, speed), distanceRemaining);
    }

    @Override public void reset() {
        super.reset();
        continuingCoast = false;
    }
}
