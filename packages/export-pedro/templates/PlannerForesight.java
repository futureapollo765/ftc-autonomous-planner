package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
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

    @Override public void reset() {
        super.reset();
        continuingCoast = false;
    }
}
