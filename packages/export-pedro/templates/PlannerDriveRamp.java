package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.drivetrain.DrivePowers;

/**
 * Startup translation-power envelope that accumulates command time, even while
 * the robot is stationary. It preserves mecanum translation ratios, leaves
 * heading feedback responsive, and never delays a zero command or braking.
 * This is an output-power ramp, not measured acceleration in inches/second^2.
 */
final class PlannerDriveRamp {
    private final double powerPerSecond;
    private double translationBudget;

    PlannerDriveRamp(double powerPerSecond) {
        if (!Double.isFinite(powerPerSecond) || powerPerSecond <= 0) {
            throw new IllegalArgumentException("DRIVE_STARTUP_POWER_PER_SECOND must be finite and positive");
        }
        this.powerPerSecond = powerPerSecond;
    }

    DrivePowers apply(DrivePowers request, double seconds, double cap) {
        return apply(request, seconds, cap, false);
    }

    DrivePowers apply(DrivePowers request, double seconds, double cap, boolean braking) {
        if (!Double.isFinite(seconds) || seconds < 0) {
            throw new IllegalArgumentException("Drive ramp elapsed time must be finite and nonnegative");
        }
        DrivePowers bounded = PlannerPedroRobot.limitedPowers(request, cap);
        double translation = Math.abs(bounded.forward()) + Math.abs(bounded.strafe());
        if (braking || translation == 0.0) {
            reset();
            return bounded;
        }
        translationBudget = Math.min(cap, translationBudget + powerPerSecond * seconds);
        double scale = Math.min(1.0, translationBudget / translation);
        return PlannerPedroRobot.limitedPowers(new DrivePowers(
                bounded.forward() * scale, bounded.strafe() * scale, bounded.turn()), cap);
    }

    void reset() { translationBudget = 0.0; }
    double translationBudget() { return translationBudget; }
    double powerPerSecond() { return powerPerSecond; }
}
