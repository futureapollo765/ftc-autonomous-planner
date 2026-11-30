package org.firstinspires.ftc.teamcode.ftcplan;

/** Conservative endpoint check only; the signed measured Pedro controller fits stay unchanged. */
final class PlannerHeadingSettling {
    // An endpoint must be almost stationary even if a fitted stopping model predicts zero.
    static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND = 0.10;

    private PlannerHeadingSettling() { }

    static boolean isSettled(double angularVelocity, double linearBrake,
                             double quadraticBrake, double headingTolerance) {
        if (!Double.isFinite(angularVelocity) || !Double.isFinite(linearBrake)
                || !Double.isFinite(quadraticBrake) || !Double.isFinite(headingTolerance)
                || headingTolerance <= 0) {
            return false;
        }
        double speed = Math.abs(angularVelocity);
        if (speed > MAX_ANGULAR_SPEED_RADIANS_PER_SECOND) return false;
        // Signed regression terms may cancel or become negative. Their magnitudes form
        // a conservative settling bound, without altering Pedro's tuned braking model.
        double stoppingBound = speed * Math.abs(linearBrake)
                + speed * speed * Math.abs(quadraticBrake);
        return Double.isFinite(stoppingBound) && stoppingBound <= headingTolerance;
    }
}
