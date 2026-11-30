package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.controllers.Controller;

/**
 * Stateless autonomous heading feedback in radians -> turn power.
 * Foresight evaluates both present and projected error in one update, so this
 * controller must not advance a timer, integrator or slew limiter per call.
 * Raw AutoTune results remain intact; this is a separate conservative runtime limit.
 */
final class PlannerHeadingControl implements Controller {
    private final double requestedP, effectiveP, deadbandRadians, maxFeedback;

    PlannerHeadingControl(double requestedP, double kpLimit,
                          double deadbandDegrees, double maxFeedback) {
        positive("Selected heading kP", requestedP);
        positive("HEADING_KP_LIMIT", kpLimit);
        if (!Double.isFinite(deadbandDegrees) || deadbandDegrees < 0 || deadbandDegrees >= 180) {
            throw new IllegalArgumentException("HEADING_DEADBAND_DEGREES must be finite and in [0, 180)");
        }
        positive("MAX_HEADING_FEEDBACK", maxFeedback);
        if (maxFeedback > 1) throw new IllegalArgumentException("MAX_HEADING_FEEDBACK must be <= 1");
        this.requestedP = requestedP;
        effectiveP = Math.min(requestedP, kpLimit);
        deadbandRadians = Math.toRadians(deadbandDegrees);
        this.maxFeedback = maxFeedback;
    }

    @Override public double calculate(double target, double error) {
        if (!Double.isFinite(target) || !Double.isFinite(error)) {
            throw new IllegalStateException("Non-finite heading controller input");
        }
        double wrapped = Math.atan2(Math.sin(error), Math.cos(error));
        double magnitude = Math.max(0.0, Math.abs(wrapped) - deadbandRadians);
        if (magnitude == 0.0) return 0.0;
        // Subtract the deadband width so the response is continuous at its edge.
        return Math.copySign(Math.min(maxFeedback, effectiveP * magnitude), wrapped);
    }

    double requestedP() { return requestedP; }
    double effectiveP() { return effectiveP; }
    double deadbandDegrees() { return Math.toDegrees(deadbandRadians); }
    double maxFeedback() { return maxFeedback; }

    private static void positive(String label, double value) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException(label + " must be finite and positive");
        }
    }
}
