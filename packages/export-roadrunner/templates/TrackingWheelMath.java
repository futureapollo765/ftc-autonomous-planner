package org.firstinspires.ftc.teamcode.ftcplan;

/** Translation at the configured pose origin from rolling distances and IMU rotation. */
final class TrackingWheelMath {
    private final double[] cosine;
    private final double[] sine;
    private final double[] offsets;
    private final double xx;
    private final double xy;
    private final double yy;
    private final double determinant;

    TrackingWheelMath(double[] cosine, double[] sine, double[] offsets) {
        if (cosine.length < 2 || cosine.length != sine.length || cosine.length != offsets.length) {
            throw new IllegalArgumentException("At least two tracking wheels with matching geometry arrays are required");
        }
        this.cosine = cosine.clone();
        this.sine = sine.clone();
        this.offsets = offsets.clone();
        double sumXX = 0.0;
        double sumXY = 0.0;
        double sumYY = 0.0;
        for (int i = 0; i < cosine.length; i++) {
            if (!Double.isFinite(cosine[i]) || !Double.isFinite(sine[i]) || !Double.isFinite(offsets[i])) {
                throw new IllegalArgumentException("Tracking wheel geometry must be finite");
            }
            if (Math.abs(cosine[i] * cosine[i] + sine[i] * sine[i] - 1.0) > 1e-6) {
                throw new IllegalArgumentException("Tracking wheel rolling directions must be unit vectors");
            }
            sumXX += cosine[i] * cosine[i] / cosine.length;
            sumXY += cosine[i] * sine[i] / cosine.length;
            sumYY += sine[i] * sine[i] / cosine.length;
        }
        xx = sumXX;
        xy = sumXY;
        yy = sumYY;
        determinant = xx * yy - xy * xy;
        if (!Double.isFinite(determinant) || determinant < 1e-4) {
            throw new IllegalArgumentException("Tracking wheel directions must span two independent translation axes");
        }
    }

    /** Uses inches/radians for displacements, or inches/second and radians/second for velocities. */
    double[] solve(double[] rolling, double rotation) {
        if (rolling.length != offsets.length || !Double.isFinite(rotation)) {
            throw new IllegalArgumentException("Invalid tracking wheel observation");
        }
        double projectedX = 0.0;
        double projectedY = 0.0;
        for (int i = 0; i < rolling.length; i++) {
            // A pod at (x,y) rolls (x*sin(a)-y*cos(a))*rotation during pure rotation.
            double translation = rolling[i] - offsets[i] * rotation;
            if (!Double.isFinite(translation)) throw new IllegalArgumentException("Invalid tracking wheel distance or velocity");
            projectedX += cosine[i] * translation / rolling.length;
            projectedY += sine[i] * translation / rolling.length;
        }
        double x = (yy * projectedX - xy * projectedY) / determinant;
        double y = (xx * projectedY - xy * projectedX) / determinant;
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            throw new IllegalArgumentException("Invalid tracking wheel translation");
        }
        return new double[]{x, y};
    }
}
