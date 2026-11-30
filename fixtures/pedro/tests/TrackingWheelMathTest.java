package org.firstinspires.ftc.teamcode.ftcplan;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertThrows;

public class TrackingWheelMathTest {
    private static final double EPS = 1e-9;

    @Test public void orthogonalWheelsSeparateTranslationFromOffsetRotation() {
        TrackingWheelMath math = new TrackingWheelMath(
                new double[] {1, 0}, new double[] {0, 1}, new double[] {-2, 5});
        assertArrayEquals(new double[] {10, -6},
                math.solve(new double[] {9, -3.5}, .5), EPS);
        assertArrayEquals(new double[] {0, 0},
                math.solve(new double[] {-1, 2.5}, .5), EPS);
    }

    @Test public void obliqueRedundantWheelRecoversSameTranslation() {
        double diagonal = Math.sqrt(.5);
        double[] cosine = {1, 0, diagonal};
        double[] sine = {0, 1, diagonal};
        double[] offsets = {2, -3, 4};
        double[] rolling = new double[3];
        for (int i = 0; i < rolling.length; i++) {
            rolling[i] = cosine[i] * 8 + sine[i] * 5 + offsets[i] * -.2;
        }
        TrackingWheelMath math = new TrackingWheelMath(cosine, sine, offsets);
        assertArrayEquals(new double[] {8, 5}, math.solve(rolling, -.2), EPS);
    }

    @Test public void constructorDoesNotKeepMutableGeometryArrays() {
        double[] cosine = {1, 0}, sine = {0, 1}, offsets = {-2, 5};
        TrackingWheelMath math = new TrackingWheelMath(cosine, sine, offsets);
        cosine[0] = 0;
        sine[0] = 1;
        offsets[0] = 100;
        assertArrayEquals(new double[] {10, -6},
                math.solve(new double[] {9, -3.5}, .5), EPS);
    }

    @Test public void invalidOrDegenerateGeometryIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> new TrackingWheelMath(
                new double[] {1, 1}, new double[] {0, 0}, new double[] {0, 0}));
        assertThrows(IllegalArgumentException.class, () -> new TrackingWheelMath(
                new double[] {2, 0}, new double[] {0, 1}, new double[] {0, 0}));
        assertThrows(IllegalArgumentException.class, () -> new TrackingWheelMath(
                new double[] {1}, new double[] {0}, new double[] {0}));
        assertThrows(IllegalArgumentException.class, () -> new TrackingWheelMath(
                new double[] {1, 0}, new double[] {0, 1}, new double[] {0, Double.NaN}));
    }

    @Test public void invalidObservationsCannotGenerateLocalizerMotion() {
        TrackingWheelMath math = new TrackingWheelMath(
                new double[] {1, 0}, new double[] {0, 1}, new double[] {-2, 5});
        assertThrows(IllegalArgumentException.class, () -> math.solve(new double[] {1}, 0));
        assertThrows(IllegalArgumentException.class,
                () -> math.solve(new double[] {1, Double.POSITIVE_INFINITY}, 0));
        assertThrows(IllegalArgumentException.class,
                () -> math.solve(new double[] {1, 2}, Double.NaN));
    }
}
