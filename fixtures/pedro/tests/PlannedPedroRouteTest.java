package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathTracker;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.curves.Curve;
import org.junit.Test;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import static org.junit.Assert.*;

/** Exercises the real Pedro 3.0.2 geometry and progress dispatcher, without hardware. */
public class PlannedPedroRouteTest {
    private static final double EPS = 1e-8;

    @Test public void speedOverridesSwitchAtTheJoinAndRestoreTheInitLimit() {
        for (double initial : new double[]{4.0, 30.0}) {
            ConfigVar<Double> speed = ConfigVar.of(initial);
            Path path = PlannedPedroRoute.paths(speed)[0];
            PathTracker tracker = new PathTracker(path);
            try {
                assertEquals(initial, speed.get(), 0);
                tracker.advance();
                // Nominal duration is five seconds over the sampled, curved second segment.
                Curve curve = tracker.current().curve;
                Vector2D last = curve.get(0);
                double distance = 0;
                for (int i = 1; i <= 256; i++) {
                    Vector2D current = curve.get(i / 256.0);
                    distance += Math.hypot(current.x() - last.x(), current.y() - last.y());
                    last = current;
                }
                assertEquals(Math.min(initial, distance / 5), speed.get(), 1e-10);
                tracker.advance();
                assertEquals(Math.min(initial, 6), speed.get(), 0);
                tracker.advance();
                assertEquals(initial, speed.get(), 0);
            } finally { tracker.release(); }
            assertEquals(initial, speed.get(), 0);
        }
    }

    @Test public void preservesCenteredStartAndAllFourExportedSegments() {
        Pose start = PlannedPedroRoute.startPose();
        assertEquals(0, start.x(), EPS);
        assertEquals(0, start.y(), EPS);
        assertEquals(Math.PI / 2, start.heading(), EPS);
        Path[] paths = PlannedPedroRoute.paths(ConfigVar.of(30.0));
        assertEquals(1, paths.length);
        assertEquals(4, paths[0].getSegments().size());
        double[][] points = {{0, 0}, {0, 36}, {24, 36}, {24, 12}, {0, 0}};
        for (int i = 0; i < 4; i++) {
            Curve curve = paths[0].getSegments().get(i).curve;
            assertPoint(points[i], curve.get(0));
            assertPoint(points[i + 1], curve.get(1));
        }
        assertArrayEquals(new int[] {0}, PlannedPedroRoute.kinds());
        assertArrayEquals(new int[] {0, 1, 2, 3}, PlannedPedroRoute.stepIndices()[0]);
        assertEquals(0, PlannedPedroRoute.markers()[0].length);
        // The export enables a test mechanism, but contains no mechanism actions.
        assertArrayEquals(new String[] {""}, PlannedPedroRoute.deviceIds());
        assertArrayEquals(new String[] {""}, PlannedPedroRoute.commands());
    }

    @Test public void preservesEveryCubicControlPointAndHeadingMode() {
        List<PathSegment> segments = PlannedPedroRoute.paths(ConfigVar.of(30.0))[0].getSegments();
        assertTrue(segments.get(0).curve instanceof Line);
        double[][][] interiorControls = {
            {{0, 44}, {24, 44}},
            {{24, 28}, {24, 20}},
            {{24, 4}, {8, 0}}
        };
        for (int i = 1; i < segments.size(); i++) {
            BezierCurve curve = (BezierCurve) segments.get(i).curve;
            assertEquals(4, curve.getControlPoints().size());
            assertPoint(interiorControls[i - 1][0], curve.getControlPoints().get(1));
            assertPoint(interiorControls[i - 1][1], curve.getControlPoints().get(2));
        }
        double north = Math.PI / 2, west = Math.PI;
        for (double t : new double[] {0, .25, .5, .75, 1}) {
            assertHeading(north, segments.get(0).heading(t));
            double distanceFraction = segments.get(1).curve.pathCompletion(t);
            assertHeading(north + distanceFraction * (west - north), segments.get(1).heading(t));
            // A native CompoundPath selects the following segment exactly at a shared
            // boundary. The final tangent segment begins facing down.
            assertHeading(t == 1 ? -Math.PI / 2 : west, segments.get(2).heading(t));
            Vector2D tangent = segments.get(3).curve.derivative(t);
            assertHeading(Math.atan2(tangent.y(), tangent.x()), segments.get(3).heading(t));
        }
        assertHeading(Math.PI, PlannedPedroRoute.paths(ConfigVar.of(30.0))[0].endPose().heading());
    }

    private static void assertHeading(double expected, double actual) {
        assertEquals(0, Math.atan2(Math.sin(actual - expected), Math.cos(actual - expected)), EPS);
    }

    @Test public void zeroAndEqualProgressMarkersRunOnceInSavedOrder() {
        Path path = PlannedPedroRoute.paths(ConfigVar.of(30.0))[0];
        PlannedPedroRoute.MarkerCursor cursor = new PlannedPedroRoute.MarkerCursor(path,
                new PlannedPedroRoute.Marker[] {
                        marker("zero", 0, 0), marker("a", 0, .5), marker("b", 0, .5)
                });
        List<String> calls = new ArrayList<>();
        cursor.advance(0, 0, () -> true, item -> calls.add(item.id));
        cursor.advance(0, 0, () -> true, item -> calls.add(item.id));
        assertEquals(Arrays.asList("zero"), calls);
        cursor.advance(0, .49, () -> true, item -> calls.add(item.id));
        assertEquals(1, calls.size());
        cursor.advance(0, .5, () -> true, item -> calls.add(item.id));
        cursor.advance(0, 1, () -> true, item -> calls.add(item.id));
        assertEquals(Arrays.asList("zero", "a", "b"), calls);
    }

    @Test public void markerDistanceUsesCurveArcLengthInsteadOfPlaybackTime() {
        Curve curve = PlannedPedroRoute.paths(ConfigVar.of(30.0))[0].getSegments().get(1).curve;
        double parameter = PlannedPedroRoute.markerParameter(curve, .30);
        assertTrue(parameter > 0 && parameter < 1);
        double total = approximateLength(curve, 1);
        double partial = approximateLength(curve, parameter);
        assertEquals(.30, partial / total, 1e-4);
        assertEquals(0, PlannedPedroRoute.markerParameter(curve, 0), 0);
        assertEquals(1, PlannedPedroRoute.markerParameter(curve, 1), 0);
    }

    @Test public void nativeSegmentTransitionDispatchesRemainingPreviousSegmentMarkers() {
        PlannedPedroRoute.MarkerCursor cursor = new PlannedPedroRoute.MarkerCursor(
                PlannedPedroRoute.paths(ConfigVar.of(30.0))[0], new PlannedPedroRoute.Marker[] {
                        marker("previous-end", 0, 1), marker("next-start", 1, 0)
                });
        List<String> calls = new ArrayList<>();
        cursor.advance(0, .9, () -> true, item -> calls.add(item.id));
        assertTrue(calls.isEmpty());
        cursor.advance(1, 0, () -> true, item -> calls.add(item.id));
        assertEquals(Arrays.asList("previous-end", "next-start"), calls);
    }

    @Test public void stoppedOrFailedCursorNeverDispatchesLaterCommands() {
        Path path = PlannedPedroRoute.paths(ConfigVar.of(30.0))[0];
        PlannedPedroRoute.Marker[] markers = {marker("first", 0, 0), marker("later", 0, 1)};
        List<String> calls = new ArrayList<>();
        PlannedPedroRoute.MarkerCursor stopped = new PlannedPedroRoute.MarkerCursor(path, markers);
        stopped.advance(0, 0, () -> false, item -> calls.add(item.id));
        stopped.advance(0, 1, () -> true, item -> calls.add(item.id));
        assertTrue(calls.isEmpty());

        PlannedPedroRoute.MarkerCursor failed = new PlannedPedroRoute.MarkerCursor(path, markers);
        assertThrows(IllegalStateException.class, () -> failed.advance(0, 1, () -> true, item -> {
            calls.add(item.id);
            throw new IllegalStateException("Simulated mechanism failure");
        }));
        failed.advance(0, 1, () -> true, item -> calls.add(item.id));
        assertEquals(Arrays.asList("first"), calls);
    }

    @Test public void nonfiniteFollowerProgressCancelsDispatch() {
        PlannedPedroRoute.MarkerCursor cursor = new PlannedPedroRoute.MarkerCursor(
                PlannedPedroRoute.paths(ConfigVar.of(30.0))[0], new PlannedPedroRoute.Marker[] {marker("first", 0, 0)});
        List<String> calls = new ArrayList<>();
        assertThrows(IllegalStateException.class, () ->
                cursor.advance(0, Double.NaN, () -> true, item -> calls.add(item.id)));
        cursor.advance(0, 1, () -> true, item -> calls.add(item.id));
        assertTrue(calls.isEmpty());
    }

    private static PlannedPedroRoute.Marker marker(String id, int segment, double progress) {
        return new PlannedPedroRoute.Marker(id, segment, segment, progress, "device-1", "power", .25);
    }

    private static void assertPoint(double[] expected, Vector2D actual) {
        assertEquals(expected[0], actual.x(), EPS);
        assertEquals(expected[1], actual.y(), EPS);
    }

    private static double approximateLength(Curve curve, double end) {
        double length = 0;
        Vector2D previous = curve.get(0);
        for (int i = 1; i <= 4096; i++) {
            Vector2D current = curve.get(end * i / 4096);
            length += Math.hypot(current.x() - previous.x(), current.y() - previous.y());
            previous = current;
        }
        return length;
    }
}
