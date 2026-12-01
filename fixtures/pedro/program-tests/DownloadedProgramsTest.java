package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.PathTracker;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.junit.Test;

import java.lang.reflect.Field;
import static org.junit.Assert.*;

/** Executes the menu OpMode constructors from the browser downloads, without starting robot hardware. */
public final class DownloadedProgramsTest {
    private static final double EPS = 1e-9;

    private static PedroRoutine selected(Class<? extends PlannedPedroAuto> type, String title) throws Exception {
        Autonomous menu = type.getAnnotation(Autonomous.class);
        assertNotNull(menu);
        assertEquals(title, menu.name());
        assertEquals("Planner", menu.group());
        PlannedPedroAuto program = type.getConstructor().newInstance();
        Field field = PlannedPedroAuto.class.getDeclaredField("routine");
        field.setAccessible(true);
        return (PedroRoutine) field.get(program);
    }

    @Test public void straightUsesItsOwnStartAndOneTwentyInchLine() throws Exception {
        PedroRoutine routine = selected(BlueHive.class, "Blue Hive");
        assertPose(routine.startPose, 2, 3, 0);
        assertArrayEquals(new int[]{0}, routine.kinds);
        assertArrayEquals(new boolean[]{false}, routine.reversalStops);
        assertEquals(0, routine.markers[0].length);
        ConfigVar<Double> limit = ConfigVar.of(30.0);
        Path[] paths = routine.paths.apply(limit);
        assertEquals(1, paths.length);
        assertEquals(1, paths[0].getSegments().size());
        assertEquals(20, paths[0].getSegments().get(0).curve.length(), EPS);
        assertPose(paths[0].endPose(), 22, 3, 0);
        PathTracker tracker = new PathTracker(paths[0]);
        try {
            assertEquals(11, limit.get(), EPS);
        } finally {
            tracker.release();
        }
        assertEquals(30, limit.get(), EPS);
    }

    @Test public void cyclePreservesGroupsSpeedsCurveHeadingMarkersAndCommandOrder() throws Exception {
        PedroRoutine routine = selected(Auto4PointCycle.class, "4PointCycle");
        assertPose(routine.startPose, -4, 1, 0);
        assertArrayEquals(new int[]{0, 0, 2, 3, 1, 0}, routine.kinds);
        assertArrayEquals(new double[]{0, 0, .45, 0, Math.PI / 4, 0}, routine.values, EPS);
        assertArrayEquals(new String[]{"", "", "", "device-1", "", ""}, routine.deviceIds);
        assertArrayEquals(new String[]{"", "", "", "stop", "", ""}, routine.commands);
        assertArrayEquals(new boolean[]{true, false, false}, routine.reversalStops);
        assertEquals(3, routine.markers.length);
        assertEquals(1, routine.markers[0].length);
        PlannedPedroRoute.Marker m = routine.markers[0][0];
        assertEquals("collect", m.id);
        assertEquals(1, m.stepIndex);
        assertEquals(1, m.segmentIndex);
        assertEquals(.45, m.progress, EPS);
        assertEquals("device-1", m.deviceId);
        assertEquals("power", m.command);
        assertEquals(.4, m.value, EPS);
        assertEquals(0, routine.markers[1].length);
        assertEquals(0, routine.markers[2].length);

        ConfigVar<Double> limit = ConfigVar.of(30.0);
        Path[] paths = routine.paths.apply(limit);
        assertEquals(3, paths.length);
        assertEquals(2, paths[0].getSegments().size());
        PathSegment second = paths[0].getSegments().get(1);
        BezierCurve curve = (BezierCurve) second.curve;
        assertPoint(curve.getControlPoints().get(1), 11, 1);
        assertPoint(curve.getControlPoints().get(2), 14, 5);
        assertEquals(Math.PI / 2 * curve.pathCompletion(.5), second.heading(.5), EPS);
        PathTracker tracker = new PathTracker(paths[0]);
        try {
            assertEquals(7, limit.get(), EPS);
            tracker.advance();
            double length = 0;
            Vector2D previous = curve.get(0);
            for (int i = 1; i <= 256; i++) {
                Vector2D point = curve.get(i / 256.0);
                length += Math.hypot(point.x() - previous.x(), point.y() - previous.y());
                previous = point;
            }
            assertEquals(length / 4, limit.get(), EPS);
        } finally {
            tracker.release();
        }
        assertEquals(30, limit.get(), EPS);
        assertPose(paths[0].endPose(), 14, 11, Math.PI / 2);
        assertPose(paths[1].endPose(), 14, 5, Math.PI / 2);
        assertPose(paths[2].endPose(), 18, 5, 3 * Math.PI / 4);
    }

    private static void assertPose(Pose pose, double x, double y, double heading) {
        assertEquals(x, pose.x(), EPS);
        assertEquals(y, pose.y(), EPS);
        assertEquals(heading, pose.heading(), EPS);
    }

    private static void assertPoint(Vector2D point, double x, double y) {
        assertEquals(x, point.x(), EPS);
        assertEquals(y, point.y(), EPS);
    }
}
