package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.PathSegment;
import org.junit.Test;

import java.io.StringWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

public class PlannerControlTraceTest {
    @Test public void fieldAxesKeepApproachAndReturnDistinctThroughHold() {
        Follower follower = mock(Follower.class);
        when(follower.mode()).thenReturn(Follower.Mode.FOLLOW);
        when(follower.pose()).thenReturn(new Pose(-1, 0, Math.PI / 2));
        when(follower.closestPose()).thenReturn(Pose.zero());
        when(follower.currentSegment()).thenReturn(mock(PathSegment.class));
        when(follower.closestTangent()).thenReturn(Vector2D.jHat());
        when(follower.velocity()).thenReturn(new Velocity(0, 10, 0));
        PlannerControlTrace.Frame f = new PlannerControlTrace.Frame();
        f.motion(follower, Follower.Mode.FOLLOW, Vector2D.iHat(), .1, 12, DrivePowers.zero());
        assertEquals(10, f.measuredY, 0);
        assertEquals(12, f.targetY, 0);
        assertEquals(1, f.lateralError, 0);
        assertEquals(1, f.correctionX, 0);
        assertEquals(.1, f.headingCorrection, 0);
        when(follower.mode()).thenReturn(Follower.Mode.HOLD);
        f.motion(follower, Follower.Mode.FOLLOW, Vector2D.iHat(), .1, 12, DrivePowers.zero());
        assertTrue(f.transition);
        assertTrue(Double.isNaN(f.targetY));
        f.motion(follower, Follower.Mode.HOLD, Vector2D.iHat(), .1, 12, new DrivePowers(.2,.3,-.05));
        assertEquals(0, f.targetY, 0);
        assertEquals(-.3, f.correctionX, 1e-12);
        assertEquals(.2, f.correctionY, 1e-12);
        assertEquals(-.05, f.headingCorrection, 0);
        assertTrue(Double.isNaN(f.lateralError));
        when(follower.mode()).thenReturn(Follower.Mode.FOLLOW);
        when(follower.closestTangent()).thenReturn(Vector2D.jHat().times(-1));
        f.motion(follower, Follower.Mode.FOLLOW, Vector2D.zero(), 0, 12, DrivePowers.zero());
        assertEquals(-12, f.targetY, 0);
        assertEquals(10, f.measuredY, 0);
    }

    @Test public void circularBufferKeepsChronologicalFramesAndReplacesLatestCsv() throws Exception {
        PlannerControlTrace trace = new PlannerControlTrace(2);
        trace.operation(2,1);
        trace.next(100);
        trace.next(110).readTime = 7;
        trace.next(135).readTime = 5;
        assertEquals(.000025, trace.intervalMillis(), 1e-12);
        StringWriter saved = new StringWriter();
        trace.writeCsv(saved);
        String[] rows = saved.toString().split("\n");
        assertEquals(3, rows.length);
        assertTrue(rows[1].startsWith("1,110,10,0,0,7,"));
        assertTrue(rows[2].startsWith("2,135,25,0,0,5,"));
        assertEquals(rows[0].split(",").length, rows[2].split(",").length);
        Path dir = Files.createTempDirectory("planner-trace-test");
        Path file = dir.resolve(PlannerControlTrace.FILENAME);
        try {
            trace.save(dir.toFile());
            trace.next(160);
            trace.save(dir.toFile());
            List<String> lines = Files.readAllLines(file);
            assertEquals(3, lines.size());
            assertTrue(lines.get(2).startsWith("3,160,25,"));
        } finally {
            Files.deleteIfExists(file);
            Files.deleteIfExists(dir);
        }
    }
}
