package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl.ForceStopException;
import com.qualcomm.robotcore.util.RobotLog;
import org.junit.Test;
import org.mockito.MockedConstruction;
import org.mockito.MockedStatic;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

/** Run the generated OpMode itself with deterministic START, STOP, hardware and telemetry. */
public class PlannedPedroLifecycleTest {
    private static final int PATH = 0, TURN = 1, WAIT = 2, DEVICE = 3;

    @Test public void initFailureRemainsVisibleThroughStartAndDoesNotArm() throws Exception {
        runScenario(PATH, true, false);
    }

    @Test public void stopDuringPathPreventsNextOperation() throws Exception {
        runScenario(PATH, false, false);
    }

    @Test public void stopDuringTurnPreventsNextHoldOrOperation() throws Exception {
        runScenario(TURN, false, false);
    }

    @Test public void stopDuringWaitPreventsNextOperation() throws Exception {
        runScenario(WAIT, false, false);
    }

    @Test public void stopDuringMechanismCommandPreventsNextOperation() throws Exception {
        runScenario(DEVICE, false, false);
    }

    @Test public void sdkForceStopSurvivesDisconnectedDriveCleanup() throws Exception {
        runScenario(PATH, false, true);
    }

    private static void runScenario(int kind, boolean badInit, boolean forceStop) throws Exception {
        PlannedPedroAuto auto = mock(PlannedPedroAuto.class);
        // Mockito allocates the OpMode without starting the SDK or Android UI.
        field(auto, "error", "");
        field(auto, "phase", "INIT");
        doCallRealMethod().when(auto).runOpMode();
        AtomicBoolean started = new AtomicBoolean(!badInit);
        AtomicBoolean stopped = new AtomicBoolean(false);
        when(auto.isStarted()).thenAnswer(call -> started.get());
        when(auto.isStopRequested()).thenAnswer(call -> stopped.get());
        when(auto.opModeIsActive()).thenAnswer(call -> started.get() && !stopped.get());
        doAnswer(call -> { started.set(true); return null; }).when(auto).sleep(100);
        doAnswer(call -> { stopped.set(true); return null; }).when(auto).sleep(50);

        Pose start = PlannedPedroRoute.startPose();
        Path path = PlannedPedroRoute.paths(ConfigVar.of(30.0))[0];
        Follower follower = mock(Follower.class);
        PlannerPedroLocalizer localizer = mock(PlannerPedroLocalizer.class);
        when(follower.pose()).thenReturn(start);
        ForceStopException sdkStop = new ForceStopException();
        doAnswer(call -> {
            stopped.set(true);
            if (forceStop) throw sdkStop;
            return null;
        }).when(follower).update();

        FtcDashboard dashboard = mock(FtcDashboard.class);
        try (MockedStatic<FtcDashboard> dashboards = mockStatic(FtcDashboard.class);
             MockedStatic<RobotLog> log = mockStatic(RobotLog.class);
             MockedConstruction<MultipleTelemetry> telemetry = mockConstruction(MultipleTelemetry.class);
             MockedStatic<PlannedPedroRoute> route = mockStatic(PlannedPedroRoute.class);
             MockedConstruction<PlannerPedroRobot> robots = mockConstruction(PlannerPedroRobot.class, (robot, unused) -> {
                 field(robot, "follower", follower);
                 field(robot, "localizer", localizer);
                 if (forceStop) doThrow(new IllegalStateException("drive disconnected")).when(robot).close();
             });
             MockedConstruction<PlannedDevices> devices = mockConstruction(PlannedDevices.class, (bindings, unused) ->
                     doAnswer(call -> { stopped.set(true); return null; }).when(bindings).apply("first", "power", 0.5))) {
            dashboards.when(FtcDashboard::getInstance).thenReturn(dashboard);
            // An invalid operation count makes INIT fail after both owners have been acquired.
            route.when(PlannedPedroRoute::startPose).thenReturn(start);
            route.when(() -> PlannedPedroRoute.paths(nullable(ConfigVar.class))).thenReturn(kind == PATH ? new Path[]{path} : new Path[0]);
            route.when(PlannedPedroRoute::kinds).thenReturn(new int[]{kind, DEVICE});
            route.when(PlannedPedroRoute::values).thenReturn(badInit ? new double[0] :
                    new double[]{kind == DEVICE ? .5 : 1, .5});
            route.when(PlannedPedroRoute::deviceIds).thenReturn(new String[]{"first", "sentinel"});
            route.when(PlannedPedroRoute::commands).thenReturn(new String[]{"power", "power"});
            route.when(PlannedPedroRoute::markers).thenReturn(new PlannedPedroRoute.Marker[kind == PATH ? 1 : 0][0]);
            route.when(PlannedPedroRoute::reversalStops).thenReturn(new boolean[kind == PATH ? 1 : 0]);

            if (forceStop) {
                ForceStopException failure = assertThrows(ForceStopException.class, auto::runOpMode);
                assertSame(sdkStop, failure);
                assertEquals("drive disconnected", failure.getSuppressed()[0].getMessage());
            } else {
                auto.runOpMode();
            }
            PlannedDevices bindings = devices.constructed().get(0);
            verify(auto).waitForStart();
            verify(robots.constructed().get(0)).close();
            verify(bindings).close();
            verify(bindings, never()).apply("sentinel", "power", .5);
            verify(follower, times(!badInit && kind == PATH ? 1 : 0)).follow(path);
            verify(follower, times(!badInit && (kind == WAIT || kind == TURN) ? 1 : 0)).hold(any(Pose.class));
            if (badInit) {
                verify(auto).sleep(100);
                verify(auto).sleep(50);
                verify(telemetry.constructed().get(0), atLeastOnce()).addData(eq("Error / action"),
                        (Object) contains("Exported route arrays do not match"));
                verify(bindings, never()).start();
                verify(localizer, never()).captureBaseline();
            } else {
                verify(bindings).start();
                verify(localizer).captureBaseline();
                verify(bindings, times(kind == DEVICE ? 1 : 0)).apply("first", "power", .5);
            }
        }
    }

    private enum Arrival { SETTLE, DWELL, STOP, TIMEOUT }

    @Test public void reversalAwaitsFreshSettledMeasurementsThenFiresBothEndpointsOnce() throws Exception {
        runReversal(Arrival.SETTLE);
    }

    @Test public void stopDuringReversalCannotDispatchItsEndpointsOrStartReturn() throws Exception {
        runReversal(Arrival.STOP);
    }

    @Test public void timeoutDuringReversalCannotDispatchItsEndpointsOrStartReturn() throws Exception {
        runReversal(Arrival.TIMEOUT);
    }

    @Test public void disturbanceDuringAnAuthoredPauseRequiresFreshSettlingBeforeTheReturnPath() throws Exception {
        runReversal(Arrival.DWELL);
    }

    private static void runReversal(Arrival arrival) throws Exception {
        PlannedPedroAuto auto = mock(PlannedPedroAuto.class);
        field(auto, "error", "");
        field(auto, "lastTelemetry", Long.MAX_VALUE / 2); // Exercise only forced telemetry.
        doCallRealMethod().when(auto).runOpMode();
        AtomicBoolean stopped = new AtomicBoolean();
        when(auto.isStarted()).thenReturn(true);
        when(auto.isStopRequested()).thenAnswer(call -> stopped.get());
        when(auto.opModeIsActive()).thenAnswer(call -> !stopped.get());
        doAnswer(call -> { stopped.set(true); return null; }).when(auto).sleep(50);

        Vector2D start = Vector2D.cartesian(0, -24), cusp = Vector2D.cartesian(0, 0);
        Path incoming = new AtomicPath(new Line(start, cusp)).constant(0);
        Path outgoing = new AtomicPath(new Line(cusp, start)).constant(0);
        PlannerPedroLocalizer localizer = mock(PlannerPedroLocalizer.class);
        Follower follower = mock(Follower.class);
        AtomicInteger frame = new AtomicInteger();
        AtomicLong observation = new AtomicLong();
        List<String> calls = new ArrayList<>();
        when(localizer.observationSequence()).thenAnswer(call -> observation.get());
        // Model Pedro already reporting its tracker finished. Pose, velocity and freshness must still gate release.
        when(follower.isBusy()).thenReturn(false);
        when(follower.pathIndex()).thenReturn(1);
        when(follower.parametricCompletion()).thenReturn(0.0);
        when(follower.pose()).thenAnswer(call -> {
            int n = frame.get();
            double y = n == 1 ? -1 : n == 7 ? 2 * PlannedPedroConfig.POSITION_TOLERANCE : 0;
            if (arrival == Arrival.DWELL && n == 11) y = .25 * PlannedPedroConfig.POSITION_TOLERANCE;
            return new Pose(0, y,
                    n == 8 ? 2 * PlannedPedroConfig.HEADING_TOLERANCE : 0);
        });
        when(follower.velocity()).thenAnswer(call -> new Velocity(0,
                frame.get() <= 2 || frame.get() == 12 ? 20 : frame.get() == 6 ? 2 * PlannedPedroConfig.VELOCITY_TOLERANCE : 0, 0));
        when(follower.twist()).thenReturn(new Twist(0, 0, 0));
        doAnswer(call -> {
            int n = frame.incrementAndGet();
            assertTrue("Return did not resume after settling", n <= (arrival == Arrival.DWELL ? 14 : 11));
            if (n != 3 && n != 5 && n != 10) observation.incrementAndGet();
            if (n == 3 && arrival == Arrival.STOP) stopped.set(true);
            if (n == 3 && arrival == Arrival.TIMEOUT) field(auto, "timeoutSeconds", 0.0);
            return null;
        }).when(follower).update();
        doAnswer(call -> { calls.add("follow-return@" + frame.get()); return null; }).when(follower).follow(outgoing);

        try (MockedStatic<FtcDashboard> dashboards = mockStatic(FtcDashboard.class);
             MockedStatic<RobotLog> log = mockStatic(RobotLog.class);
             MockedConstruction<MultipleTelemetry> telemetry = mockConstruction(MultipleTelemetry.class);
             MockedStatic<PlannedPedroRoute> route = mockStatic(PlannedPedroRoute.class, CALLS_REAL_METHODS);
             MockedConstruction<PlannerPedroRobot> robots = mockConstruction(PlannerPedroRobot.class, (robot, unused) -> {
                 field(robot, "follower", follower);
                 field(robot, "localizer", localizer);
             });
             MockedConstruction<PlannedDevices> devices = mockConstruction(PlannedDevices.class, (bindings, unused) ->
                     doAnswer(call -> {
                         String id = call.getArgument(0);
                         calls.add(id + "@" + frame.get());
                         if ("out".equals(id)) stopped.set(true);
                         return null;
                     }).when(bindings).apply(anyString(), anyString(), anyDouble()))) {
            FtcDashboard dashboard = mock(FtcDashboard.class);
            dashboards.when(FtcDashboard::getInstance).thenReturn(dashboard);
            route.when(() -> PlannedPedroRoute.paths(nullable(ConfigVar.class))).thenReturn(new Path[]{incoming, outgoing});
            boolean pause = arrival == Arrival.DWELL;
            int[] kinds = pause ? new int[]{PATH, DEVICE, WAIT, PATH} : new int[]{PATH, PATH};
            route.when(PlannedPedroRoute::kinds).thenReturn(kinds);
            route.when(PlannedPedroRoute::values).thenReturn(new double[kinds.length]);
            route.when(PlannedPedroRoute::deviceIds).thenReturn(pause ? new String[]{"", "act", "", ""} : new String[]{"", ""});
            route.when(PlannedPedroRoute::commands).thenReturn(pause ? new String[]{"", "stop", "", ""} : new String[]{"", ""});
            route.when(PlannedPedroRoute::reversalStops).thenReturn(new boolean[]{true, false});
            route.when(PlannedPedroRoute::markers).thenReturn(new PlannedPedroRoute.Marker[][]{
                    {new PlannedPedroRoute.Marker("near", 0, 0, .9, "near", "power", .5),
                     new PlannedPedroRoute.Marker("end", 0, 0, 1, "end", "stop", 0)},
                    {new PlannedPedroRoute.Marker("out", 1, 0, 0, "out", "power", -.5)}
            });

            auto.runOpMode();
            verify(follower).follow(incoming);
            verify(robots.constructed().get(0)).close();
            verify(devices.constructed().get(0)).close();
            if (arrival == Arrival.SETTLE) {
                assertEquals(Arrays.asList("near@1", "end@11", "follow-return@11", "out@11"), calls);
            } else if (pause) {
                assertEquals(Arrays.asList("near@1", "end@11", "act@11", "follow-return@14", "out@14"), calls);
                verify(follower, times(2)).hold(argThat(pose -> Math.abs(pose.y()) < 1e-9));
            } else {
                assertEquals(Arrays.asList("near@1"), calls);
                verify(follower, never()).follow(outgoing);
            }
            if (arrival == Arrival.TIMEOUT) verify(telemetry.constructed().get(0), atLeastOnce())
                    .addData(eq("Error / action"), (Object) contains("timed out"));
        }
    }

    private static void field(Object object, String name, Object value) throws ReflectiveOperationException {
        Field field = object.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.set(object, value);
    }
}
