package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl.ForceStopException;
import com.qualcomm.robotcore.util.RobotLog;
import org.junit.Test;
import org.mockito.MockedConstruction;
import org.mockito.MockedStatic;

import java.lang.reflect.Field;
import java.util.concurrent.atomic.AtomicBoolean;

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

    private static void field(Object object, String name, Object value) throws ReflectiveOperationException {
        Field field = object.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.set(object, value);
    }
}
