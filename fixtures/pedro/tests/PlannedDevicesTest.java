package org.firstinspires.ftc.teamcode.ftcplan;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.CancellationException;
import org.junit.Before;
import org.junit.Test;
import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

public class PlannedDevicesTest {
    private final Map<String, Object> hardware = new HashMap<>();
    private final DcMotorEx motor = mock(DcMotorEx.class);
    private final CRServo servo = mock(CRServo.class);

    @Before public void buildTestMap() {
        for (String name : PlannedPedroConfig.MOTOR_NAMES) hardware.put(name, mock(DcMotorEx.class));
        for (String name : PlannedPedroConfig.POD_NAMES) hardware.put(name, mock(DcMotorEx.class));
        hardware.put(PlannedPedroConfig.IMU_NAME, mock(IMU.class));
        hardware.put("testMotor", motor);
        hardware.put("testServo", servo);
    }

    private PlannedDevices open() {
        return new PlannedDevices(new PlannedDevices.DeviceLookup() {
            public <T> T get(Class<T> type, String name) {
                return type.cast(hardware.get(name));
            }
        });
    }

    @Test public void commandsLatchAfterStartAndOutputsStopOnClose() {
        PlannedDevices devices = open();
        assertThrows(IllegalStateException.class, () -> devices.apply("test-output-a", "power", .4));
        devices.start();
        devices.apply("test-output-a", "power", .4);
        devices.apply("test-output-b", "power", -.3);
        verify(motor).setPower(.4);
        verify(servo).setPower(-.3);
        clearInvocations(motor, servo);
        devices.close();
        devices.close();
        verify(motor, times(1)).setPower(0);
        verify(servo, times(1)).setPower(0);
    }

    @Test public void oneGroupCallSetsAndStopsMembersAtTheirConfiguredRatios() {
        try (PlannedDevices devices = open()) {
            devices.start();
            clearInvocations(motor, servo);
            devices.apply("test-pair", "power", .8);
            verify(motor).setPower(.8);
            verify(servo).setPower(-.4);
            devices.apply("test-pair", "stop", 0);
            verify(motor).setPower(0);
            verify(servo).setPower(0);
        }
    }

    @Test public void activeSensorAliasIsRejectedBeforeAnyWrite() {
        DcMotorEx sensor = (DcMotorEx) hardware.get(PlannedPedroConfig.POD_NAMES[0]);
        hardware.put("testMotor", sensor);
        assertThrows(IllegalArgumentException.class, this::open);
        verifyNoInteractions(sensor);
    }

    @Test public void initializationErrorNamesMissingOutputAndRollsBackEarlierAcquisition() {
        hardware.remove("testServo");
        IllegalArgumentException failure = assertThrows(IllegalArgumentException.class, this::open);
        assertTrue(failure.getMessage().contains("testServo"));
        verify(motor, times(2)).setPower(0);
    }

    @Test public void invalidCommandAbortsRegistryAndStopsEveryOutput() {
        PlannedDevices devices = open();
        devices.start();
        devices.apply("test-output-b", "power", -.3);
        clearInvocations(motor, servo);
        assertThrows(IllegalArgumentException.class, () -> devices.apply("test-output-a", "power", 2));
        verify(motor).setPower(0);
        verify(servo).setPower(0);
        assertThrows(IllegalStateException.class, () -> devices.apply("test-output-a", "power", 0));
    }

    @Test public void sdkStopSignalWinsWhenMultipleControllersFailToStop() {
        PlannedDevices devices = open();
        IllegalStateException disconnect = new IllegalStateException("test disconnect");
        CancellationException stop = new CancellationException("test stop");
        doThrow(disconnect).when(motor).setPower(0);
        doThrow(stop).when(servo).setPower(0);
        assertSame(stop, assertThrows(CancellationException.class, devices::close));
        assertArrayEquals(new Throwable[] {disconnect}, stop.getSuppressed());
    }
}
