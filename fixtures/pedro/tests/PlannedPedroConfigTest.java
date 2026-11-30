package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;

import static org.junit.Assert.*;

/** Configuration/SDK transforms only; supplied pod dimensions are not physical calibration. */
public class PlannedPedroConfigTest {
    private static final double EPS = 2e-6;
    private final Map<Field, Object> saved = new LinkedHashMap<>();

    @Before public void saveConfiguration() throws Exception {
        for (Field field : PlannedPedroConfig.class.getFields()) {
            if (Modifier.isStatic(field.getModifiers()) && !Modifier.isFinal(field.getModifiers())) {
                Object value = field.get(null);
                if (value instanceof int[]) value = ((int[]) value).clone();
                if (value instanceof double[]) value = ((double[]) value).clone();
                if (value instanceof String[]) value = ((String[]) value).clone();
                saved.put(field, value);
            }
        }
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = true;
    }

    @After public void restoreConfiguration() throws Exception {
        for (Map.Entry<Field, Object> entry : saved.entrySet()) {
            entry.getKey().set(null, entry.getValue());
        }
    }

    @Test public void normalizedPathSpeedCannotExceedUnityOrUseNonfiniteValues() {
        for (double invalid : new double[] {0, -.01, 1.01, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            PlannedPedroConfig.MAX_PATH_SPEED = invalid;
            assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        }
        PlannedPedroConfig.MAX_PATH_SPEED = .4;
        PlannedPedroConfig.validate();
    }

    @Test public void syntheticProjectExportsItsSensorNamesScalesAndSignedOffsets() {
        assertNotNull(PlannedPedroConfig.class.getAnnotation(Config.class));
        assertArrayEquals(new String[] {"frontLeft", "frontRight", "backLeft", "backRight"}, PlannedPedroConfig.MOTOR_NAMES);
        assertArrayEquals(new int[] {-1, 1, -1, 1}, PlannedPedroConfig.MOTOR_DIRECTIONS);
        assertArrayEquals(new int[] {-1, 1, -1, 1}, PlannedPedroConfig.ENCODER_DIRECTIONS);
        assertTrue(PlannedPedroConfig.USE_TRACKING_WHEELS);
        assertArrayEquals(new String[] {"testAxisA", "testAxisB"}, PlannedPedroConfig.POD_NAMES);
        assertArrayEquals(new int[] {-1, 1}, PlannedPedroConfig.POD_DIRECTIONS);
        assertArrayEquals(new double[] {Math.PI * 2 / 1024, Math.PI / 512},
                PlannedPedroConfig.POD_IN_PER_TICK, 1e-15);
        assertArrayEquals(new double[] {1, 0}, PlannedPedroConfig.POD_COS, 0);
        assertArrayEquals(new double[] {0, 1}, PlannedPedroConfig.POD_SIN, 0);
        assertArrayEquals(new double[] {-2, 5}, PlannedPedroConfig.POD_OFFSETS, 0);
        assertEquals(.022, PlannedPedroConfig.IN_PER_TICK, 1e-12);
        assertEquals(1.0, PlannedPedroConfig.MAX_DRIVE_POWER, 0);
        assertEquals(1.0, PlannedPedroConfig.MAX_PATH_SPEED, 0);
        assertFalse(PlannedPedroConfig.USE_STARTUP_POWER_RAMP);
        PlannedPedroConfig.validate();
    }

    @Test public void arbitraryMountUsesIntrinsicZyx() {
        assertTrue(PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION);
        double[][] hubRotation = hubRotation(PlannedPedroConfig.captureImuMount());
        double cosine = Math.cos(Math.PI / 6);
        // SDK baseline hub logo axis is +Z, USB axis is +Y.
        assertArrayEquals(new double[] {.5, 0, cosine},
                rotate(hubRotation, 0, 0, 1), EPS);
        assertArrayEquals(new double[] {-cosine, 0, .5},
                rotate(hubRotation, 0, 1, 0), EPS);
        assertArrayEquals(new double[] {0, 1, 0},
                rotate(hubRotation, 1, 0, 0), EPS);
    }

    @Test public void capturedMountDoesNotFollowDashboardEditsAfterInit() {
        PlannedPedroConfig.ImuMount captured = PlannedPedroConfig.captureImuMount();
        double cosine = Math.cos(Math.PI / 6);
        PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION = false;
        PlannedPedroConfig.LOGO_FACING = "DOWN";
        PlannedPedroConfig.USB_FACING = "FORWARD";
        PlannedPedroConfig.IMU_ROTATION_Z_DEGREES = -30;
        PlannedPedroConfig.IMU_ROTATION_X_DEGREES = -45;
        assertArrayEquals(new double[] {.5, 0, cosine},
                rotate(hubRotation(captured), 0, 0, 1), EPS);
        assertArrayEquals(new double[] {0, 0, -1},
                rotate(hubRotation(PlannedPedroConfig.captureImuMount()), 0, 0, 1), EPS);
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = false;
        assertArrayEquals(new double[] {-cosine, 0, .5},
                rotate(hubRotation(captured), 0, 1, 0), EPS);
        // Passive geometry inspection is allowed before confirmation; powered factory validation is not.
        hubRotation(PlannedPedroConfig.captureImuMount());
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
    }

    @Test public void imuConfirmationAndCardinalCompatibilityRemainRequired() {
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = false;
        assertTrue(assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate)
                .getMessage().contains("IMU_ORIENTATION_CONFIRMED"));
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = true;
        PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION = false;
        PlannedPedroConfig.LOGO_FACING = "UP";
        PlannedPedroConfig.USB_FACING = "DOWN";
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.USB_FACING = "NOT_A_DIRECTION";
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.USB_FACING = "FORWARD";
        PlannedPedroConfig.validate();
        double[][] rotation = hubRotation(PlannedPedroConfig.captureImuMount());
        assertArrayEquals(new double[] {0, 0, 1}, rotate(rotation, 0, 0, 1), EPS);
        assertArrayEquals(new double[] {0, 1, 0}, rotate(rotation, 0, 1, 0), EPS);
    }

    @Test public void nonfiniteArbitraryAnglesCannotReachImuInitialization() {
        PlannedPedroConfig.IMU_ROTATION_Z_DEGREES = Double.NaN;
        assertTrue(assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate)
                .getMessage().contains("IMU_ROTATION_Z_DEGREES"));
        PlannedPedroConfig.IMU_ROTATION_Z_DEGREES = 90;
        PlannedPedroConfig.IMU_ROTATION_Y_DEGREES = Double.POSITIVE_INFINITY;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.IMU_ROTATION_Y_DEGREES = 0;
        PlannedPedroConfig.IMU_ROTATION_X_DEGREES = Double.NEGATIVE_INFINITY;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
    }

    @Test public void finiteEquivalentFullTurnsCannotOverflowSdkFloatAngles() {
        PlannedPedroConfig.IMU_ROTATION_Z_DEGREES = Double.MAX_VALUE;
        PlannedPedroConfig.IMU_ROTATION_X_DEGREES = 30 + 360 * 1000;
        double[][] value = hubRotation(PlannedPedroConfig.captureImuMount());
        for (double[] row : value) for (double component : row) assertTrue(Double.isFinite(component));
    }

    @Test public void driveNamesDirectionsAndFallbackConversionAreValidatedBeforeHardwareUse() {
        PlannedPedroConfig.USE_TRACKING_WHEELS = false;
        PlannedPedroConfig.MOTOR_NAMES = new String[] {"frontLeft", "frontLeft", "backLeft", "backRight"};
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.MOTOR_NAMES = new String[] {"frontLeft", "frontRight", "backLeft", "backRight"};
        PlannedPedroConfig.ENCODER_DIRECTIONS = new int[] {-1, 0, -1, 1};
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.ENCODER_DIRECTIONS = new int[] {-1, 1, -1, 1};
        PlannedPedroConfig.IN_PER_TICK = 0;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.IN_PER_TICK = Double.NaN;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
    }

    @Test public void invalidPowerTimeoutAndFeedbackCannotPassValidation() {
        PlannedPedroConfig.MAX_DRIVE_POWER = 1.01;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.MAX_DRIVE_POWER = .20;
        PlannedPedroConfig.PATH_TIMEOUT_SECONDS = 0;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.PATH_TIMEOUT_SECONDS = 30;
        PlannedPedroConfig.HEADING_P = Double.POSITIVE_INFINITY;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
    }

    @Test public void inactivePodsDoNotAffectFallbackButActivePodsNeedValidGeometry() {
        PlannedPedroConfig.USE_TRACKING_WHEELS = false;
        PlannedPedroConfig.POD_NAMES = null;
        PlannedPedroConfig.validate();
        PlannedPedroConfig.USE_TRACKING_WHEELS = true;
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.POD_NAMES = new String[] {"testAxisA", "testAxisB"};
        PlannedPedroConfig.POD_COS = new double[] {1, 1};
        PlannedPedroConfig.POD_SIN = new double[] {0, 0};
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
    }

    private static double[][] hubRotation(PlannedPedroConfig.ImuMount mount) {
        if (!mount.arbitrary) {
            double[] logo = cardinalAxis(mount.logoFacing);
            double[] usb = cardinalAxis(mount.usbFacing);
            // The hub's +X axis is +Y cross +Z. Columns map physical hub axes
            // to FTC robot axes, independently of the SDK's internal chip alignment.
            double[] right = {
                    usb[1] * logo[2] - usb[2] * logo[1],
                    usb[2] * logo[0] - usb[0] * logo[2],
                    usb[0] * logo[1] - usb[1] * logo[0]
            };
            return new double[][] {
                    {right[0], usb[0], logo[0]},
                    {right[1], usb[1], logo[1]},
                    {right[2], usb[2], logo[2]}
            };
        }
        // The SDK Orientation descriptor is pure Java. Constructing the actual
        // RevHubOrientationOnRobot invokes Android OpenGLMatrix.setIdentityM,
        // unavailable in a JVM unit test. Assert the descriptor's exact convention,
        // then independently evaluate Rz * Ry * Rx to retain all physical-axis checks.
        Orientation descriptor = RevHubOrientationOnRobot.zyxOrientation(
                mount.zDegrees % 360.0, mount.yDegrees % 360.0, mount.xDegrees % 360.0);
        assertEquals(AxesReference.INTRINSIC, descriptor.axesReference);
        assertEquals(AxesOrder.ZYX, descriptor.axesOrder);
        assertEquals(AngleUnit.DEGREES, descriptor.angleUnit);
        assertTrue(Float.isFinite(descriptor.firstAngle));
        assertTrue(Float.isFinite(descriptor.secondAngle));
        assertTrue(Float.isFinite(descriptor.thirdAngle));
        double z = Math.toRadians(descriptor.firstAngle);
        double y = Math.toRadians(descriptor.secondAngle);
        double x = Math.toRadians(descriptor.thirdAngle);
        double cz = Math.cos(z), sz = Math.sin(z), cy = Math.cos(y), sy = Math.sin(y);
        double cx = Math.cos(x), sx = Math.sin(x);
        return new double[][] {
                {cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
                {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
                {-sy, cy * sx, cy * cx}
        };
    }

    private static double[] cardinalAxis(String name) {
        switch (name) {
            case "RIGHT": return new double[] {1, 0, 0};
            case "LEFT": return new double[] {0, 1, 0};
            case "FORWARD": return new double[] {0, 1, 0};
            case "BACKWARD": return new double[] {0, -1, 0};
            case "UP": return new double[] {0, 0, 1};
            case "DOWN": return new double[] {0, 0, -1};
            default: throw new AssertionError("Unexpected cardinal mounting axis: " + name);
        }
    }

    private static double[] rotate(double[][] rotation, double x, double y, double z) {
        return new double[] {
                rotation[0][0] * x + rotation[0][1] * y + rotation[0][2] * z,
                rotation[1][0] * x + rotation[1][1] * y + rotation[1][2] * z,
                rotation[2][0] * x + rotation[2][1] * y + rotation[2][2] * z
        };
    }
}
