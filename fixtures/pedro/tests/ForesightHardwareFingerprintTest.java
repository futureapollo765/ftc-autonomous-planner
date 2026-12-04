package org.firstinspires.ftc.teamcode.ftcplan;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;

import static org.junit.Assert.*;

/** A saved measured profile is bound to active hardware, not controller gains or run settings. */
public class ForesightHardwareFingerprintTest {
    private final Map<Field, Object> saved = new LinkedHashMap<>();

    @Before public void saveConfiguration() throws Exception {
        for (Field field : PlannedPedroConfig.class.getFields()) {
            if (!Modifier.isStatic(field.getModifiers()) || Modifier.isFinal(field.getModifiers())) continue;
            Object value = field.get(null);
            if (value instanceof String[]) value = ((String[]) value).clone();
            if (value instanceof int[]) value = ((int[]) value).clone();
            if (value instanceof double[]) value = ((double[]) value).clone();
            saved.put(field, value);
        }
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = true;
        PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION = true;
        PlannedPedroConfig.USE_TRACKING_WHEELS = true;
    }

    @After public void restoreConfiguration() throws Exception {
        for (Map.Entry<Field, Object> entry : saved.entrySet()) entry.getKey().set(null, entry.getValue());
    }

    @Test public void fingerprintIsRepeatableFullSha256WithoutMutableCache() {
        String original = fingerprint();
        assertTrue(original.matches("[0-9a-f]{64}"));
        assertEquals(original, fingerprint());
        double originalOffset = PlannedPedroConfig.POD_OFFSETS[0];
        PlannedPedroConfig.POD_OFFSETS[0] += .5;
        assertNotEquals(original, fingerprint());
        PlannedPedroConfig.POD_OFFSETS[0] = originalOffset;
        assertEquals(original, fingerprint());
    }

    @Test public void actuatorNamesDirectionsAndImuIdentityAlwaysInvalidateProfile() {
        changes(() -> PlannedPedroConfig.MOTOR_NAMES[0] = "fixture-drive-renamed");
        changes(() -> PlannedPedroConfig.MOTOR_DIRECTIONS[0] *= -1);
        changes(() -> PlannedPedroConfig.IMU_NAME = "different-imu");
    }

    @Test public void eachActivePodPropertyInvalidatesProfileIncludingInPlaceArrayEdits() {
        String original = fingerprint();
        PlannedPedroConfig.POD_NAMES[0] = "fixture-pod-renamed";
        assertEquals(original, fingerprint());
        changes(() -> PlannedPedroConfig.POD_SOURCE_NAMES[0] = "fixture-source-renamed");
        changes(() -> PlannedPedroConfig.POD_DIRECTIONS[1] *= -1);
        changes(() -> PlannedPedroConfig.POD_IN_PER_TICK[0] *= 1.01);
        changes(() -> {
            PlannedPedroConfig.POD_COS[0] = Math.cos(.01);
            PlannedPedroConfig.POD_SIN[0] = Math.sin(.01);
        });
        changes(() -> PlannedPedroConfig.POD_OFFSETS[1] += .25);
        changes(() -> PlannedPedroConfig.USE_TRACKING_WHEELS = false);
    }

    @Test public void unusedDriveEncoderCalibrationDoesNotInvalidateActivePodProfile() {
        String before = fingerprint();
        PlannedPedroConfig.ENCODER_DIRECTIONS[0] *= -1;
        PlannedPedroConfig.IN_PER_TICK *= 2;
        PlannedPedroConfig.LATERAL_MULTIPLIER *= 2;
        assertEquals(before, fingerprint());
    }

    @Test public void fallbackFingerprintUsesDriveEncoderModelAndIgnoresUnusedPods() {
        PlannedPedroConfig.USE_TRACKING_WHEELS = false;
        changes(() -> PlannedPedroConfig.ENCODER_DIRECTIONS[0] *= -1);
        changes(() -> PlannedPedroConfig.IN_PER_TICK *= 1.01);
        changes(() -> PlannedPedroConfig.LATERAL_MULTIPLIER *= 1.02);
        String before = fingerprint();
        PlannedPedroConfig.POD_NAMES = new String[] {"unused-a", "unused-b"};
        PlannedPedroConfig.POD_DIRECTIONS = new int[] {-1, -1};
        PlannedPedroConfig.POD_IN_PER_TICK = new double[] {.5, .5};
        PlannedPedroConfig.POD_COS = new double[] {0, 1};
        PlannedPedroConfig.POD_SIN = new double[] {1, 0};
        PlannedPedroConfig.POD_OFFSETS = new double[] {9, 12};
        assertEquals(before, fingerprint());
    }

    @Test public void activeArbitraryMountChangesInvalidateButUnusedCardinalFieldsDoNot() {
        changes(() -> PlannedPedroConfig.IMU_ROTATION_Z_DEGREES += 1);
        changes(() -> PlannedPedroConfig.IMU_ROTATION_Y_DEGREES += 1);
        changes(() -> PlannedPedroConfig.IMU_ROTATION_X_DEGREES += 1);
        String before = fingerprint();
        PlannedPedroConfig.LOGO_FACING = "DOWN";
        PlannedPedroConfig.USB_FACING = "FORWARD";
        assertEquals(before, fingerprint());
        changes(() -> PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION = false);
    }

    @Test public void cardinalMountFingerprintIgnoresUnusedArbitraryAngles() {
        PlannedPedroConfig.IMU_USE_ARBITRARY_ORIENTATION = false;
        String before = fingerprint();
        PlannedPedroConfig.IMU_ROTATION_Z_DEGREES = 90;
        PlannedPedroConfig.IMU_ROTATION_Y_DEGREES = 30;
        PlannedPedroConfig.IMU_ROTATION_X_DEGREES = -45;
        assertEquals(before, fingerprint());
        changes(() -> PlannedPedroConfig.USB_FACING = "BACKWARD");
    }

    @Test public void gainPowerTimeoutAndProfileSelectionChangesDoNotInvalidateHardware() {
        String before = fingerprint();
        PlannedPedroConfig.HEADING_P *= 2;
        PlannedPedroConfig.FORWARD_P *= 2;
        PlannedPedroConfig.STRAFE_P *= 2;
        PlannedPedroConfig.MAX_FORWARD_VELOCITY *= 1.1;
        PlannedPedroConfig.FORWARD_DECELERATION *= 1.1;
        PlannedPedroConfig.BRAKE_FEEDFORWARD *= 1.1;
        PlannedPedroConfig.HEADING_QUADRATIC_BRAKE *= 1.1;
        PlannedPedroConfig.PATH_TIMEOUT_SECONDS *= 2;
        PlannedPedroConfig.MAX_DRIVE_POWER = 0;
        PlannedPedroConfig.USE_SAVED_CALIBRATION = !PlannedPedroConfig.USE_SAVED_CALIBRATION;
        PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION = !PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION;
        assertEquals(before, fingerprint());
    }

    @Test public void confirmationIsNotHardwareButInvalidActiveAnglesStillFail() {
        String before = fingerprint();
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = false;
        assertEquals(before, fingerprint());
        assertThrows(IllegalArgumentException.class, PlannedPedroConfig::validate);
        PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED = true;
        PlannedPedroConfig.IMU_ROTATION_X_DEGREES = Double.NaN;
        assertThrows(IllegalArgumentException.class, ForesightHardwareFingerprint::current);
    }

    private static String fingerprint() { return ForesightHardwareFingerprint.current(); }

    private static void changes(Runnable mutation) {
        String before = fingerprint();
        mutation.run();
        assertNotEquals(before, fingerprint());
    }
}
