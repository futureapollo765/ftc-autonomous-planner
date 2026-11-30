package org.firstinspires.ftc.teamcode.ftcplan;

import android.content.Context;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl.ForceStopException;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.file.Files;
import java.util.Map;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

/** Real exported constructor, calibration file, Mecanum and follower with simulated SDK devices. */
public class SavedProfileRuntimeTest {
    @Rule public TemporaryFolder temporary = new TemporaryFolder();
    private final boolean savedUse = PlannedPedroConfig.USE_SAVED_CALIBRATION;
    private final boolean savedRequire = PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION;
    private HardwareMap hardware;
    private File profile;

    @Before public void setUpConfiguration() {
        Context context = mock(Context.class);
        when(context.getFilesDir()).thenReturn(temporary.getRoot());
        hardware = mock(HardwareMap.class, withSettings().useConstructor(context, null));
        for (String[] names : new String[][] {PlannedPedroConfig.MOTOR_NAMES, PlannedPedroConfig.POD_NAMES}) {
            for (String name : names) {
                DcMotorEx motor = mock(DcMotorEx.class);
                when(motor.getDirection()).thenReturn(DcMotorSimple.Direction.FORWARD);
                when(hardware.get(DcMotorEx.class, name)).thenReturn(motor);
            }
        }
        IMU imu = mock(IMU.class);
        when(imu.initialize(any(IMU.Parameters.class))).thenReturn(true);
        when(imu.getRobotYawPitchRollAngles()).thenReturn(new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0));
        when(hardware.get(IMU.class, PlannedPedroConfig.IMU_NAME)).thenReturn(imu);
        PlannedPedroConfig.USE_SAVED_CALIBRATION = true;
        PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION = false;
        profile = PlannerPedroRobot.calibrationFile(hardware);
        assertEquals(new File(temporary.getRoot(), "ftcplan-tuning/foresight-v1.properties"), profile);
    }

    @After public void restoreConfiguration() {
        PlannedPedroConfig.USE_SAVED_CALIBRATION = savedUse;
        PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION = savedRequire;
    }

    @Test public void matchingProfilePrecedesGuardDecelerationAndSettlingWithoutOverwritingRawFit() throws Exception {
        Map<String, Double> values = ForesightCalibrationTest.measured();
        values.put(ForesightCalibration.HEADING_P, 450.0);
        values.put(ForesightCalibration.FORWARD_DECELERATION, 8.0);
        values.put(ForesightCalibration.STRAFE_DECELERATION, 3.0);
        values.put(ForesightCalibration.HEADING_QUADRATIC_BRAKE, -.02);
        String fingerprint = PlannerPedroRobot.hardwareFingerprint();
        ForesightCalibration.fromResults(fingerprint, values).save(profile);
        byte[] original = Files.readAllBytes(profile.toPath());
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardware, Pose.zero())) {
            ForesightConfig config = ((Foresight) robot.follower.algorithm()).config;
            assertEquals(450, robot.headingControl().requestedP(), 0);
            assertEquals(1.5, robot.headingControl().effectiveP(), 0);
            assertSame(robot.headingControl(), config.headingFeedback.get());
            assertEquals(3, config.maxDecelerationConstraint.get(), 0);
            assertEquals(PlannedPedroConfig.MAX_PROFILE_ACCEL, config.maxAccelerationConstraint.get(), 0);
            assertEquals(.12, robot.headingLinearBrake(), 0);
            assertEquals(-.02, robot.headingQuadraticBrake(), 0);
            assertTrue(robot.calibrationStatus().contains("MEASURED"));
            assertFalse(robot.usesStartupPowerRamp());
        }
        assertArrayEquals(original, Files.readAllBytes(profile.toPath()));
        assertEquals(1000.0, PlannedPedroConfig.HEADING_P, 0);
    }

    @Test public void optionalMissingUsesSourceAndRequiredMissingBlocks() {
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardware, Pose.zero())) {
            assertEquals(PlannedPedroConfig.HEADING_P, robot.headingControl().requestedP(), 0);
            assertTrue(robot.calibrationStatus().contains("Source/Dashboard"));
        }
        PlannedPedroConfig.REQUIRE_SAVED_CALIBRATION = true;
        assertThrows(IllegalStateException.class, () -> new PlannerPedroRobot(hardware, Pose.zero()));
        PlannedPedroConfig.USE_SAVED_CALIBRATION = false;
        assertThrows(RuntimeException.class, () -> new PlannerPedroRobot(hardware, Pose.zero()));
        assertFalse(profile.exists());
    }

    @Test public void optionalButMismatchedOrCorruptFileBlocksUntilLoadingIsExplicitlyDisabled() throws Exception {
        ForesightCalibration.fromResults("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
                ForesightCalibrationTest.measured()).save(profile);
        assertThrows(IllegalStateException.class, () -> new PlannerPedroRobot(hardware, Pose.zero()));
        Files.write(profile.toPath(), new byte[] {1});
        assertThrows(IllegalStateException.class, () -> new PlannerPedroRobot(hardware, Pose.zero()));
        PlannedPedroConfig.USE_SAVED_CALIBRATION = false;
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardware, Pose.zero())) {
            assertEquals(PlannedPedroConfig.HEADING_P, robot.headingControl().requestedP(), 0);
        }
        assertArrayEquals(new byte[] {1}, Files.readAllBytes(profile.toPath()));
    }

    @Test public void defaultDriveActsImmediatelyAndHonorsLiveCapAndStop() {
        double originalCap = PlannedPedroConfig.MAX_DRIVE_POWER;
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardware, Pose.zero())) {
            Drivetrain drive = robot.follower.drivetrain;
            DrivePowers forward = new DrivePowers(1, 0, 0);
            drive.drive(forward, false);
            assertFalse(robot.usesStartupPowerRamp());
            assertEquals(1, robot.appliedDrivePowers().forward(), 0);
            PlannedPedroConfig.MAX_DRIVE_POWER = .02;
            drive.drive(forward, false);
            assertEquals(.02, robot.appliedDrivePowers().forward(), 0);
            drive.drive(DrivePowers.zero(), false);
            assertEquals(0, robot.appliedDrivePowers().forward(), 0);
        } finally {
            PlannedPedroConfig.MAX_DRIVE_POWER = originalCap;
        }
    }

    @Test public void optionalBenchRampCannotCarryHoldingPowerIntoNextPath() throws InterruptedException {
        boolean wasEnabled = PlannedPedroConfig.USE_STARTUP_POWER_RAMP;
        PlannedPedroConfig.USE_STARTUP_POWER_RAMP = true;
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardware, Pose.zero())) {
            DrivePowers forward = new DrivePowers(1, 0, 0);
            Drivetrain drive = robot.follower.drivetrain;
            assertTrue(robot.usesStartupPowerRamp());
            drive.drive(forward, false);
            assertEquals(0, robot.appliedDrivePowers().forward(), 0);
            Thread.sleep(75);
            drive.drive(forward, false);
            assertEquals(.05 * PlannedPedroConfig.DRIVE_STARTUP_POWER_PER_SECOND,
                    robot.appliedDrivePowers().forward(), 1e-9);
            robot.beginPath();
            drive.drive(forward, false);
            assertEquals(0, robot.appliedDrivePowers().forward(), 0);
        } finally {
            PlannedPedroConfig.USE_STARTUP_POWER_RAMP = wasEnabled;
        }
    }

    @Test public void partialDriveAcquisitionZerosEveryOwnedMotorWhenCleanupForceStops() {
        String[] names = PlannedPedroConfig.MOTOR_NAMES;
        DcMotorEx first = hardware.get(DcMotorEx.class, names[0]);
        DcMotorEx second = hardware.get(DcMotorEx.class, names[1]);
        IllegalStateException disconnected = new IllegalStateException("Mode write disconnected");
        ForceStopException sdkStop = new ForceStopException();
        doThrow(disconnected).when(second).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        doThrow(sdkStop).when(first).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ForceStopException actual = assertThrows(ForceStopException.class,
                () -> new PlannerPedroRobot(hardware, Pose.zero()));
        assertSame(sdkStop, actual);
        assertSame(disconnected, actual.getSuppressed()[0]);
        verify(first, times(2)).setPower(0);
        verify(second, times(2)).setPower(0);
        verify(second).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        verify(hardware.get(DcMotorEx.class, names[2]), never()).setPower(anyDouble());
        verify(hardware.get(DcMotorEx.class, names[3]), never()).setPower(anyDouble());
    }

    @Test public void identificationDriveAppliesItsFirstFullPowerRequestAndStopsAllMotors() {
        Drivetrain drive = PlannerPedroRobot.createTuningDrivetrain(hardware);
        drive.drive(new DrivePowers(1, 0, 0), false);
        for (String name : PlannedPedroConfig.MOTOR_NAMES) {
            verify(hardware.get(DcMotorEx.class, name)).setPower(1.0);
        }
        PlannerPedroRobot.stopTuningDrivetrain(drive);
        for (String name : PlannedPedroConfig.MOTOR_NAMES) {
            verify(hardware.get(DcMotorEx.class, name), atLeastOnce()).setPower(0.0);
        }
    }
}
