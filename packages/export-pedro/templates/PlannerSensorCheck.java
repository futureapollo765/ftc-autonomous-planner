package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.CancellationException;

/**
 * Passive prerequisite for tuning. Hand-move the chassis/pods while every owned
 * drive motor is repeatedly commanded zero; no mode, direction or encoder reset.
 * Deliberately usable before IMU_ORIENTATION_CONFIRMED, with finite mount validation.
 */
@TeleOp(name = "FTC Planner Sensor Check", group = "Planner")
public final class PlannerSensorCheck extends OpMode {
    private static final String TAG = "PlannerSensorCheck";
    private final Map<String, DcMotor> drive = new LinkedHashMap<>();
    private DcMotorEx[] encoders;
    private String[] encoderNames, encoderSources;
    private int[] polarities, baseline, sdkCounts, directionSigns;
    private double[] scales;
    private boolean tracking, confirmedAtInit;
    private PlannedPedroConfig.ImuMount mount;
    private IMU imu;
    private String imuName = "", phase = "INIT", fault = "";
    private double yaw, pitch, roll;
    private long lastTelemetry;

    @Override public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        perform(this::initializeSensors);
        publish(true);
    }

    private void initializeSensors() {
        // Do not call the powered follower's validate(): this check establishes
        // the confirmation that full-power tuning and autonomous require.
        String[] driveNames = names("MOTOR_NAMES", PlannedPedroConfig.MOTOR_NAMES, 4);
        RuntimeException mappingFailure = null;
        for (String name : driveNames) {
            try {
                DcMotor motor = required(DcMotor.class, name);
                if (drive.containsValue(motor)) throw new IllegalArgumentException("Drive alias: '" + name + "'");
                drive.put(name, motor); // Track before the first zero write can fail.
                motor.setPower(0);
            } catch (RuntimeException error) {
                mappingFailure = collect(mappingFailure, error);
            }
        }
        if (mappingFailure != null) throw mappingFailure;

        tracking = PlannedPedroConfig.USE_TRACKING_WHEELS;
        confirmedAtInit = PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED;
        mount = PlannedPedroConfig.captureImuMount();
        encoderNames = names(tracking ? "POD_NAMES" : "MOTOR_NAMES",
                tracking ? PlannedPedroConfig.POD_NAMES : PlannedPedroConfig.MOTOR_NAMES,
                tracking ? -1 : 4);
        encoderSources = tracking ? names("POD_SOURCE_NAMES", PlannedPedroConfig.POD_SOURCE_NAMES, encoderNames.length) : encoderNames;
        int[] configuredPolarities = tracking ? PlannedPedroConfig.POD_DIRECTIONS
                : PlannedPedroConfig.ENCODER_DIRECTIONS;
        if (configuredPolarities == null) throw new IllegalArgumentException("Active encoder direction array is required");
        polarities = configuredPolarities.clone();
        double driveScale = PlannedPedroConfig.IN_PER_TICK;
        double[] podScales = tracking ? PlannedPedroConfig.POD_IN_PER_TICK : null;
        if (tracking && podScales == null) throw new IllegalArgumentException("POD_IN_PER_TICK is required");
        scales = tracking ? podScales.clone()
                : new double[] {driveScale, driveScale, driveScale, driveScale};
        if (polarities.length != encoderNames.length || scales.length != encoderNames.length) {
            throw new IllegalArgumentException("Encoder names, signs and scales must have matching lengths");
        }
        encoders = new DcMotorEx[encoderNames.length];
        baseline = new int[encoderNames.length];
        sdkCounts = new int[encoderNames.length];
        directionSigns = new int[encoderNames.length];
        for (int i = 0; i < encoders.length; i++) {
            if (polarities[i] != -1 && polarities[i] != 1) {
                throw new IllegalArgumentException("Encoder '" + encoderNames[i] + "' polarity must be +/-1");
            }
            if (!Double.isFinite(scales[i]) || scales[i] <= 0) {
                throw new IllegalArgumentException("Encoder '" + encoderNames[i] + "' scale must be finite and positive");
            }
            encoders[i] = required(DcMotorEx.class, encoderSources[i]);
            for (int j = 0; j < i; j++) {
                if (encoders[i] == encoders[j]) throw new IllegalArgumentException(
                        "Encoder alias: '" + encoderNames[i] + "' and '" + encoderNames[j] + "'");
            }
        }
        imuName = PlannedPedroConfig.IMU_NAME;
        if (imuName == null || imuName.trim().isEmpty()) throw new IllegalArgumentException("IMU_NAME is required");
        imu = required(IMU.class, imuName);
        try {
            if (!imu.initialize(new IMU.Parameters(mount.createOrientation()))) {
                throw new IllegalStateException("Initialization returned false");
            }
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            throw new IllegalStateException("IMU '" + imuName + "' initialization failed: " + error.getMessage(), error);
        }
        readSensors();
        System.arraycopy(sdkCounts, 0, baseline, 0, sdkCounts.length);
        phase = "PASSIVE INIT: hand-move robot/pods";
    }

    @Override public void init_loop() { sample(); }

    @Override public void start() {
        if (fault.isEmpty()) phase = "PASSIVE STARTED: no powered motion";
        sample();
    }

    @Override public void loop() { sample(); }

    @Override public void stop() {
        phase = "STOPPED";
        perform(() -> { });
        publish(true);
    }

    private void sample() {
        perform(() -> {
            if (fault.isEmpty()) readSensors();
        });
        publish(false);
    }

    private void readSensors() {
        for (int i = 0; i < encoders.length; i++) {
            try {
                sdkCounts[i] = encoders[i].getCurrentPosition();
                DcMotorSimple.Direction direction = encoders[i].getDirection();
                if (direction == null) throw new IllegalStateException("Missing operational direction");
                directionSigns[i] = direction == DcMotorSimple.Direction.FORWARD ? 1 : -1;
            } catch (RuntimeException error) {
                if (isStopSignal(error)) throw error;
                throw new IllegalStateException("Encoder '" + encoderNames[i] + "' read failed", error);
            }
        }
        try {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            if (angles == null) throw new IllegalStateException("No orientation reading");
            yaw = angles.getYaw(AngleUnit.DEGREES);
            pitch = angles.getPitch(AngleUnit.DEGREES);
            roll = angles.getRoll(AngleUnit.DEGREES);
            if (!Double.isFinite(yaw) || !Double.isFinite(pitch) || !Double.isFinite(roll)) {
                throw new IllegalStateException("Nonfinite yaw/pitch/roll");
            }
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            throw new IllegalStateException("IMU '" + imuName + "' read failed: " + error.getMessage(), error);
        }
    }

    /** All callbacks attempt every owned motor stop before telemetry or reporting. */
    private void perform(Runnable action) {
        RuntimeException failure = null;
        try {
            action.run();
        } catch (RuntimeException error) {
            failure = error;
        } finally {
            try { zeroDrive(); }
            catch (RuntimeException cleanup) { failure = collect(failure, cleanup); }
        }
        if (failure != null) {
            if (isStopSignal(failure)) throw failure;
            if (fault.isEmpty()) fault = failure.getClass().getSimpleName() + ": " + failure.getMessage();
            phase = "FAULT: STOP, correct named hardware/configuration, INIT";
            RobotLog.ee(TAG, failure, fault);
        }
    }

    private void zeroDrive() {
        RuntimeException failure = null;
        for (DcMotor motor : drive.values()) {
            try { motor.setPower(0); }
            catch (RuntimeException error) { failure = collect(failure, error); }
        }
        if (failure != null) throw failure;
    }

    private <T> T required(Class<T> type, String name) {
        return PlannerHardwareLookup.required(hardwareMap, type, name,
                tracking && DcMotorEx.class.equals(type));
    }

    private static String[] names(String label, String[] requested, int count) {
        if (requested == null || (count >= 0 ? requested.length != count : requested.length < 2)) {
            throw new IllegalArgumentException(label + " needs " + (count >= 0 ? count : "at least two") + " names");
        }
        String[] result = requested.clone();
        java.util.Set<String> unique = new java.util.HashSet<>();
        for (String name : result) {
            if (name == null || name.trim().isEmpty() || !unique.add(name)) {
                throw new IllegalArgumentException(label + " needs distinct nonempty names");
            }
        }
        return result;
    }

    private static RuntimeException collect(RuntimeException failure, RuntimeException error) {
        if (failure == null) return error;
        if (isStopSignal(error) && !isStopSignal(failure)) {
            if (error != failure) error.addSuppressed(failure);
            return error;
        }
        if (error != failure) failure.addSuppressed(error);
        return failure;
    }

    private static boolean isStopSignal(Throwable error) {
        return error instanceof OpModeManagerImpl.ForceStopException || error instanceof CancellationException;
    }

    private void publish(boolean force) {
        long now = System.nanoTime();
        if (!force && now - lastTelemetry < 100_000_000L) return;
        lastTelemetry = now;
        telemetry.addData("Phase", phase);
        telemetry.addData("Fault", fault);
        telemetry.addData("Owned drive outputs", "ZERO on INIT/INIT_LOOP/START/LOOP/STOP");
        telemetry.addData("Localization snapshot", tracking ? "Tracking pods" : "Drive encoders");
        if (tracking && encoderNames != null) {
            telemetry.addData("Tracking pods", java.util.Arrays.toString(encoderNames));
            telemetry.addData("Tracking encoder channels", java.util.Arrays.toString(encoderSources));
        }
        telemetry.addData("Mount snapshot", mount == null ? "Not captured" : mount.description());
        telemetry.addData("Confirmed at INIT / flag now", "%s / %s",
                confirmedAtInit, PlannedPedroConfig.IMU_ORIENTATION_CONFIRMED);
        telemetry.addData("IMU yaw / pitch / roll deg", "%.2f / %.2f / %.2f", yaw, pitch, roll);
        telemetry.addData("IMU check", "Level chassis: pitch/roll near 0; hand-turn CCW: yaw increases (wraps +/-180)");
        if (sdkCounts != null && fault.isEmpty()) {
            for (int i = 0; i < sdkCounts.length; i++) {
                long rawForward = (long) sdkCounts[i] * directionSigns[i];
                long signed = rawForward * polarities[i];
                int sdkDelta = sdkCounts[i] - baseline[i];
                double relativeInches = sdkDelta * (double) directionSigns[i] * polarities[i] * scales[i];
                telemetry.addData(encoderNames[i] + " SDK / raw FORWARD / signed counts",
                        "%d / %d / %d", sdkCounts[i], rawForward, signed);
                telemetry.addData(encoderNames[i] + " signed inches since INIT", "%.3f", relativeInches);
            }
        }
        if (tracking) telemetry.addData("Pod check", "Hand-move along each configured rolling direction; signed inches should increase");
        telemetry.addData("Controls", "No gamepad actions or mechanism outputs; STOP before changing wiring");
        telemetry.update();
    }
}
