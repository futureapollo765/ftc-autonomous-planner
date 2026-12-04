package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.concurrent.CancellationException;
import java.util.function.LongSupplier;

import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/**
 * Pedro body +X forward/+Y left, inches/radians, heading CCW.
 * This differs from the native TeleOp's X right/Y forward naming; the field route
 * coordinates need no rotation. Encoders are read without resetting or powering them.
 */
final class PlannerPedroLocalizer implements Localizer {
    interface EncoderSource {
        int position();
        DcMotorSimple.Direction direction();
    }

    interface YawSource {
        double radians();
        /** SDK System.nanoTime() timestamp for the preceding radians() call; zero if unavailable. */
        default long acquisitionNanos() { return 0; }
    }

    /** Immutable active sensor schema/calibration, captured once at INIT. */
    static final class Calibration {
        final boolean trackingWheels;
        private final int[] directions;
        private final double[] scales;
        private final double lateralMultiplier;
        private final TrackingWheelMath trackingMath;

        Calibration(boolean trackingWheels, int[] directions, double[] scales,
                    double lateralMultiplier, double[] cosine, double[] sine, double[] offsets) {
            if (directions == null || scales == null || directions.length != scales.length
                    || (trackingWheels ? directions.length < 2 : directions.length != 4)) {
                throw new IllegalArgumentException("Encoder schema needs matching directions/scales and "
                        + (trackingWheels ? "at least two tracking wheels" : "four drive motors"));
            }
            positive("LATERAL_MULTIPLIER", lateralMultiplier);
            this.trackingWheels = trackingWheels;
            this.directions = directions.clone();
            this.scales = scales.clone();
            this.lateralMultiplier = lateralMultiplier;
            for (int i = 0; i < directions.length; i++) {
                if (this.directions[i] != -1 && this.directions[i] != 1) {
                    throw new IllegalArgumentException("Encoder polarity must be +/-1 at index " + i);
                }
                positive("Encoder inches/tick at index " + i, this.scales[i]);
            }
            if (trackingWheels && (cosine == null || sine == null || offsets == null
                    || cosine.length != directions.length || sine.length != directions.length
                    || offsets.length != directions.length)) {
                throw new IllegalArgumentException("Tracking geometry must match the active encoders");
            }
            trackingMath = trackingWheels ? new TrackingWheelMath(cosine, sine, offsets) : null;
        }

        int size() { return directions.length; }

        double distance(int index, int sdkDelta, DcMotorSimple.Direction motorDirection) {
            if (motorDirection == null) throw new IllegalStateException("Encoder motor direction is unavailable");
            int motorSign = motorDirection == DcMotorSimple.Direction.FORWARD ? 1 : -1;
            // getCurrentPosition() already contains operational motor direction. Undo it,
            // then apply independently calibrated raw encoder polarity exactly once.
            return sdkDelta * (double) motorSign * directions[index] * scales[index];
        }

        double[] translation(double[] distances, double rotation) {
            if (trackingWheels) return trackingMath.solve(distances, rotation);
            // Wheel order FL, FR, BL, BR. Right strafe has negative Pedro body Y.
            return new double[] {
                    (distances[0] + distances[1] + distances[2] + distances[3]) * 0.25,
                    (-distances[0] + distances[1] + distances[2] - distances[3])
                            / (4.0 * lateralMultiplier)
            };
        }
    }

    private static final class Sensors {
        final EncoderSource[] encoders;
        final YawSource yaw;
        final Calibration calibration;

        Sensors(EncoderSource[] encoders, YawSource yaw, Calibration calibration) {
            this.encoders = encoders;
            this.yaw = yaw;
            this.calibration = calibration;
        }
    }

    private final EncoderSource[] encoders;
    private final YawSource yawSource;
    private final LongSupplier clock;
    private final Calibration calibration;
    private final int[] lastCounts, currentCounts;
    // Stop the autonomous OpMode through its normal failure cleanup on sustained timestamped sensor loss.
    private static final long MAX_STALE_IMU_NANOS = 250_000_000L;
    private long encoderReadTime, readEndTime, sensorReadTime, imuStamp, lastYawStamp, lastKnownYawStamp;
    private boolean advancedYawStamp;
    private long sequence;
    private Pose pose;
    private MotionState state = MotionState.zero();
    private double lastYaw;
    private double totalHeading;
    private long lastTime;

    PlannerPedroLocalizer(HardwareMap map, Pose initialPose) {
        this(captureSensors(map), initialPose);
    }

    private PlannerPedroLocalizer(Sensors sensors, Pose initialPose) {
        this(sensors.encoders, sensors.yaw, System::nanoTime, sensors.calibration, initialPose);
    }

    /** Deterministic sensor/clock seam: never configures a hub or writes a motor command. */
    PlannerPedroLocalizer(EncoderSource[] encoders, YawSource yawSource, LongSupplier clock,
                          Calibration calibration, Pose initialPose) {
        if (encoders == null || yawSource == null || clock == null || calibration == null
                || encoders.length != calibration.size()) {
            throw new IllegalArgumentException("Localizer sensors must match their calibration");
        }
        this.encoders = encoders.clone();
        for (int i = 0; i < this.encoders.length; i++) {
            if (this.encoders[i] == null) throw new IllegalArgumentException("Missing encoder at index " + i);
            for (int j = 0; j < i; j++) {
                if (this.encoders[i] == this.encoders[j]) {
                    throw new IllegalArgumentException("Duplicate encoder at index " + i);
                }
            }
        }
        this.yawSource = yawSource;
        this.clock = clock;
        this.calibration = calibration;
        lastCounts = new int[encoders.length];
        currentCounts = new int[encoders.length];
        setPose(initialPose);
    }

    private static Sensors captureSensors(HardwareMap map) {
        // Includes the explicit IMU mounting confirmation. No guessed heading fallback.
        PlannedPedroConfig.validate();
        boolean tracking = USE_TRACKING_WHEELS;
        String[] names = (tracking ? POD_SOURCE_NAMES : MOTOR_NAMES).clone();
        int[] directions = (tracking ? POD_DIRECTIONS : ENCODER_DIRECTIONS).clone();
        double inchesPerTick = IN_PER_TICK;
        double[] scales = tracking ? POD_IN_PER_TICK.clone()
                : new double[] {inchesPerTick, inchesPerTick, inchesPerTick, inchesPerTick};
        Calibration calibration = new Calibration(tracking, directions, scales,
                tracking ? 1.0 : LATERAL_MULTIPLIER, tracking ? POD_COS.clone() : null,
                tracking ? POD_SIN.clone() : null, tracking ? POD_OFFSETS.clone() : null);
        if (names.length != calibration.size()) throw new IllegalArgumentException("Encoder name count does not match calibration");
        String imuName = IMU_NAME;
        PlannedPedroConfig.ImuMount imuMount = PlannedPedroConfig.captureImuMount();
        EncoderSource[] sources = new EncoderSource[names.length];
        DcMotorEx[] motors = new DcMotorEx[names.length];
        for (int i = 0; i < names.length; i++) {
            final String name = names[i];
            final DcMotorEx motor = PlannerHardwareLookup.required(map, DcMotorEx.class, name, tracking);
            for (int j = 0; j < i; j++) {
                if (motor == motors[j]) throw new IllegalArgumentException("Duplicate encoder device/alias: '" + name + "'");
            }
            motors[i] = motor;
            sources[i] = new EncoderSource() {
                @Override public int position() {
                    try { return motor.getCurrentPosition(); }
                    catch (RuntimeException error) { throw sensorError("Encoder '" + name + "' position", error); }
                }
                @Override public DcMotorSimple.Direction direction() {
                    try { return motor.getDirection(); }
                    catch (RuntimeException error) { throw sensorError("Encoder '" + name + "' direction", error); }
                }
            };
        }
        final IMU imu = PlannerHardwareLookup.required(map, IMU.class, imuName, false);
        try {
            RevHubOrientationOnRobot mounting = imuMount.createOrientation();
            if (!imu.initialize(new IMU.Parameters(mounting))) {
                throw new IllegalStateException("IMU initialization returned false");
            }
        } catch (RuntimeException error) {
            throw sensorError("IMU '" + imuName + "' initialization", error);
        }
        return new Sensors(sources, new YawSource() {
            private long acquisition;
            @Override public double radians() {
                try {
                    YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
                    if (angles == null) throw new IllegalStateException("No orientation reading");
                    acquisition = angles.getAcquisitionTime();
                    return angles.getYaw(AngleUnit.RADIANS);
                } catch (RuntimeException error) {
                    throw sensorError("IMU '" + imuName + "' yaw", error);
                }
            }
            @Override public long acquisitionNanos() { return acquisition; }
        }, calibration);
    }

    private static RuntimeException sensorError(String label, RuntimeException error) {
        if (isStopSignal(error)) return error;
        return new IllegalStateException(label + " failed: " + error.getMessage(), error);
    }

    private static boolean isStopSignal(RuntimeException error) {
        return error instanceof OpModeManagerImpl.ForceStopException || error instanceof CancellationException;
    }

    private double readObservation() {
        long start = clock.getAsLong();
        for (int i = 0; i < encoders.length; i++) currentCounts[i] = encoders[i].position();
        // The SDK supplies no acquisition stamp on getCurrentPosition(). Use the same encoder-read
        // completion convention at INIT, START and every update, independent of later IMU read latency.
        encoderReadTime = clock.getAsLong();
        double heading = yawSource.radians();
        imuStamp = yawSource.acquisitionNanos();
        readEndTime = clock.getAsLong();
        sensorReadTime = readEndTime - start;
        advancedYawStamp = false;
        if (!Double.isFinite(heading)) throw new IllegalStateException("Invalid/nonfinite IMU yaw");
        return heading;
    }

    private boolean usableStamp() {
        long age = imuAgeNanos();
        // Some drivers never provide a timestamp. Once a driver has supplied one, a zero can
        // also identify the SDK's identity-orientation fallback after an IMU retrieval failure.
        return imuStamp == 0 ? lastKnownYawStamp == 0 : age >= 0 && age <= MAX_STALE_IMU_NANOS;
    }

    /** Capture the START observation without an encoder reset, power write, or pose jump. */
    void captureBaseline() {
        double heading = readObservation();
        if (!usableStamp() || (imuStamp != 0 && lastKnownYawStamp != 0 && imuStamp < lastKnownYawStamp)) {
            throw new IllegalStateException("No current IMU reading for the encoder baseline");
        }
        System.arraycopy(currentCounts, 0, lastCounts, 0, currentCounts.length);
        lastYaw = heading;
        lastKnownYawStamp = lastYawStamp = imuStamp;
        lastTime = encoderReadTime;
        state = MotionState.ofTwist(pose, Twist.zero());
    }

    /** One increment per accepted velocity measurement. Baselines and held observations do not count. */
    long observationSequence() { return sequence; }
    long observationNanos() { return lastTime; }
    long sensorReadNanos() { return sensorReadTime; }
    long imuAcquisitionNanos() { return imuStamp; }
    boolean imuTimestampAdvanced() { return advancedYawStamp; }
    /** SDK stamp age at poll completion; -1 if unknown or inconsistent with the SDK's host clock. */
    long imuAgeNanos() { return imuStamp == 0 || imuStamp > readEndTime ? -1 : readEndTime - imuStamp; }

    double totalHeading() { return totalHeading; }
    Pose poseEstimate() { return pose; }

    @Override public void setPose(Pose nextPose) {
        requirePose(nextPose);
        pose = nextPose;
        totalHeading = nextPose.heading();
        captureBaseline();
    }

    @Override public MotionState state() { return state; }
    @Override public void reset() { setPose(Pose.zero()); }

    @Override public void update() {
        double heading = readObservation();
        if (!usableStamp() || (imuStamp != 0 && lastKnownYawStamp != 0 && imuStamp <= lastKnownYawStamp)) {
            // Hold pose AND velocity together. Raw pod travel during this gap may include rotation
            // about an offset pod. Fuse its accumulated counts when a usable yaw becomes available.
            if (readEndTime - lastTime > MAX_STALE_IMU_NANOS) {
                throw new IllegalStateException("No current IMU observation for 250 ms");
            }
            return;
        }
        double dt = (encoderReadTime - lastTime) * 1e-9;
        if (dt <= 0) return;
        double yawDt = imuStamp != 0 && lastYawStamp != 0 ? (imuStamp - lastYawStamp) * 1e-9 : dt;
        double rotation = Math.atan2(Math.sin(heading - lastYaw), Math.cos(heading - lastYaw));
        double[] distances = new double[encoders.length];
        for (int i = 0; i < encoders.length; i++) {
            int delta = currentCounts[i] - lastCounts[i]; // int wrap preserves incremental encoder travel.
            distances[i] = calibration.distance(i, delta, encoders[i].direction());
        }
        double[] translation = calibration.translation(distances, rotation);
        double x = translation[0], y = translation[1];
        if (!Double.isFinite(x) || !Double.isFinite(y)) throw new IllegalStateException("Invalid encoder displacement");
        double vx = x / dt, vy = y / dt, omega = rotation / yawDt;
        if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
            throw new IllegalStateException("Invalid localizer velocity");
        }
        Pose next = pose.exp(new Twist(x, y, rotation));
        requirePose(next);
        double unwrappedHeading = totalHeading + rotation;
        if (!Double.isFinite(unwrappedHeading)) throw new IllegalStateException("Invalid unwrapped heading");
        pose = next;
        state = MotionState.ofTwist(pose, new Twist(vx, vy, omega));
        totalHeading = unwrappedHeading;
        System.arraycopy(currentCounts, 0, lastCounts, 0, currentCounts.length);
        lastYaw = heading;
        lastYawStamp = imuStamp;
        if (imuStamp != 0) {
            advancedYawStamp = lastKnownYawStamp != 0;
            lastKnownYawStamp = imuStamp;
        }
        lastTime = encoderReadTime;
        sequence++;
    }

    private static void requirePose(Pose pose) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            throw new IllegalArgumentException("Localizer pose must be finite");
        }
    }

    private static void positive(String label, double value) {
        if (!Double.isFinite(value) || value <= 0) throw new IllegalArgumentException(label + " must be finite and > 0");
    }
}
