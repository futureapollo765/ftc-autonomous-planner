package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import java.io.File;
import java.io.IOException;
import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import java.util.concurrent.CancellationException;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/** Owns only the four drive motors. No mechanism outputs are configured or powered. */
public final class PlannerPedroRobot implements AutoCloseable {
    private final DcMotorEx[] motors = new DcMotorEx[4];
    final PlannerPedroLocalizer localizer;
    final Follower follower;
    private final OwnedMecanum drive;
    private final Foresight algorithm;
    private final PlannerHeadingControl headingControl;
    private final String calibrationStatus;
    private final double effectiveHeadingLinearBrake, effectiveHeadingQuadraticBrake;
    private final double effectiveCoastKV;

    public PlannerPedroRobot(HardwareMap map, Pose start) {
        try {
            PlannedPedroConfig.validate();
            drive = createDrive(map, motors, () -> MAX_DRIVE_POWER,
                    USE_STARTUP_POWER_RAMP ? new PlannerDriveRamp(DRIVE_STARTUP_POWER_PER_SECOND) : null);
            localizer = new PlannerPedroLocalizer(map, start);
            double sourceHeadingP = HEADING_P;
            ForesightConfig algorithmConfig = createAlgorithmConfig(sourceHeadingP);
            ForesightCalibration measuredCalibration = loadCalibration(map);
            if (measuredCalibration != null) {
                measuredCalibration.applyTo(algorithmConfig);
                algorithmConfig.maxDecelerationConstraint.set(Math.min(-MIN_PROFILE_ACCEL,
                        Math.min(measuredCalibration.value(ForesightCalibration.FORWARD_DECELERATION),
                                measuredCalibration.value(ForesightCalibration.STRAFE_DECELERATION))));
                calibrationStatus = "MEASURED AutoTune profile @ " + measuredCalibration.timestampMillis();
            } else {
                calibrationStatus = "Source/Dashboard tuning (exported " + SOURCE_PROVENANCE + "); no saved profile loaded";
            }
            // Saved profiles may contain the same excessively aggressive heading gain.
            // Apply autonomous stability limits after the profile without changing its data.
            double selectedHeadingP = measuredCalibration == null ? sourceHeadingP
                    : measuredCalibration.value(ForesightCalibration.HEADING_P);
            headingControl = stabilizeHeading(algorithmConfig, selectedHeadingP);
            effectiveCoastKV = algorithmConfig.coast.get().calculate(1.0, 0.0);
            Vector2D headingBrake = algorithmConfig.headingBrakeCoefficients.get();
            effectiveHeadingLinearBrake = headingBrake.x();
            effectiveHeadingQuadraticBrake = headingBrake.y();
            algorithm = new PlannerForesight(algorithmConfig, () -> MAX_DRIVE_POWER);
            drive.braking = algorithm::isBraking;
            follower = new Follower(localizer, drive, algorithm);
        } catch (RuntimeException | Error error) {
            stopAfterFailure(error);
            throw error;
        }
    }

    /** Raw tuning construction; autonomous adds its separate heading limits after profile loading. */
    static ForesightConfig createAlgorithmConfig() {
        return createAlgorithmConfig(HEADING_P);
    }

    private static ForesightConfig createAlgorithmConfig(double headingP) {
        return new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.proportional(headingP));
            c.forwardTranslational.set(Controller.piecewise(
                    Controller.proportional(FORWARD_SECONDARY_P))
                    .put(2.5, Controller.proportional(FORWARD_P)));
            c.strafeTranslational.set(Controller.piecewise(
                    Controller.proportional(STRAFE_SECONDARY_P))
                    .put(2.5, Controller.proportional(STRAFE_P)));
            // Default coast is exactly the generated kV. Optional feedback is manual tuning only.
            Controller coast = Controller.proportionalFeedforward(COAST_FEEDFORWARD);
            c.coast.set(COAST_P == 0.0 ? coast
                    : Controller.sum(Controller.proportional(COAST_P), coast));
            c.brake.set(Controller.proportionalFeedforward(BRAKE_FEEDFORWARD));
            c.linearBrakeCoefficients.set(Matrix.diag(FORWARD_LINEAR_BRAKE, STRAFE_LINEAR_BRAKE));
            c.quadraticBrakeCoefficients.set(Matrix.diag(FORWARD_QUADRATIC_BRAKE, STRAFE_QUADRATIC_BRAKE));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_LINEAR_BRAKE, HEADING_QUADRATIC_BRAKE));
            c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(FORWARD_DECELERATION);
            c.naturalStrafeDeceleration.set(STRAFE_DECELERATION);
            c.maxPathSpeed.set(MAX_PATH_SPEED);
            c.maxVelocityConstraint.set(MAX_WHEEL_VEL);
            c.maxAccelerationConstraint.set(MAX_PROFILE_ACCEL);
            c.maxDecelerationConstraint.set(Math.min(-MIN_PROFILE_ACCEL,
                    Math.min(FORWARD_DECELERATION, STRAFE_DECELERATION)));
            c.translationalConstraint.set(POSITION_TOLERANCE);
            c.headingConstraint.set(HEADING_TOLERANCE);
            c.velocityConstraint.set(VELOCITY_TOLERANCE);
            c.timeoutConstraint.set(PATH_TIMEOUT_SECONDS * 1000.0);
            c.pathSkip.set(true);
            c.brakeAtEnd.set(true);
        });
    }

    static PlannerHeadingControl stabilizeHeading(ForesightConfig config, double selectedHeadingP) {
        PlannerHeadingControl control = new PlannerHeadingControl(selectedHeadingP,
                HEADING_KP_LIMIT, HEADING_DEADBAND_DEGREES, MAX_HEADING_FEEDBACK);
        config.headingFeedback.set(control);
        return control;
    }

    public String calibrationStatus() { return calibrationStatus; }
    PlannerHeadingControl headingControl() { return headingControl; }
    double followerHeadingError() { return algorithm.headingError(); }
    DrivePowers requestedDrivePowers() { return drive.requested; }
    DrivePowers appliedDrivePowers() { return drive.applied; }
    double targetSpeed() { return algorithm.targetVelocity(); }
    void captureTrace(PlannerControlTrace trace, long loopStart, Follower.Mode previousMode) {
        PlannerControlTrace.Frame frame = trace.next(loopStart);
        frame.observation = localizer.observationNanos();
        frame.sequence = localizer.observationSequence();
        frame.readTime = localizer.sensorReadNanos();
        frame.acquisition = localizer.imuAcquisitionNanos();
        frame.imuAge = localizer.imuAgeNanos();
        frame.advanced = localizer.imuTimestampAdvanced();
        frame.braking = follower.following() && algorithm.isBraking();
        frame.motion(follower, previousMode, algorithm.allocator.getTranslationalVector(),
                algorithm.allocator.getHeadingPower(), algorithm.targetVelocity(), drive.requested);
        System.arraycopy(drive.wheelPowers, 0, frame.wheels, 0, 4);
    }
    double measuredTangentialSpeed() { return measuredTangentialSpeed(algorithm, follower); }

    static double measuredTangentialSpeed(Foresight algorithm, Follower follower) {
        // READY telemetry precedes the first Pedro calculation and tangent selection.
        Vector2D tangent = algorithm.closestTangent();
        return tangent == null ? 0.0 : tangent.dot(follower.velocity().toVector2D());
    }
    boolean isBraking() { return algorithm.isBraking(); }
    double coastKV() { return effectiveCoastKV; }
    ConfigVar<Double> routeSpeedConstraint() { return algorithm.config.maxVelocityConstraint; }
    double velocityLimit() { return routeSpeedConstraint().get(); }
    double accelerationLimit() { return algorithm.config.maxAccelerationConstraint.get(); }
    double pathSpeedFraction() { return algorithm.config.maxPathSpeed.get(); }
    boolean usesStartupPowerRamp() { return drive.ramp != null; }

    void beginPath() { drive.resetRamp(); }

    double[] commandedWheelPowers() {
        double[] powers = new double[motors.length];
        for (int i = 0; i < powers.length; i++) powers[i] = motors[i].getPower();
        return powers;
    }

    public double headingLinearBrake() {
        return effectiveHeadingLinearBrake;
    }

    public double headingQuadraticBrake() {
        return effectiveHeadingQuadraticBrake;
    }

    public static File calibrationFile(HardwareMap map) {
        return new File(map.appContext.getFilesDir(), SAVED_PROFILE_ID + "-tuning/foresight-v1.properties");
    }

    public static String hardwareFingerprint() { return ForesightHardwareFingerprint.current(); }

    private static ForesightCalibration loadCalibration(HardwareMap map) {
        if (!USE_SAVED_CALIBRATION) {
            if (REQUIRE_SAVED_CALIBRATION) {
                throw new IllegalStateException("Saved calibration is required but USE_SAVED_CALIBRATION=false");
            }
            return null;
        }
        File file = calibrationFile(map);
        if (!file.exists() && !REQUIRE_SAVED_CALIBRATION) return null;
        try {
            return ForesightCalibration.load(file, hardwareFingerprint());
        } catch (IOException failure) {
            throw new IllegalStateException("Saved Foresight calibration is missing, corrupt or belongs to "
                    + "different hardware. Complete AutoTune again. File: " + file, failure);
        }
    }

    /** Factory for the official tuner. Does not initialize or operate any mechanism. */
    public static Localizer createTuningLocalizer(HardwareMap map) {
        PlannedPedroConfig.validate();
        enableBulkCaching(map);
        return new PlannerPedroLocalizer(map, new Pose(0, 0, 0));
    }

    /** Full power is intentional for identification, after AutoTune's per-run confirmation. */
    public static Drivetrain createTuningDrivetrain(HardwareMap map) {
        PlannedPedroConfig.validate();
        DcMotorEx[] owned = new DcMotorEx[4];
        try {
            return createDrive(map, owned, () -> 1.0, null);
        } catch (RuntimeException | Error failure) {
            try { stopDriveMotors(owned); }
            catch (RuntimeException cleanup) {
                if (isStopSignal(cleanup) && !isStopSignal(failure)) {
                    cleanup.addSuppressed(failure);
                    throw cleanup;
                }
                if (failure != cleanup) failure.addSuppressed(cleanup);
            }
            throw failure;
        }
    }

    public static void stopTuningDrivetrain(Drivetrain drive) {
        if (drive instanceof OwnedMecanum) ((OwnedMecanum) drive).stopOwned();
        else if (drive != null) drive.drive(DrivePowers.zero(), false);
    }

    private static void enableBulkCaching(HardwareMap map) {
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    private static OwnedMecanum createDrive(HardwareMap map, DcMotorEx[] owned,
                                            DoubleSupplier limit, PlannerDriveRamp ramp) {
        enableBulkCaching(map);
        String[] names = MOTOR_NAMES.clone();
        int[] directions = MOTOR_DIRECTIONS.clone();
        for (int i = 0; i < owned.length; i++) {
            owned[i] = requiredMotor(map, names[i]);
            owned[i].setPower(0);
            for (int j = 0; j < i; j++) {
                if (owned[i] == owned[j]) throw new IllegalArgumentException("Duplicate drive motor/alias: " + names[i]);
            }
            owned[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        OwnedMecanum drive = new OwnedMecanum(map, names, directions, owned, limit, ramp);
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return drive;
    }

    private static final class OwnedMecanum extends Mecanum {
        private final DcMotorEx[] owned;
        private final DoubleSupplier limit;
        private final PlannerDriveRamp ramp;
        private BooleanSupplier braking = () -> false;
        private long lastDriveNanos;
        private DrivePowers requested = DrivePowers.zero(), applied = DrivePowers.zero();

        OwnedMecanum(HardwareMap map, String[] names, int[] directions,
                     DcMotorEx[] owned, DoubleSupplier limit, PlannerDriveRamp ramp) {
            super(map, new MecanumConfig(c -> {
                c.frontLeftName.set(names[0]); c.frontRightName.set(names[1]);
                c.backLeftName.set(names[2]); c.backRightName.set(names[3]);
                c.frontLeftDirection.set(direction(directions[0]));
                c.frontRightDirection.set(direction(directions[1]));
                c.backLeftDirection.set(direction(directions[2]));
                c.backRightDirection.set(direction(directions[3]));
                c.powerThreshold.set(0.0);
            }));
            this.owned = owned;
            this.limit = limit;
            this.ramp = ramp;
        }

        @Override public double maxScaling(DrivePowers current, DrivePowers delta) {
            // Inform Pedro's allocator of the same live wheel envelope enforced below.
            return limitedScaling(current, delta, limit.getAsDouble());
        }

        @Override public void drive(DrivePowers powers, boolean manual) {
            double cap = limit.getAsDouble();
            DrivePowers bounded = limitedPowers(powers, cap);
            if (ramp != null) bounded = applyBenchRamp(powers, bounded, cap);
            requested = powers;
            applied = bounded;
            super.drive(bounded, manual);
        }

        private DrivePowers applyBenchRamp(DrivePowers request, DrivePowers bounded, double cap) {
            long now = System.nanoTime();
            // INIT/wait time cannot precharge the ramp. Long stalls cannot cause
            // a one-frame power jump; zero commands reset the startup envelope.
            double dt = lastDriveNanos == 0 ? 0.0
                    : Math.min(0.05, Math.max(0.0, (now - lastDriveNanos) * 1e-9));
            lastDriveNanos = request.forward() == 0.0 && request.strafe() == 0.0 ? 0 : now;
            return ramp.apply(bounded, dt, cap, braking.getAsBoolean());
        }

        void resetRamp() {
            if (ramp != null) ramp.reset();
            lastDriveNanos = 0;
        }

        void stopOwned() {
            resetRamp();
            requested = applied = DrivePowers.zero();
            stopDriveMotors(owned);
        }
    }

    /**
     * Largest lambda in [0,1] whose mixed wheel commands current + lambda*delta
     * fit the actual wheel-power envelope. Scaling an upstream unit-envelope
     * answer by the cap is incorrect when current is already nonzero.
     */
    static double limitedScaling(DrivePowers current, DrivePowers delta, double limit) {
        validatePowerLimit(limit);
        double[] base = wheelMix(current), step = wheelMix(delta);
        double lower = 0.0, upper = 1.0;
        for (int i = 0; i < base.length; i++) {
            if (step[i] == 0.0) {
                if (Math.abs(base[i]) > limit) return 0.0;
                continue;
            }
            double first = (-limit - base[i]) / step[i];
            double second = (limit - base[i]) / step[i];
            lower = Math.max(lower, Math.min(first, second));
            upper = Math.min(upper, Math.max(first, second));
            if (lower > upper) return 0.0;
        }
        return Math.max(0.0, Math.min(1.0, upper));
    }

    private static void validatePowerLimit(double limit) {
        if (!Double.isFinite(limit) || limit < 0 || limit > 1) {
            throw new IllegalArgumentException("MAX_DRIVE_POWER must be finite and in [0, 1]");
        }
    }

    private static double[] wheelMix(DrivePowers powers) {
        if (powers == null || !Double.isFinite(powers.forward())
                || !Double.isFinite(powers.strafe()) || !Double.isFinite(powers.turn())) {
            throw new IllegalStateException("Pedro returned non-finite drive power");
        }
        double forward = powers.forward(), strafe = powers.strafe(), turn = powers.turn();
        double[] wheels = {forward - strafe - turn, forward + strafe + turn,
                forward + strafe - turn, forward - strafe + turn};
        for (double wheel : wheels) {
            if (!Double.isFinite(wheel)) throw new IllegalStateException("Pedro wheel mix overflowed");
        }
        return wheels;
    }

    /**
     * Pure cap for the pinned Pedro 3.0.2 Mecanum FL/FR/BL/BR mix.
     * Its applyDrive normalizes this linear mix, and CachedMotor only clips/caches;
     * neither adds voltage compensation or another power multiplier after this cap.
     */
    static DrivePowers limitedPowers(DrivePowers powers, double limit) {
        validatePowerLimit(limit);
        double[] wheels = wheelMix(powers);
        double forward = powers.forward(), strafe = powers.strafe(), turn = powers.turn();
        double largest = 0;
        for (double wheel : wheels) largest = Math.max(largest, Math.abs(wheel));
        double normalization = Math.max(1.0, largest);
        double normalizedMaximum = largest / normalization;
        double scale = (normalizedMaximum > limit ? limit / normalizedMaximum : 1.0)
                / normalization;
        return new DrivePowers(forward * scale, strafe * scale, turn * scale);
    }

    private static DcMotorEx requiredMotor(HardwareMap map, String name) {
        try {
            DcMotorEx motor = map.get(DcMotorEx.class, name);
            if (motor == null) throw new IllegalArgumentException("Device not found");
            return motor;
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            throw new IllegalArgumentException("Required drive DcMotorEx '" + name
                    + "' is missing/wrong type. Check the active robot configuration.", error);
        }
    }

    private static DcMotorSimple.Direction direction(int sign) {
        if (sign != -1 && sign != 1) throw new IllegalArgumentException("Motor direction must be +/-1");
        return sign == 1 ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
    }

    private void zeroMotors() {
        if (drive != null) drive.stopOwned();
        else stopDriveMotors(motors); // Covers a partially initialized drive factory.
    }

    private static void stopDriveMotors(DcMotorEx[] owned) {
        // Attempt every output even if another controller disconnects or requests SDK stop.
        RuntimeException failure = null;
        for (DcMotorEx motor : owned) {
            if (motor == null) continue;
            try {
                motor.setPower(0);
            } catch (RuntimeException error) {
                failure = collect(failure, error);
            }
            try {
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            } catch (RuntimeException error) {
                failure = collect(failure, error);
            }
        }
        if (failure != null) throw failure;
    }

    private static RuntimeException collect(RuntimeException failure, RuntimeException error) {
        if (failure == null) return error;
        if (isStopSignal(error) && !isStopSignal(failure)) {
            if (failure != error) error.addSuppressed(failure);
            return error;
        }
        if (failure != error) failure.addSuppressed(error);
        return failure;
    }

    private void stopAfterFailure(Throwable original) {
        try {
            zeroMotors();
        } catch (RuntimeException stopError) {
            if (isStopSignal(stopError) && !isStopSignal(original)) {
                stopError.addSuppressed(original);
                throw stopError;
            }
            if (original != stopError) original.addSuppressed(stopError);
        }
    }

    private static boolean isStopSignal(Throwable error) {
        return error instanceof OpModeManagerImpl.ForceStopException
                || error instanceof CancellationException;
    }

    @Override public void close() {
        try {
            // Pedro stop changes follower mode; explicit motor zeros are still required.
            follower.stop();
        } catch (RuntimeException | Error error) {
            stopAfterFailure(error);
            throw error;
        }
        zeroMotors();
    }
}
