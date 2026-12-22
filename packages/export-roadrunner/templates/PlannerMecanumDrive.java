package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Actions;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.HolonomicController;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Twist2d;
import com.acmerobotics.roadrunner.Twist2dDual;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.LynxFirmware;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Arrays;
import java.util.Iterator;
import java.util.function.DoubleFunction;

import static org.firstinspires.ftc.teamcode.ftcplan.PlannedRobotConfig.*;

/** Hardware follower for the planner's centered, standard mecanum model. */
final class PlannerMecanumDrive implements AutoCloseable {
    // Road Runner's wheel argument order is FL, BL, BR, FR.
    private static final String[] MOTOR_NAMES = {
        FRONT_LEFT_NAME, BACK_LEFT_NAME, BACK_RIGHT_NAME, FRONT_RIGHT_NAME
    };
    private static final int[] MOTOR_DIRECTIONS = {
        FRONT_LEFT_MOTOR_DIRECTION, BACK_LEFT_MOTOR_DIRECTION,
        BACK_RIGHT_MOTOR_DIRECTION, FRONT_RIGHT_MOTOR_DIRECTION
    };
    private static final int[] ENCODER_DIRECTIONS = {
        FRONT_LEFT_ENCODER_DIRECTION, BACK_LEFT_ENCODER_DIRECTION,
        BACK_RIGHT_ENCODER_DIRECTION, FRONT_RIGHT_ENCODER_DIRECTION
    };

    private final MecanumKinematics kinematics;
    private final HolonomicController controller;
    private final MotorFeedforward feedforward;
    private final TurnConstraints turnConstraints;
    private final VelConstraint velocityConstraint;
    private final AccelConstraint accelerationConstraint;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final DriveEncoder[] encoders = new DriveEncoder[4];
    private final DriveEncoder[] podEncoders;
    private final TrackingWheelMath trackingMath;
    private final IMU imu;
    private final VoltageSensor voltageSensor;
    private Pose2d pose;
    private PoseVelocity2d velocity = new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
    private Rotation2d lastHeading;

    PlannerMecanumDrive(HardwareMap hardwareMap, Pose2d startPose) {
        validateConfig();
        pose = startPose;
        trackingMath = USE_TRACKING_WHEELS ? new TrackingWheelMath(POD_COS, POD_SIN, POD_OFFSETS) : null;
        podEncoders = new DriveEncoder[USE_TRACKING_WHEELS ? POD_NAMES.length : 0];
        kinematics = new MecanumKinematics(EFFECTIVE_TRACK_WIDTH, LATERAL_MULTIPLIER);
        controller = new HolonomicController(
                AXIAL_GAIN, LATERAL_GAIN, HEADING_GAIN,
                AXIAL_VEL_GAIN, LATERAL_VEL_GAIN, HEADING_VEL_GAIN);
        // The generated feedforward uses volts and inches, matching wheelVels from kinematics.
        feedforward = new MotorFeedforward(K_S, K_V, K_A);
        turnConstraints = new TurnConstraints(MAX_ANG_VEL, -MAX_ANG_ACCEL, MAX_ANG_ACCEL);
        velocityConstraint = new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(MAX_WHEEL_VEL),
                new AngularVelConstraint(MAX_ANG_VEL)));
        accelerationConstraint = new ProfileAccelConstraint(MIN_PROFILE_ACCEL, MAX_PROFILE_ACCEL);

        try {
            LynxFirmware.throwIfModulesAreOutdated(hardwareMap);
            for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
                module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
            for (int i = 0; i < motors.length; i++) {
                DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
                motors[i] = motor;
                motor.setPower(0);
                for (int previous = 0; previous < i; previous++) {
                    if (motors[previous] == motor) {
                        throw new IllegalArgumentException("Motor aliases resolve to one device: "
                                + MOTOR_NAMES[previous] + " and " + MOTOR_NAMES[i]);
                    }
                }
                motor.setDirection(direction(MOTOR_DIRECTIONS[i]));
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                encoders[i] = new DriveEncoder(motor, ENCODER_DIRECTIONS[i], IN_PER_TICK);
            }

            DcMotorEx[] podDevices = new DcMotorEx[podEncoders.length];
            for (int i = 0; i < podEncoders.length; i++) {
                DcMotorEx podDevice = hardwareMap.get(DcMotorEx.class, POD_NAMES[i]);
                for (int previous = 0; previous < i; previous++) {
                    if (podDevices[previous] == podDevice) {
                        throw new IllegalArgumentException("Tracking wheel aliases resolve to one encoder: "
                                + POD_NAMES[previous] + " and " + POD_NAMES[i]);
                    }
                }
                podDevices[i] = podDevice;
                // Encoder inputs may occupy drive motor ports. Reading a pod must not reconfigure outputs.
                podEncoders[i] = new DriveEncoder(podDevice, POD_DIRECTIONS[i], POD_IN_PER_TICK[i]);
            }
            imu = hardwareMap.get(IMU.class, IMU_NAME);
            RevHubOrientationOnRobot orientation = USE_ARBITRARY_IMU_MOUNT
                    ? new RevHubOrientationOnRobot(RevHubOrientationOnRobot.zyxOrientation(
                            IMU_ROTATION_Z_DEGREES % 360.0,
                            IMU_ROTATION_Y_DEGREES % 360.0,
                            IMU_ROTATION_X_DEGREES % 360.0))
                    : new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.valueOf(LOGO_FACING),
                            RevHubOrientationOnRobot.UsbFacingDirection.valueOf(USB_FACING));
            if (!imu.initialize(new IMU.Parameters(orientation))) {
                throw new IllegalStateException("Cannot initialize IMU: " + IMU_NAME);
            }
            Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
            if (!voltageSensors.hasNext()) {
                throw new IllegalStateException("No Robot Controller voltage sensor is available");
            }
            voltageSensor = voltageSensors.next();
            readVoltage();
            lastHeading = readHeading();
        } catch (RuntimeException | Error failure) {
            try {
                stop();
            } catch (RuntimeException | Error stopFailure) {
                if (stopFailure != failure) failure.addSuppressed(stopFailure);
            }
            throw failure;
        }
    }

    TrajectoryActionBuilder actionBuilder(Pose2d startPose) {
        return new TrajectoryActionBuilder(
                turn -> new DriveAction(turn.duration, turn::get),
                trajectory -> new DriveAction(trajectory.duration, trajectory::get),
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                startPose, 0.0, turnConstraints, velocityConstraint, accelerationConstraint);
    }

    @Override
    public void close() {
        stop();
    }

    void stop() {
        Throwable failure = null;
        for (DcMotorEx motor : motors) {
            if (motor == null) continue;
            try {
                motor.setPower(0);
            } catch (RuntimeException | Error exception) {
                if (failure == null) failure = exception;
                else if (failure != exception) failure.addSuppressed(exception);
            }
        }
        if (failure instanceof Error) throw (Error) failure;
        if (failure != null) throw (RuntimeException) failure;
    }

    void captureLocalizationBaseline() {
        for (DriveEncoder encoder : USE_TRACKING_WHEELS ? podEncoders : encoders) {
            encoder.captureBaseline();
        }
        lastHeading = readHeading();
    }

    void updatePoseEstimate() {
        Rotation2d heading = readHeading();
        double headingDelta = heading.minus(lastHeading);
        double yawRate = readYawRate();
        Vector2d displacement;
        Vector2d linearVelocity;
        if (USE_TRACKING_WHEELS) {
            double[] distances = new double[podEncoders.length];
            double[] speeds = new double[podEncoders.length];
            for (int i = 0; i < podEncoders.length; i++) {
                DualNum<Time> observation = podEncoders[i].read();
                distances[i] = observation.get(0);
                speeds[i] = observation.get(1);
            }
            double[] translation = trackingMath.solve(distances, headingDelta);
            double[] translationVelocity = trackingMath.solve(speeds, yawRate);
            displacement = new Vector2d(translation[0], translation[1]);
            linearVelocity = new Vector2d(translationVelocity[0], translationVelocity[1]);
        } else {
            Twist2dDual<Time> wheelTwist = kinematics.forward(new MecanumKinematics.WheelIncrements<>(
                    encoders[0].read(), encoders[1].read(), encoders[2].read(), encoders[3].read()));
            displacement = wheelTwist.line.value();
            linearVelocity = wheelTwist.velocity().value().linearVel;
        }
        // Exponential integration translates the body twist at the configured chassis origin.
        pose = pose.plus(new Twist2d(displacement, headingDelta));
        lastHeading = heading;
        velocity = new PoseVelocity2d(linearVelocity, yawRate);
    }

    private double readYawRate() {
        // FTC SDK 11 converts angular rates with UnnormalizedAngleUnit. Preserve rates above pi rad/s.
        double yawRate = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
        if (!Double.isFinite(yawRate)) throw new IllegalStateException("Invalid IMU yaw rate");
        return yawRate;
    }

    private Rotation2d readHeading() {
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(yaw)) throw new IllegalStateException("Invalid IMU yaw");
        return Rotation2d.exp(yaw);
    }

    private double readVoltage() {
        double voltage = voltageSensor.getVoltage();
        if (!Double.isFinite(voltage) || voltage <= 0) {
            throw new IllegalStateException("Invalid drive supply voltage");
        }
        return voltage;
    }

    private double motorPower(DualNum<Time> velocity, double voltage) {
        double power = feedforward.compute(velocity) / voltage;
        if (!Double.isFinite(power)) throw new IllegalStateException("Invalid requested motor power");
        return Math.max(-1.0, Math.min(1.0, power));
    }

    private final class DriveAction implements Action {
        private final double duration;
        private final DoubleFunction<Pose2dDual<Time>> targetAt;
        private double beginTime = Double.NaN;

        DriveAction(double duration, DoubleFunction<Pose2dDual<Time>> targetAt) {
            if (!Double.isFinite(duration) || duration < 0) {
                throw new IllegalArgumentException("Invalid Road Runner action duration");
            }
            this.duration = duration;
            this.targetAt = targetAt;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double now = Actions.now();
            if (Double.isNaN(beginTime)) beginTime = now;
            double elapsed = now - beginTime;
            if (elapsed >= duration) {
                stop();
                return false;
            }

            PoseVelocity2dDual<Time> command = controller.compute(targetAt.apply(elapsed), pose, velocity);
            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = readVoltage();
            double frontLeftPower = motorPower(wheelVels.leftFront, voltage);
            double backLeftPower = motorPower(wheelVels.leftBack, voltage);
            double backRightPower = motorPower(wheelVels.rightBack, voltage);
            double frontRightPower = motorPower(wheelVels.rightFront, voltage);
            motors[0].setPower(frontLeftPower);
            motors[1].setPower(backLeftPower);
            motors[2].setPower(backRightPower);
            motors[3].setPower(frontRightPower);
            packet.put("x (in)", pose.position.x);
            packet.put("y (in)", pose.position.y);
            packet.put("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            return true;
        }
    }

    private static final class DriveEncoder {
        private final OverflowEncoder encoder;
        private int lastPosition;
        private final double inPerTick;

        DriveEncoder(DcMotorEx motor, int encoderDirection, double inPerTick) {
            this.inPerTick = inPerTick;
            RawEncoder raw = new RawEncoder(motor);
            // RawEncoder undoes DcMotorEx's selected motor direction before applying this
            // independent sign, relative to SDK counts with the selected direction FORWARD.
            raw.setDirection(direction(encoderDirection));
            encoder = new OverflowEncoder(raw);
        }

        void captureBaseline() {
            lastPosition = encoder.getPositionAndVelocity().position;
        }

        DualNum<Time> read() {
            PositionVelocityPair reading = encoder.getPositionAndVelocity();
            int delta = reading.position - lastPosition;
            lastPosition = reading.position;
            return new DualNum<Time>(new double[]{delta, reading.velocity}).times(inPerTick);
        }
    }

    private static DcMotorSimple.Direction direction(int sign) {
        if (sign == 1) return DcMotorSimple.Direction.FORWARD;
        if (sign == -1) return DcMotorSimple.Direction.REVERSE;
        throw new IllegalArgumentException("Expected direction sign +1 or -1");
    }

    private static void validateConfig() {
        if (USE_TRACKING_WHEELS) {
            int count = POD_NAMES.length;
            if (count < 2 || POD_DIRECTIONS.length != count || POD_IN_PER_TICK.length != count
                    || POD_COS.length != count || POD_SIN.length != count || POD_OFFSETS.length != count) {
                throw new IllegalArgumentException("Tracking wheel configuration arrays must match");
            }
            for (int i = 0; i < count; i++) {
                if (POD_NAMES[i].trim().isEmpty()) throw new IllegalArgumentException("Empty tracking wheel name");
                direction(POD_DIRECTIONS[i]);
                if (!Double.isFinite(POD_IN_PER_TICK[i]) || POD_IN_PER_TICK[i] <= 0) {
                    throw new IllegalArgumentException("Tracking wheel distance per tick must be finite and positive");
                }
            }
        }
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            if (MOTOR_NAMES[i].trim().isEmpty()) throw new IllegalArgumentException("Empty motor name");
            direction(MOTOR_DIRECTIONS[i]);
            direction(ENCODER_DIRECTIONS[i]);
        }
        double[] positive = {
            IN_PER_TICK, LATERAL_IN_PER_TICK, EFFECTIVE_TRACK_WIDTH, LATERAL_MULTIPLIER,
            MAX_WHEEL_VEL, -MIN_PROFILE_ACCEL, MAX_PROFILE_ACCEL, MAX_ANG_VEL, MAX_ANG_ACCEL, K_V
        };
        double[] nonnegative = {
            K_S, K_A, AXIAL_GAIN, LATERAL_GAIN, HEADING_GAIN,
            AXIAL_VEL_GAIN, LATERAL_VEL_GAIN, HEADING_VEL_GAIN
        };
        for (double value : positive) {
            if (!Double.isFinite(value) || value <= 0) {
                throw new IllegalArgumentException("Drive scales, limits and kV must be finite and positive");
            }
        }
        for (double value : nonnegative) {
            if (!Double.isFinite(value) || value < 0) {
                throw new IllegalArgumentException("Gains, kS and kA must be finite and nonnegative");
            }
        }
    }
}

/*
The Lynx firmware and bulk caching setup follows the Road Runner quickstart.
https://github.com/acmerobotics/road-runner-quickstart/tree/6e63a7792e9bb6958798bf46fc03d84765b50c51
The following notice applies to the FIRST material only.

Copyright (c) 2014-2022 FIRST.  All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted (subject to the limitations in the disclaimer below) provided that
the following conditions are met:

Redistributions of source code must retain the above copyright notice, this list
of conditions and the following disclaimer.

Redistributions in binary form must reproduce the above copyright notice, this
list of conditions and the following disclaimer in the documentation and/or
other materials provided with the distribution.

Neither the name of FIRST nor the names of its contributors
may be used to endorse or promote products derived from this software without
specific prior written permission.

NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

*/
