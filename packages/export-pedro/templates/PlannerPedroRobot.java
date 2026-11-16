package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/** Owns only the four drive motors. No mechanism outputs are configured or powered. */
final class PlannerPedroRobot implements AutoCloseable {
    private final DcMotorEx[] motors = new DcMotorEx[4];
    final PlannerPedroLocalizer localizer;
    final Follower follower;

    PlannerPedroRobot(HardwareMap map, Pose start) {
        try {
            for (LynxModule hub : map.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            // Bind first so constructor failures also zero every motor already found.
            for (int i = 0; i < motors.length; i++) {
                motors[i] = map.get(DcMotorEx.class, MOTOR_NAMES[i]);
                motors[i].setPower(0);
                for (int j = 0; j < i; j++) {
                    if (motors[i] == motors[j]) throw new IllegalArgumentException("Duplicate drive motor device");
                }
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            Mecanum drive = new Mecanum(map, new MecanumConfig(c -> {
                c.frontLeftName.set(MOTOR_NAMES[0]); c.frontRightName.set(MOTOR_NAMES[1]);
                c.backLeftName.set(MOTOR_NAMES[2]); c.backRightName.set(MOTOR_NAMES[3]);
                c.frontLeftDirection.set(direction(MOTOR_DIRECTIONS[0]));
                c.frontRightDirection.set(direction(MOTOR_DIRECTIONS[1]));
                c.backLeftDirection.set(direction(MOTOR_DIRECTIONS[2]));
                c.backRightDirection.set(direction(MOTOR_DIRECTIONS[3]));
                c.powerThreshold.set(0.0);
            })) {
                @Override public void drive(DrivePowers powers, boolean manual) {
                    if (!Double.isFinite(powers.forward()) || !Double.isFinite(powers.strafe()) || !Double.isFinite(powers.turn()))
                        throw new IllegalStateException("Pedro returned non-finite drive power");
                    super.drive(powers, manual);
                }
            };
            localizer = new PlannerPedroLocalizer(map, start);
            follower = new Follower(localizer, drive, new Foresight(new ForesightConfig(c -> {
                c.headingFeedback.set(Controller.proportional(HEADING_P));
                c.forwardTranslational.set(Controller.proportional(FORWARD_P));
                c.strafeTranslational.set(Controller.proportional(STRAFE_P));
                // Brake takes target velocity, while coast takes target velocity and velocity error.
                c.brake.set(Controller.proportionalFeedforward(BRAKE_FEEDFORWARD));
                c.coast.set(Controller.sum(Controller.proportional(COAST_P), Controller.proportionalFeedforward(COAST_FEEDFORWARD)));
                c.linearBrakeCoefficients.set(Matrix.diag(FORWARD_LINEAR_BRAKE, STRAFE_LINEAR_BRAKE));
                c.quadraticBrakeCoefficients.set(Matrix.diag(FORWARD_QUADRATIC_BRAKE, STRAFE_QUADRATIC_BRAKE));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_LINEAR_BRAKE, HEADING_QUADRATIC_BRAKE));
                c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY);
                c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
                c.naturalForwardDeceleration.set(FORWARD_DECELERATION);
                c.naturalStrafeDeceleration.set(STRAFE_DECELERATION);
                c.maxVelocityConstraint.set(MAX_WHEEL_VEL);
                c.maxAccelerationConstraint.set(MAX_PROFILE_ACCEL);
                c.maxDecelerationConstraint.set(Math.min(-MIN_PROFILE_ACCEL, Math.min(FORWARD_DECELERATION, STRAFE_DECELERATION)));
                c.translationalConstraint.set(POSITION_TOLERANCE);
                c.headingConstraint.set(HEADING_TOLERANCE);
                c.velocityConstraint.set(VELOCITY_TOLERANCE);
                c.timeoutConstraint.set(PATH_TIMEOUT_SECONDS * 1000.0);
                c.pathSkip.set(true);
                c.brakeAtEnd.set(true);
            })));
        } catch (RuntimeException | Error error) {
            zeroMotors();
            throw error;
        }
    }

    private static DcMotorSimple.Direction direction(int sign) {
        if (sign != -1 && sign != 1) throw new IllegalArgumentException("Motor direction must be +/-1");
        return sign == 1 ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
    }

    private void zeroMotors() {
        // Best effort for every output even if another controller disconnects during cleanup.
        for (DcMotorEx motor : motors) {
            if (motor == null) continue;
            try { motor.setPower(0); } catch (RuntimeException ignored) { }
            try { motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); } catch (RuntimeException ignored) { }
        }
    }

    @Override public void close() {
        try { follower.stop(); } finally { zeroMotors(); }
    }
}
