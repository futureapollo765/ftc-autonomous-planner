package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/** Generated from the planner project. Change mounting and tuning before INIT. */
@Config
public final class PlannedPedroConfig {
    private PlannedPedroConfig() { }

    // GENERATED PROJECT SETTINGS

    /**
     * One immutable mounting choice, captured at INIT. Later Dashboard edits apply
     * only to the next instance; the SDK creates its quaternion from the rotation.
     */
    public static final class ImuMount {
        public final boolean arbitrary;
        public final String logoFacing, usbFacing;
        public final double zDegrees, yDegrees, xDegrees;

        private ImuMount(boolean arbitrary, String logoFacing, String usbFacing,
                         double zDegrees, double yDegrees, double xDegrees) {
            this.arbitrary = arbitrary;
            this.logoFacing = logoFacing;
            this.usbFacing = usbFacing;
            this.zDegrees = zDegrees;
            this.yDegrees = yDegrees;
            this.xDegrees = xDegrees;
            if (arbitrary) {
                finiteAngle("IMU_ROTATION_Z_DEGREES", zDegrees);
                finiteAngle("IMU_ROTATION_Y_DEGREES", yDegrees);
                finiteAngle("IMU_ROTATION_X_DEGREES", xDegrees);
            } else if (axis(logoFacing) == axis(usbFacing)) {
                throw new IllegalArgumentException("IMU logo and USB directions must be perpendicular");
            }
        }

        public RevHubOrientationOnRobot createOrientation() {
            if (arbitrary) {
                // zyxOrientation uses INTRINSIC ZYX DEGREES. Reduce equivalent full
                // turns before the SDK's float conversion so finite doubles cannot overflow.
                return new RevHubOrientationOnRobot(RevHubOrientationOnRobot.zyxOrientation(
                        zDegrees % 360.0, yDegrees % 360.0, xDegrees % 360.0));
            }
            return new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.valueOf(logoFacing),
                    RevHubOrientationOnRobot.UsbFacingDirection.valueOf(usbFacing));
        }

        public String description() {
            return arbitrary ? "Intrinsic ZYX " + zDegrees + " / " + yDegrees + " / "
                    + xDegrees + " deg" : logoFacing + " / " + usbFacing;
        }
    }

    /** Geometry-only snapshot, also usable by the unpowered sensor verification OpMode. */
    public static ImuMount captureImuMount() {
        return new ImuMount(IMU_USE_ARBITRARY_ORIENTATION, LOGO_FACING, USB_FACING,
                IMU_ROTATION_Z_DEGREES, IMU_ROTATION_Y_DEGREES, IMU_ROTATION_X_DEGREES);
    }

    private static void finiteAngle(String label, double degrees) {
        if (!Double.isFinite(degrees)) throw new IllegalArgumentException(label + " must be finite");
    }

    public static void validate() {
        names("MOTOR_NAMES", MOTOR_NAMES, 4);
        signs("MOTOR_DIRECTIONS", MOTOR_DIRECTIONS, 4);
        signs("ENCODER_DIRECTIONS", ENCODER_DIRECTIONS, 4);
        nonnegative("MAX_DRIVE_POWER", MAX_DRIVE_POWER);
        if (MAX_DRIVE_POWER > 1) throw new IllegalArgumentException("MAX_DRIVE_POWER must be <= 1");
        if (IMU_NAME == null || IMU_NAME.trim().isEmpty()) {
            throw new IllegalArgumentException("IMU_NAME is required");
        }
        if (!IMU_ORIENTATION_CONFIRMED) {
            throw new IllegalArgumentException("Verify Control Hub mounting and yaw/pitch/roll, "
                    + "set IMU_ORIENTATION_CONFIRMED=true, then STOP/INIT");
        }
        captureImuMount();
        if (USE_TRACKING_WHEELS) {
            if (POD_NAMES == null || POD_NAMES.length < 2) {
                throw new IllegalArgumentException("At least two actual tracking encoders are required");
            }
            int count = POD_NAMES.length;
            names("POD_NAMES", POD_NAMES, count);
            names("POD_SOURCE_NAMES", POD_SOURCE_NAMES, count);
            signs("POD_DIRECTIONS", POD_DIRECTIONS, count);
            if (POD_IN_PER_TICK == null || POD_IN_PER_TICK.length != count) {
                throw new IllegalArgumentException("POD_IN_PER_TICK must match POD_NAMES");
            }
            for (double scale : POD_IN_PER_TICK) positive("POD_IN_PER_TICK", scale);
            if (POD_COS == null || POD_SIN == null || POD_OFFSETS == null
                    || POD_COS.length != count || POD_SIN.length != count || POD_OFFSETS.length != count) {
                throw new IllegalArgumentException("Tracking wheel geometry must match POD_NAMES");
            }
            new TrackingWheelMath(POD_COS, POD_SIN, POD_OFFSETS);
        } else {
            positive("IN_PER_TICK", IN_PER_TICK);
            positive("LATERAL_MULTIPLIER", LATERAL_MULTIPLIER);
        }
        positive("MAX_FORWARD_VELOCITY", MAX_FORWARD_VELOCITY);
        positive("MAX_STRAFE_VELOCITY", MAX_STRAFE_VELOCITY);
        positive("FORWARD_DECELERATION", FORWARD_DECELERATION);
        positive("STRAFE_DECELERATION", STRAFE_DECELERATION);
        positive("HEADING_P", HEADING_P);
        positive("FORWARD_P", FORWARD_P);
        positive("FORWARD_SECONDARY_P", FORWARD_SECONDARY_P);
        positive("STRAFE_P", STRAFE_P);
        positive("STRAFE_SECONDARY_P", STRAFE_SECONDARY_P);
        finite("BRAKE_FEEDFORWARD", BRAKE_FEEDFORWARD);
        nonnegative("COAST_P", COAST_P);
        finite("COAST_FEEDFORWARD", COAST_FEEDFORWARD);
        finite("FORWARD_LINEAR_BRAKE", FORWARD_LINEAR_BRAKE);
        finite("STRAFE_LINEAR_BRAKE", STRAFE_LINEAR_BRAKE);
        finite("FORWARD_QUADRATIC_BRAKE", FORWARD_QUADRATIC_BRAKE);
        finite("STRAFE_QUADRATIC_BRAKE", STRAFE_QUADRATIC_BRAKE);
        finite("HEADING_LINEAR_BRAKE", HEADING_LINEAR_BRAKE);
        finite("HEADING_QUADRATIC_BRAKE", HEADING_QUADRATIC_BRAKE);
        positive("POSITION_TOLERANCE", POSITION_TOLERANCE);
        positive("HEADING_TOLERANCE", HEADING_TOLERANCE);
        positive("HEADING_KP_LIMIT", HEADING_KP_LIMIT);
        nonnegative("HEADING_DEADBAND_DEGREES", HEADING_DEADBAND_DEGREES);
        if (Math.toRadians(HEADING_DEADBAND_DEGREES) >= HEADING_TOLERANCE
                || HEADING_DEADBAND_DEGREES >= 180) {
            throw new IllegalArgumentException("Heading deadband must be smaller than HEADING_TOLERANCE");
        }
        positive("MAX_HEADING_FEEDBACK", MAX_HEADING_FEEDBACK);
        if (MAX_HEADING_FEEDBACK > 1) {
            throw new IllegalArgumentException("MAX_HEADING_FEEDBACK must be <= 1");
        }
        positive("DRIVE_STARTUP_POWER_PER_SECOND", DRIVE_STARTUP_POWER_PER_SECOND);
        positive("VELOCITY_TOLERANCE", VELOCITY_TOLERANCE);
        positive("PATH_TIMEOUT_SECONDS", PATH_TIMEOUT_SECONDS);
        positive("MAX_PATH_SPEED", MAX_PATH_SPEED);
        if (MAX_PATH_SPEED > 1) throw new IllegalArgumentException("MAX_PATH_SPEED must be <= 1");
        positive("MAX_WHEEL_VEL", MAX_WHEEL_VEL);
        positive("MAX_PROFILE_ACCEL", MAX_PROFILE_ACCEL);
        if (!Double.isFinite(MIN_PROFILE_ACCEL) || MIN_PROFILE_ACCEL >= 0) {
            throw new IllegalArgumentException("MIN_PROFILE_ACCEL must be finite and negative");
        }
    }

    private static int axis(String facing) {
        if ("LEFT".equals(facing) || "RIGHT".equals(facing)) return 0;
        if ("FORWARD".equals(facing) || "BACKWARD".equals(facing)) return 1;
        if ("UP".equals(facing) || "DOWN".equals(facing)) return 2;
        throw new IllegalArgumentException("Invalid IMU facing direction: " + facing);
    }

    private static void names(String label, String[] values, int count) {
        if (values == null || values.length != count) throw new IllegalArgumentException(label + " size mismatch");
        java.util.Set<String> unique = new java.util.HashSet<>();
        for (String name : values) {
            if (name == null || name.trim().isEmpty() || !unique.add(name)) {
                throw new IllegalArgumentException(label + " requires distinct nonempty names");
            }
        }
    }

    private static void signs(String label, int[] values, int count) {
        if (values == null || values.length != count) throw new IllegalArgumentException(label + " size mismatch");
        for (int sign : values) {
            if (sign != -1 && sign != 1) throw new IllegalArgumentException(label + " must contain only +/-1");
        }
    }

    private static void finite(String label, double value) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(label + " must be finite");
    }

    private static void positive(String label, double value) {
        if (!Double.isFinite(value) || value <= 0) throw new IllegalArgumentException(label + " must be finite and > 0");
    }

    private static void nonnegative(String label, double value) {
        if (!Double.isFinite(value) || value < 0) throw new IllegalArgumentException(label + " must be finite and >= 0");
    }
}
