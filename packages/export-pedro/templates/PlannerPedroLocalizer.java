package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/** Planner body +x forward/+y left, inches/radians. Sensor ports are read without reconfiguration. */
final class PlannerPedroLocalizer implements Localizer {
    private final DcMotorEx[] encoders;
    private final int[] directions;
    private final double[] scales;
    private final int[] lastCounts;
    private final IMU imu;
    private final TrackingWheelMath trackingMath;
    private Pose pose;
    private MotionState state = MotionState.zero();
    private double lastYaw;
    private double totalHeading;
    private long lastTime;

    PlannerPedroLocalizer(HardwareMap map, Pose initialPose) {
        String[] names = USE_TRACKING_WHEELS ? POD_NAMES : MOTOR_NAMES;
        directions = USE_TRACKING_WHEELS ? POD_DIRECTIONS : ENCODER_DIRECTIONS;
        scales = USE_TRACKING_WHEELS ? POD_IN_PER_TICK : new double[]{IN_PER_TICK, IN_PER_TICK, IN_PER_TICK, IN_PER_TICK};
        encoders = new DcMotorEx[names.length];
        lastCounts = new int[names.length];
        for (int i = 0; i < names.length; i++) {
            encoders[i] = map.get(DcMotorEx.class, names[i]);
            for (int previous = 0; previous < i; previous++) {
                if (encoders[i] == encoders[previous]) throw new IllegalArgumentException("Duplicate encoder device: " + names[i]);
            }
        }
        trackingMath = USE_TRACKING_WHEELS ? new TrackingWheelMath(POD_COS, POD_SIN, POD_OFFSETS) : null;
        imu = map.get(IMU.class, IMU_NAME);
        RevHubOrientationOnRobot mounting = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.valueOf(LOGO_FACING),
                RevHubOrientationOnRobot.UsbFacingDirection.valueOf(USB_FACING));
        if (!imu.initialize(new IMU.Parameters(mounting))) throw new IllegalStateException("Cannot initialize IMU");
        setPose(initialPose);
    }

    private double yaw() {
        double value = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(value)) throw new IllegalStateException("Invalid IMU yaw");
        return value;
    }

    void captureBaseline() {
        for (int i = 0; i < encoders.length; i++) lastCounts[i] = encoders[i].getCurrentPosition();
        lastYaw = yaw();
        lastTime = System.nanoTime();
        state = MotionState.ofTwist(pose, Twist.zero());
    }

    double totalHeading() { return totalHeading; }

    @Override public void setPose(Pose nextPose) {
        pose = nextPose;
        totalHeading = nextPose.heading();
        captureBaseline();
    }

    @Override public MotionState state() { return state; }
    @Override public void reset() { setPose(Pose.zero()); }

    @Override public void update() {
        long now = System.nanoTime();
        double dt = (now - lastTime) * 1e-9;
        if (dt <= 0) return;
        double[] distances = new double[encoders.length];
        for (int i = 0; i < encoders.length; i++) {
            int current = encoders[i].getCurrentPosition();
            int delta = current - lastCounts[i]; // int overflow preserves wrapped encoder differences.
            lastCounts[i] = current;
            int motorSign = encoders[i].getDirection() == DcMotorSimple.Direction.FORWARD ? 1 : -1;
            // Undo SDK operational motor direction, then apply independent encoder polarity once.
            distances[i] = delta * (double) motorSign * directions[i] * scales[i];
        }
        double heading = yaw();
        double rotation = Math.atan2(Math.sin(heading - lastYaw), Math.cos(heading - lastYaw));
        double x, y;
        if (USE_TRACKING_WHEELS) {
            double[] translation = trackingMath.solve(distances, rotation);
            x = translation[0];
            y = translation[1];
        } else {
            // Wheel order FL, FR, BL, BR. The calibrated lateral multiplier corrects strafe distance.
            x = (distances[0] + distances[1] + distances[2] + distances[3]) / 4.0;
            y = (-distances[0] + distances[1] + distances[2] - distances[3]) / (4.0 * LATERAL_MULTIPLIER);
        }
        if (!Double.isFinite(x) || !Double.isFinite(y)) throw new IllegalStateException("Invalid encoder displacement");
        pose = pose.exp(new Twist(x, y, rotation));
        // Body velocity uses the same compensated observation window as the pose increment.
        state = MotionState.ofTwist(pose, new Twist(x / dt, y / dt, rotation / dt));
        totalHeading += rotation;
        lastYaw = heading;
        lastTime = now;
    }
}
