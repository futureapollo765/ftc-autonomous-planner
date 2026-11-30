package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.junit.Test;
import java.lang.reflect.Proxy;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import static org.junit.Assert.*;

/** Actual Pedro follower/algorithm/Mecanum path; only sensors and motor SDK endpoints are simulated. */
public class PlannerForesightNoiseTest {
    private static final double DT = .02, CAP = .20, RAW_HEADING_P = 1000.0;

    private static final class SimulatedMotor {
        double power;
        final DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower": power = (double) args[0]; return null;
                        case "setDirection": case "setZeroPowerBehavior": return null;
                        case "getPower": return power;
                        case "equals": return proxy == args[0];
                        case "hashCode": return System.identityHashCode(proxy);
                        default: throw new UnsupportedOperationException(method.getName());
                    }
                });
    }

    private static final class Motors extends HardwareMap {
        final Map<String, SimulatedMotor> simulated = new LinkedHashMap<>();
        Motors() {
            super(null, null);
            for (String name : new String[] {"frontLeft", "frontRight", "backLeft", "backRight"}) simulated.put(name, new SimulatedMotor());
        }
        @Override public <T> T get(Class<? extends T> type, String name) {
            return type.cast(simulated.get(name).device);
        }
    }

    private static final class CapturingMecanum extends Mecanum {
        final boolean actualEnvelope;
        final double cap;
        final PlannerDriveRamp ramp;
        double commandDeltaTime = DT;
        java.util.function.BooleanSupplier braking = () -> false;
        DrivePowers raw = DrivePowers.zero(), capped = DrivePowers.zero();
        CapturingMecanum(Motors motors, boolean actualEnvelope) {
            this(motors, actualEnvelope, CAP);
        }
        CapturingMecanum(Motors motors, boolean actualEnvelope, double cap) {
            this(motors, actualEnvelope, cap, null);
        }
        CapturingMecanum(Motors motors, boolean actualEnvelope, double cap, PlannerDriveRamp ramp) {
            super(motors, new MecanumConfig(c -> {
                c.frontLeftName.set("frontLeft"); c.frontRightName.set("frontRight");
                c.backLeftName.set("backLeft"); c.backRightName.set("backRight");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.powerThreshold.set(0.0);
            }));
            this.actualEnvelope = actualEnvelope;
            this.cap = cap;
            this.ramp = ramp;
        }
        @Override public double maxScaling(DrivePowers current, DrivePowers delta) {
            return actualEnvelope ? PlannerPedroRobot.limitedScaling(current, delta, cap)
                    : super.maxScaling(current, delta);
        }
        @Override public void drive(DrivePowers request, boolean manual) {
            raw = request;
            capped = ramp == null ? PlannerPedroRobot.limitedPowers(request, cap)
                    : ramp.apply(request, commandDeltaTime, cap, braking.getAsBoolean());
            super.drive(capped, manual);
        }
        void stopOwned() {
            if (ramp != null) ramp.reset();
            raw = capped = DrivePowers.zero();
            // Native Mecanum.stop zeros endpoints directly; reset owned model state explicitly.
            super.stop(true);
        }
    }

    private static final class SimulatedLocalizer implements Localizer {
        MotionState state = MotionState.ofVelocity(PlannedPedroRoute.startPose(), Velocity.zero());
        double previousNoise;
        @Override public void setPose(Pose pose) { state = state.withPose(pose); }
        @Override public MotionState state() { return state; }
        @Override public void update() { }
        @Override public void reset() { }
        void observe(double y, double noiseDegrees, double forwardSpeed) {
            observe(y, noiseDegrees, forwardSpeed, true);
        }
        void observe(double y, double noiseDegrees, double forwardSpeed, boolean differentiateNoise) {
            double angularVelocity = differentiateNoise
                    ? Math.toRadians(noiseDegrees - previousNoise) / DT : 0;
            previousNoise = noiseDegrees;
            state = MotionState.ofVelocity(
                    new Pose(0, y, Math.PI / 2 + Math.toRadians(noiseDegrees)),
                    new Velocity(0, forwardSpeed, angularVelocity));
        }
    }

    @Test public void legacyRawHeadingGainAndUnitEnvelopeReproduceAlternatingFullTurnAndNoForwardPower() {
        for (double speed : new double[] {0, 5}) {
            for (double magnitude : new double[] {.05, .10}) {
                Motors motors = new Motors();
                CapturingMecanum drive = new CapturingMecanum(motors, false);
                SimulatedLocalizer localizer = new SimulatedLocalizer();
                Follower follower = new Follower(localizer, drive,
                        new Foresight(PlannerPedroRobot.createAlgorithmConfig()));
                try {
                    follower.follow(PlannedPedroRoute.paths()[0]);
                    boolean positive = false, negative = false;
                    for (int tick = 0; tick < 8; tick++) {
                        double noise = (tick % 2 == 0 ? 1 : -1) * magnitude;
                        localizer.observe(tick * speed * DT, noise, speed);
                        follower.update(DT);
                        assertEquals(0, drive.raw.forward(), 1e-12);
                        assertEquals(1, Math.abs(drive.raw.turn()), 1e-12);
                        assertEquals(CAP, Math.abs(drive.capped.turn()), 1e-12);
                        positive |= drive.raw.turn() > 0;
                        negative |= drive.raw.turn() < 0;
                        assertWheelBounds(motors);
                    }
                    assertTrue(positive && negative);
                    System.out.printf(Locale.ROOT, "legacy speed=%.1f noise=+/-%f: forward=0 turn=+/-1, cap turn=+/-.20%n",
                            speed, magnitude);
                } finally { stop(follower, drive, motors); }
            }
        }
    }

    @Test public void guardedRealFollowerRetainsForwardPowerUnderTheSameHeadingAndAngularVelocityNoise() {
        for (double speed : new double[] {0, 5}) {
            for (double magnitude : new double[] {.05, .10}) {
                Motors motors = new Motors();
                CapturingMecanum drive = new CapturingMecanum(motors, true);
                SimulatedLocalizer localizer = new SimulatedLocalizer();
                Follower follower = guardedFollower(localizer, drive);
                try {
                    follower.follow(PlannedPedroRoute.paths()[0]);
                    double minForward = Double.POSITIVE_INFINITY, maxTurn = 0;
                    for (int tick = 0; tick < 8; tick++) {
                        double noise = (tick % 2 == 0 ? 1 : -1) * magnitude;
                        localizer.observe(tick * speed * DT, noise, speed);
                        follower.update(DT);
                        minForward = Math.min(minForward, drive.capped.forward());
                        maxTurn = Math.max(maxTurn, Math.abs(drive.capped.turn()));
                        assertTrue("Heading correction must not starve forward motion", drive.capped.forward() > 0);
                        assertTrue(Math.abs(drive.raw.turn()) <= .15 + 1e-12);
                        assertWheelBounds(motors);
                    }
                    assertTrue("Small noise must not become the full .20 turn command", maxTurn < .05);
                    System.out.printf(Locale.ROOT, "guarded speed=%.1f noise=+/-%f: minForward=%.9f maxTurn=%.9f%n",
                            speed, magnitude, minForward, maxTurn);
                } finally { stop(follower, drive, motors); }
            }
        }
    }

    @Test public void guardedRealHoldAndCurvedPathStillCommandSignedHeadingChanges() {
        for (double sign : new double[] {-1, 1}) {
            Motors motors = new Motors();
            CapturingMecanum drive = new CapturingMecanum(motors, true);
            SimulatedLocalizer localizer = new SimulatedLocalizer();
            localizer.state = MotionState.ofVelocity(Pose.zero(), Velocity.zero());
            Follower follower = guardedFollower(localizer, drive);
            try {
                follower.hold(new Pose(0, 0, sign * Math.PI / 2));
                follower.update(DT);
                assertTrue(sign * drive.raw.turn() > 0);
                assertTrue(Math.abs(drive.raw.turn()) <= .15 + 1e-12);
                assertWheelBounds(motors);
            } finally { stop(follower, drive, motors); }
        }

        Motors motors = new Motors();
        CapturingMecanum drive = new CapturingMecanum(motors, true);
        SimulatedLocalizer localizer = new SimulatedLocalizer();
        localizer.state = MotionState.ofVelocity(new Pose(12, 42, Math.PI / 2), Velocity.zero());
        Follower follower = guardedFollower(localizer, drive);
        Path curve = new AtomicPath(new BezierCurve(
                Vector2D.cartesian(0, 36), Vector2D.cartesian(0, 44),
                Vector2D.cartesian(24, 44), Vector2D.cartesian(24, 36)))
                .linear(Math.PI / 2, Math.PI);
        try {
            follower.follow(curve);
            follower.update(DT);
            assertTrue("The exported curve still requests CCW heading change", drive.raw.turn() > 0);
            assertTrue(Math.abs(drive.raw.turn()) <= .15 + 1e-12);
            assertWheelBounds(motors);
        } finally { stop(follower, drive, motors); }
    }

    @Test public void finalSegmentTransitionDiagnosticReturnsEndpointWhileFollowerStillReportsFollowing() {
        Motors motors = new Motors();
        CapturingMecanum drive = new CapturingMecanum(motors, true);
        SimulatedLocalizer localizer = new SimulatedLocalizer();
        localizer.state = MotionState.ofVelocity(new Pose(0, 1, Math.PI / 2), Velocity.zero());
        Follower follower = guardedFollower(localizer, drive);
        Path path = new AtomicPath(new Line(Vector2D.cartesian(0, 0), Vector2D.cartesian(0, 1)))
                .constant(Math.PI / 2);
        try {
            follower.follow(path);
            boolean gap = false;
            for (int tick = 0; tick < 10; tick++) {
                follower.update(DT);
                if (follower.following() && follower.currentSegment() == null) {
                    gap = true;
                    assertEquals(Math.PI / 2, PlannedPedroAuto.diagnosticTargetHeading(follower, -1), 1e-12);
                    break;
                }
            }
            assertTrue("Exercise the real FOLLOW state after its last segment is consumed", gap);
        } finally { stop(follower, drive, motors); }
    }

    /** Sensor-only replay: no plant motion is invented to make a stalled robot progress. */
    @Test public void stationaryStartupTraceUsesRealFollowerAcrossPowerCapsAndSensorPerturbations() {
        for (double cap : new double[] {.20, 1.0}) {
            for (double displacement : new double[] {0, .01, .1, 1}) {
                for (double magnitude : new double[] {0, .05, .10}) {
                    for (boolean noisyOmega : new boolean[] {false, true}) {
                        if (magnitude == 0 && noisyOmega) continue;
                        Motors motors = new Motors();
                        CapturingMecanum drive = new CapturingMecanum(motors, true, cap);
                        SimulatedLocalizer localizer = new SimulatedLocalizer();
                        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
                        PlannerPedroRobot.stabilizeHeading(config, RAW_HEADING_P);
                        // Preserve the native measured-speed gate for this diagnostic baseline.
                        config.maxAccelerationConstraint.set(25.0);
                        Foresight algorithm = new Foresight(config);
                        Follower follower = new Follower(localizer, drive, algorithm);
                        try {
                            follower.follow(PlannedPedroRoute.paths()[0]);
                            double firstForward = 0, maximumForward = 0, firstVelocity = 0;
                            for (int tick = 0; tick < 100; tick++) {
                                double noise = (tick % 2 == 0 ? 1 : -1) * magnitude;
                                localizer.observe(displacement, noise, 0, noisyOmega);
                                follower.update(DT);
                                if (tick == 0) {
                                    firstForward = drive.raw.forward();
                                    firstVelocity = algorithm.targetVelocity();
                                }
                                maximumForward = Math.max(maximumForward, drive.raw.forward());
                                assertEquals("Native acceleration gate repeatedly uses measured zero velocity",
                                        .5, algorithm.targetVelocity(), 1e-12);
                                assertTrue("Elapsed frames alone never build useful startup demand",
                                        drive.raw.forward() < .015);
                                for (SimulatedMotor motor : motors.simulated.values()) {
                                    assertTrue(Double.isFinite(motor.power));
                                    assertTrue(Math.abs(motor.power) <= cap + 1e-12);
                                }
                                if (displacement == 0 && magnitude == 0
                                        && (tick < 3 || tick == 9 || tick == 24 || tick == 49 || tick == 99)) {
                                    System.out.printf(Locale.ROOT,
                                            "startup frame=%d cap=%.2f targetV=%.12f requested=(%.12f,%.12f,%.12f) "
                                                    + "capped=(%.12f,%.12f,%.12f) wheels=%s completion=%.12f%n",
                                            tick, cap, algorithm.targetVelocity(), drive.raw.forward(),
                                            drive.raw.strafe(), drive.raw.turn(), drive.capped.forward(),
                                            drive.capped.strafe(), drive.capped.turn(), wheelString(motors),
                                            algorithm.parametricCompletion());
                                }
                            }
                            System.out.printf(Locale.ROOT,
                                    "startup summary cap=%.2f displacement=%.2f noise=+/-%f noisyOmega=%s "
                                            + "firstV=%.12f lastV=%.12f firstForward=%.12f maxForward=%.12f "
                                            + "lastRequested=(%.12f,%.12f,%.12f) lastCapped=(%.12f,%.12f,%.12f) "
                                            + "lastWheels=%s completion=%.12f remaining=%.12f%n",
                                    cap, displacement, magnitude, noisyOmega, firstVelocity, algorithm.targetVelocity(),
                                    firstForward, maximumForward, drive.raw.forward(), drive.raw.strafe(), drive.raw.turn(),
                                    drive.capped.forward(), drive.capped.strafe(), drive.capped.turn(), wheelString(motors),
                                    algorithm.parametricCompletion(), algorithm.remainingDistance());
                        } finally { stop(follower, drive, motors); }
                    }
                }
            }
        }
    }

    @Test public void correctedStationaryStartupBuildsUsefulDemandWithoutAnyEncoderMovement() {
        for (double cap : new double[] {.20, 1.0}) {
            for (double displacement : new double[] {0, .01, .1, 1}) {
                for (double magnitude : new double[] {0, .05, .10}) {
                    for (boolean noisyOmega : new boolean[] {false, true}) {
                        if (magnitude == 0 && noisyOmega) continue;
                        Motors motors = new Motors();
                        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
                        CapturingMecanum drive = new CapturingMecanum(motors, true, cap, ramp);
                        SimulatedLocalizer localizer = new SimulatedLocalizer();
                        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
                        PlannerPedroRobot.stabilizeHeading(config, RAW_HEADING_P);
                        PlannerPedroRobot.applyAutonomousMotionPolicy(config);
                        Foresight algorithm = new Foresight(config);
                        drive.braking = algorithm::isBraking;
                        Follower follower = new Follower(localizer, drive, algorithm);
                        try {
                            follower.follow(PlannedPedroRoute.paths()[0]);
                            double firstForward = 0, previousForward = -1;
                            for (int tick = 0; tick < 100; tick++) {
                                double noise = (tick % 2 == 0 ? 1 : -1) * magnitude;
                                localizer.observe(displacement, noise, 0, noisyOmega);
                                drive.commandDeltaTime = tick == 0 ? 0 : DT;
                                follower.update(DT);
                                if (tick == 0) firstForward = drive.capped.forward();
                                assertEquals("Real path target is no longer pinned to measured speed + a*dt",
                                        30, algorithm.targetVelocity(), 1e-12);
                                assertTrue("Heading correction remains bounded", Math.abs(drive.raw.turn()) <= .15);
                                for (SimulatedMotor motor : motors.simulated.values()) {
                                    assertTrue(Double.isFinite(motor.power));
                                    assertTrue(Math.abs(motor.power) <= cap + 1e-12);
                                }
                                if (magnitude == 0) {
                                    assertTrue("Stationary startup command must accumulate over time",
                                            drive.capped.forward() + 1e-12 >= previousForward);
                                    previousForward = drive.capped.forward();
                                }
                                if (displacement == 0 && magnitude == 0
                                        && (tick == 0 || tick == 9 || tick == 49 || tick == 99)) {
                                    System.out.printf(Locale.ROOT,
                                            "corrected frame=%d cap=%.2f targetV=%.12f requested=(%.12f,%.12f,%.12f) "
                                                    + "applied=(%.12f,%.12f,%.12f) budget=%.12f wheels=%s%n",
                                            tick, cap, algorithm.targetVelocity(), drive.raw.forward(),
                                            drive.raw.strafe(), drive.raw.turn(), drive.capped.forward(),
                                            drive.capped.strafe(), drive.capped.turn(), ramp.translationBudget(),
                                            wheelString(motors));
                                }
                            }
                            assertEquals("INIT/wait time cannot precharge startup output", 0, firstForward, 0);
                            assertTrue("Demand grows despite exactly zero measured forward speed",
                                    drive.capped.forward() > (cap < 1 ? .16 : .70));
                            if (magnitude == 0) {
                                double expected = Math.min(cap, 30 * PlannedPedroConfig.COAST_FEEDFORWARD);
                                assertEquals(expected, drive.raw.forward(), 1e-12);
                                assertEquals(expected, drive.capped.forward(), 1e-12);
                                for (SimulatedMotor motor : motors.simulated.values()) {
                                    assertEquals(expected, motor.power, 1e-12);
                                }
                            }
                            System.out.printf(Locale.ROOT,
                                    "corrected summary cap=%.2f displacement=%.2f noise=+/-%f noisyOmega=%s "
                                            + "targetV=%.12f finalForward=%.12f finalWheels=%s%n",
                                    cap, displacement, magnitude, noisyOmega, algorithm.targetVelocity(),
                                    drive.capped.forward(), wheelString(motors));
                        } finally { stop(follower, drive, motors); }
                    }
                }
            }
        }
    }

    @Test public void autonomousStartupPolicyPreservesVelocityDecelerationAndTuning() {
        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
        Object coast = config.coast.get(), brake = config.brake.get();
        Object heading = config.headingFeedback.get();
        double velocity = config.maxVelocityConstraint.get();
        double deceleration = config.maxDecelerationConstraint.get();
        double positionTolerance = config.translationalConstraint.get();
        PlannerPedroRobot.applyAutonomousMotionPolicy(config);
        assertEquals(ForesightConfig.Constraint.NONE, config.maxAccelerationConstraint.get(), 0);
        assertEquals(velocity, config.maxVelocityConstraint.get(), 0);
        assertEquals(deceleration, config.maxDecelerationConstraint.get(), 0);
        assertEquals(positionTolerance, config.translationalConstraint.get(), 0);
        assertSame(coast, config.coast.get());
        assertSame(brake, config.brake.get());
        assertSame(heading, config.headingFeedback.get());
        assertEquals("Raw factory remains a faithful source-tuning representation", 25,
                PlannerPedroRobot.createAlgorithmConfig().maxAccelerationConstraint.get(), 0);
    }

    @Test public void tangentialSpeedDiagnosticIsSafeBeforeFirstCalculationAndUsesLiveVelocityAfterward() {
        Motors motors = new Motors();
        CapturingMecanum drive = new CapturingMecanum(motors, true);
        SimulatedLocalizer localizer = new SimulatedLocalizer();
        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
        PlannerPedroRobot.stabilizeHeading(config, RAW_HEADING_P);
        PlannerPedroRobot.applyAutonomousMotionPolicy(config);
        Foresight algorithm = new Foresight(config);
        Follower follower = new Follower(localizer, drive, algorithm);
        try {
            assertNull("A fresh Foresight has not selected a tangent", algorithm.closestTangent());
            assertEquals(0, PlannerPedroRobot.measuredTangentialSpeed(algorithm, follower), 0);
            follower.follow(PlannedPedroRoute.paths()[0]);
            assertEquals(0, PlannerPedroRobot.measuredTangentialSpeed(algorithm, follower), 0);
            localizer.observe(0, 0, 5, false);
            follower.update(DT);
            assertEquals(5, PlannerPedroRobot.measuredTangentialSpeed(algorithm, follower), 1e-12);
        } finally { stop(follower, drive, motors); }
    }

    @Test public void fullPowerRequestReachesAllFourActualMotorEndpointsAfterStartupRampAndStopsImmediately() {
        Motors motors = new Motors();
        PlannerDriveRamp ramp = new PlannerDriveRamp(1.0);
        CapturingMecanum drive = new CapturingMecanum(motors, true, 1.0, ramp);
        DrivePowers request = new DrivePowers(1, 0, 0);
        try {
            drive.commandDeltaTime = 0;
            drive.drive(request, false);
            for (SimulatedMotor motor : motors.simulated.values()) assertEquals(0, motor.power, 0);
            drive.commandDeltaTime = .01;
            for (int frame = 1; frame <= 100; frame++) {
                drive.drive(request, false);
                for (SimulatedMotor motor : motors.simulated.values()) {
                    assertEquals("Actual Mecanum output follows the startup envelope",
                            frame / 100.0, motor.power, 1e-12);
                }
            }
            for (SimulatedMotor motor : motors.simulated.values()) assertEquals(1, motor.power, 1e-12);
            drive.stopOwned();
            for (SimulatedMotor motor : motors.simulated.values()) assertEquals(0, motor.power, 0);
            assertEquals(0, ramp.translationBudget(), 0);
        } finally { drive.stopOwned(); }
    }

    private static String wheelString(Motors motors) {
        StringBuilder result = new StringBuilder("[");
        for (SimulatedMotor motor : motors.simulated.values()) {
            if (result.length() > 1) result.append(',');
            result.append(String.format(Locale.ROOT, "%.12f", motor.power));
        }
        return result.append(']').toString();
    }

    private static Follower guardedFollower(SimulatedLocalizer localizer, CapturingMecanum drive) {
        ForesightConfig config = PlannerPedroRobot.createAlgorithmConfig();
        PlannerPedroRobot.stabilizeHeading(config, RAW_HEADING_P);
        PlannerPedroRobot.applyAutonomousMotionPolicy(config);
        return new Follower(localizer, drive, new Foresight(config));
    }

    private static void assertWheelBounds(Motors motors) {
        for (SimulatedMotor motor : motors.simulated.values()) {
            assertTrue(Double.isFinite(motor.power));
            assertTrue(Math.abs(motor.power) <= CAP + 1e-12);
        }
    }

    private static void stop(Follower follower, CapturingMecanum drive, Motors motors) {
        // Match production cleanup: stop follower, reset the owned ramp, then zero endpoints.
        try { follower.stop(); }
        finally { drive.stopOwned(); }
        for (SimulatedMotor motor : motors.simulated.values()) assertEquals(0, motor.power, 0);
    }
}
