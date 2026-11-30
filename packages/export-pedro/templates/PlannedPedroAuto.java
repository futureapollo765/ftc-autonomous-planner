package org.firstinspires.ftc.teamcode.ftcplan;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.concurrent.CancellationException;
import java.io.IOException;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/** Runs the exported centered-field route; hardware/tuning setup is in INTEGRATION.md. */
@Autonomous(name = "FTC Planner Pedro Autonomous", group = "Planner")
public final class PlannedPedroAuto extends LinearOpMode {
    private PlannerPedroRobot robot;
    private PlannedDevices devices;
    private String phase = "INIT", error = "", operation = "Not started";
    private long lastTelemetry;
    private PlannerControlTrace trace;
    private double timeoutSeconds, positionTolerance, headingTolerance, velocityTolerance;
    private double headingLinearBrake, headingQuadraticBrake;
    private double targetHeadingRadians;

    @Override public void runOpMode() throws InterruptedException {
        Throwable primary = null;
        try {
            runRoute();
        } catch (RuntimeException | Error | InterruptedException failure) {
            primary = failure;
            throw failure;
        } finally {
            closeHardware(primary);
            if (trace != null && trace.count() > 0) {
                try {
                    trace.save(AppUtil.ROBOT_DATA_DIR);
                } catch (IOException | SecurityException failure) {
                    RobotLog.ee("PlannedPedroAuto", failure, "Could not save the local control trace");
                }
            }
        }
    }

    private void runRoute() throws InterruptedException {
        Path[] paths = null;
        int[] kinds = null;
        double[] values = null;
        String[] deviceIds = null, commands = null;
        boolean[] reversalStops = null;
        PlannedPedroRoute.Marker[][] markers = null;
        try {
            telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
            telemetry.setMsTransmissionInterval(100);
            try {
                PlannedPedroConfig.validate();
                trace = new PlannerControlTrace(4096);
                timeoutSeconds = PATH_TIMEOUT_SECONDS;
                positionTolerance = POSITION_TOLERANCE;
                headingTolerance = HEADING_TOLERANCE;
                velocityTolerance = VELOCITY_TOLERANCE;
                targetHeadingRadians = PlannedPedroRoute.startPose().heading();
                robot = new PlannerPedroRobot(hardwareMap, PlannedPedroRoute.startPose());
                headingLinearBrake = robot.headingLinearBrake();
                headingQuadraticBrake = robot.headingQuadraticBrake();
                devices = new PlannedDevices(hardwareMap);
                paths = PlannedPedroRoute.paths(/* route speed constraint */);
                kinds = PlannedPedroRoute.kinds();
                values = PlannedPedroRoute.values();
                deviceIds = PlannedPedroRoute.deviceIds();
                commands = PlannedPedroRoute.commands();
                reversalStops = PlannedPedroRoute.reversalStops();
                markers = PlannedPedroRoute.markers();
                validateExport(paths, kinds, values, deviceIds, commands, markers, reversalStops);
                phase = "READY";
            } catch (RuntimeException failure) {
                if (isStopSignal(failure)) throw failure;
                reportFailure(failure);
                closeHardware(failure);
                publishTelemetry(true);
            }

            // Observe START even after an initialization failure. Do not return prematurely
            // and hide the actual hardware/calibration error behind the SDK start warning.
            while (true) {
                throwIfStopped();
                if (isStarted()) break;
                publishTelemetry(true);
                sleep(100);
            }
            throwIfStopped();
            waitForStart();
            throwIfStopped();
            if (!error.isEmpty()) {
                phase = "START BLOCKED: STOP, correct settings, INIT";
                while (running()) {
                    publishTelemetry(false);
                    sleep(50);
                }
                return;
            }

            phase = "RUNNING";
            if (!running()) return;
            devices.start();
            robot.localizer.captureBaseline();
            int pathIndex = 0;
            Pose reversalHold = null;
            for (int i = 0; i < kinds.length && running(); i++) {
                operation = "Operation " + (i + 1) + " / " + kinds.length;
                trace.operation(i, reversalHold != null ? pathIndex - 1 : -1);
                if (kinds[i] == 0) {
                    Path path = paths[pathIndex];
                    if (reversalHold != null) {
                        confirmReversalHold(reversalHold);
                        reversalHold = null;
                    }
                    trace.operation(i, pathIndex);
                    boolean reversal = reversalStops[pathIndex];
                    PlannedPedroRoute.MarkerCursor cursor =
                            new PlannedPedroRoute.MarkerCursor(path, markers[pathIndex++], reversal);
                    if (!running()) break;
                    robot.beginPath(); // Holding a pose during a previous wait cannot precharge the next path.
                    robot.follower.follow(path);
                    double started = seconds();
                    cursor.advance(0, 0, this::running,
                            marker -> devices.apply(marker.deviceId, marker.command, marker.value));
                    int settledObservations = 0;
                    do {
                        long previousObservation = robot.localizer.observationSequence();
                        tick(robot.follower);
                        if (!running()) break;
                        checkTimeout(started);
                        cursor.advance(robot.follower.pathIndex(), robot.follower.parametricCompletion(),
                                this::running, marker -> devices.apply(marker.deviceId, marker.command, marker.value));
                        settledObservations = countSettled(path.endPose(), settledObservations, previousObservation, reversal);
                    } while (running() && settledObservations < (reversal ? 2 : 1));
                    if (running()) {
                        verifyEndpoint(robot.follower, path.endPose());
                        if (reversal) cursor.releaseEndpoint(this::running,
                                marker -> devices.apply(marker.deviceId, marker.command, marker.value));
                        if (reversal && i + 1 < kinds.length && kinds[i + 1] != 0) reversalHold = path.endPose();
                    }
                } else if (kinds[i] == 1) {
                    reversalHold = null;
                    turn(values[i]);
                } else if (kinds[i] == 2) {
                    if (!running()) break;
                    Pose held = reversalHold != null ? reversalHold : robot.follower.pose();
                    targetHeadingRadians = held.heading();
                    robot.follower.hold(held);
                    double until = seconds() + values[i];
                    while (running() && seconds() < until) tick(robot.follower);
                } else if (kinds[i] == 3) {
                    if (running()) devices.apply(deviceIds[i], commands[i], values[i]);
                }
            }
            if (running()) {
                phase = "COMPLETE";
                operation = "Exported route finished";
                publishTelemetry(true);
            }
        } catch (RuntimeException failure) {
            if (isStopSignal(failure)) throw failure;
            reportFailure(failure);
            closeHardware(failure); // Stop before telemetry or waiting to inspect a fault.
            publishTelemetry(true);
            while (running()) {
                publishTelemetry(false);
                sleep(50);
            }
        }
    }

    private void throwIfStopped() throws InterruptedException {
        if (isStopRequested() || Thread.currentThread().isInterrupted()) {
            throw new InterruptedException("Planner autonomous stopped");
        }
    }

    private boolean running() {
        return opModeIsActive() && !isStopRequested() && !Thread.currentThread().isInterrupted();
    }

    private void tick(Follower follower) {
        if (!running()) return;
        long loopStart = System.nanoTime();
        Follower.Mode previousMode = follower.mode();
        follower.update();
        if (!running()) return;
        robot.captureTrace(trace, loopStart, previousMode);
        targetHeadingRadians = diagnosticTargetHeading(follower, targetHeadingRadians);
        publishTelemetry(false);
        sleep(10);
    }

    static double diagnosticTargetHeading(Follower follower, double heldHeading) {
        if (!follower.following()) return heldHeading;
        PathSegment segment = follower.currentSegment();
        if (segment != null) return segment.heading(follower.parametricCompletion());
        // The tracker can empty one update before Follower switches FOLLOW to HOLD.
        Path path = follower.currentPath();
        return path == null ? heldHeading : path.endPose().heading();
    }

    private void turn(double angle) {
        Pose start = robot.follower.pose();
        double target = robot.localizer.totalHeading() + angle;
        double started = seconds();
        while (running()) {
            double remaining = target - robot.localizer.totalHeading();
            if (Math.abs(remaining) <= headingTolerance) break;
            // Bounded lookahead preserves explicit direction/full turns despite wrapped Pose headings.
            double increment = Math.copySign(Math.min(Math.abs(remaining), Math.PI / 3), remaining);
            targetHeadingRadians = robot.follower.pose().heading() + increment;
            robot.follower.hold(new Pose(start.x(), start.y(), targetHeadingRadians));
            tick(robot.follower);
            if (running()) checkTimeout(started);
        }
        if (!running()) return; // Never issue a new hold after STOP.
        Pose end = new Pose(start.x(), start.y(), target);
        targetHeadingRadians = target;
        robot.follower.hold(end);
        do {
            tick(robot.follower);
            if (running()) checkTimeout(started);
        } while (running() && (robot.follower.isBusy() || !settled(robot.follower, end)));
        if (running()) verifyEndpoint(robot.follower, end);
    }

    // One quantized zero or repeated IMU poll cannot release a reversal.
    private int countSettled(Pose endpoint, int count, long previousObservation, boolean requireFresh) {
        if (robot.follower.isBusy() || !settled(robot.follower, endpoint)) return 0;
        return !requireFresh || robot.localizer.observationSequence() != previousObservation ? count + 1 : count;
    }

    private void confirmReversalHold(Pose endpoint) {
        // A mechanism or dwell between the two paths can move the robot after its original arrival.
        if (!running()) return;
        targetHeadingRadians = endpoint.heading();
        robot.follower.hold(endpoint);
        double started = seconds();
        int count = 0;
        while (running() && count < 2) {
            long previousObservation = robot.localizer.observationSequence();
            tick(robot.follower);
            if (!running()) return;
            checkTimeout(started);
            count = countSettled(endpoint, count, previousObservation, true);
        }
    }

    private boolean settled(Follower follower, Pose expected) {
        Pose actual = follower.pose();
        double headingError = Math.atan2(Math.sin(expected.heading() - actual.heading()),
                Math.cos(expected.heading() - actual.heading()));
        return actual.distance(expected) <= positionTolerance && Math.abs(headingError) <= headingTolerance
                && follower.velocity().linSpeed() <= velocityTolerance
                && PlannerHeadingSettling.isSettled(follower.twist().omega,
                        headingLinearBrake, headingQuadraticBrake, headingTolerance);
    }

    private void verifyEndpoint(Follower follower, Pose expected) {
        Pose actual = follower.pose();
        double headingError = Math.atan2(Math.sin(expected.heading() - actual.heading()),
                Math.cos(expected.heading() - actual.heading()));
        if (actual.distance(expected) > positionTolerance || Math.abs(headingError) > headingTolerance) {
            throw new IllegalStateException("Pedro ended outside the configured pose tolerance");
        }
    }

    private static void validateExport(Path[] paths, int[] kinds, double[] values,
                                       String[] ids, String[] commands, PlannedPedroRoute.Marker[][] markers,
                                       boolean[] reversalStops) {
        if (paths == null || kinds == null || values == null || ids == null || commands == null
                || markers == null || reversalStops == null || reversalStops.length != paths.length
                || values.length != kinds.length || ids.length != kinds.length
                || commands.length != kinds.length || markers.length != paths.length) {
            throw new IllegalArgumentException("Exported route arrays do not match");
        }
        int count = 0;
        for (int i = 0; i < kinds.length; i++) {
            if (kinds[i] < 0 || kinds[i] > 3 || !Double.isFinite(values[i])
                    || (kinds[i] == 2 && values[i] < 0)) {
                throw new IllegalArgumentException("Invalid exported route operation " + i);
            }
            if (kinds[i] == 0) count++;
        }
        if (count != paths.length) throw new IllegalArgumentException("Exported path count does not match operations");
    }

    private void reportFailure(RuntimeException failure) {
        phase = "ERROR: STOP, fix, INIT";
        error = failure.getClass().getSimpleName() + ": " + failure.getMessage();
        RobotLog.ee("PlannedPedroAuto", failure, error);
    }

    private void closeHardware(Throwable original) {
        RuntimeException failure = null;
        try {
            if (robot != null) robot.close();
        } catch (RuntimeException cleanup) {
            failure = cleanup;
        } finally {
            robot = null;
            try {
                if (devices != null) devices.close();
            } catch (RuntimeException cleanup) {
                if (failure == null) failure = cleanup;
                else if (isStopSignal(cleanup) && !isStopSignal(failure)) {
                    cleanup.addSuppressed(failure);
                    failure = cleanup;
                } else if (failure != cleanup) failure.addSuppressed(cleanup);
            } finally {
                devices = null;
            }
        }
        if (failure != null) {
            RobotLog.ee("PlannedPedroAuto", failure, "Cleanup failed; use physical power switch");
            if (original == null) throw failure;
            if (isStopSignal(failure) && !isStopSignal(original)) {
                failure.addSuppressed(original);
                throw failure;
            }
            if (original != failure) original.addSuppressed(failure);
            error += "; output cleanup failed: " + failure.getMessage();
        }
    }

    private void publishTelemetry(boolean force) {
        long now = System.nanoTime();
        if (!force && now - lastTelemetry < 100_000_000L) return;
        lastTelemetry = now;
        telemetry.addData("Planner phase", phase);
        telemetry.addData("Error / action", error);
        telemetry.addData("Operation", operation);
        telemetry.addData("Drive names (STOP/INIT applies)", java.util.Arrays.toString(MOTOR_NAMES));
        telemetry.addData("Wheel power cap", MAX_DRIVE_POWER);
        telemetry.addData("Localization settings (STOP/INIT applies)", USE_TRACKING_WHEELS ? "Tracking wheels + IMU" : "Drive encoders + IMU (wheel slip causes drift)");
        telemetry.addData("IMU settings (STOP/INIT applies)", IMU_USE_ARBITRARY_ORIENTATION
                ? "Intrinsic ZYX degrees " + IMU_ROTATION_Z_DEGREES + " / "
                    + IMU_ROTATION_Y_DEGREES + " / " + IMU_ROTATION_X_DEGREES
                : LOGO_FACING + " / " + USB_FACING);
        telemetry.addData("IMU mounting confirmed", IMU_ORIENTATION_CONFIRMED);
        telemetry.addData("Pedro tuning", robot == null ? "Not initialized"
                : robot.calibrationStatus());
        Pose start = PlannedPedroRoute.startPose();
        telemetry.addData("Start placement", "Centered field (%.2f, %.2f) in, heading %.2f deg from +X",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        if (robot != null) {
            Pose pose = robot.follower.pose();
            telemetry.addData("Pose X/Y/heading", "%.2f / %.2f / %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            PlannerHeadingControl heading = robot.headingControl();
            telemetry.addData("Selected / effective heading kP", "%.6f / %.6f",
                    heading.requestedP(), heading.effectiveP());
            telemetry.addData("Heading deadband deg / feedback power limit", "%.3f / %.3f",
                    heading.deadbandDegrees(), heading.maxFeedback());
            telemetry.addData("Current / path-or-hold target heading deg", "%.3f / %.3f",
                    Math.toDegrees(pose.heading()), Math.toDegrees(targetHeadingRadians));
            double headingError = Math.atan2(Math.sin(targetHeadingRadians - pose.heading()),
                    Math.cos(targetHeadingRadians - pose.heading()));
            telemetry.addData("Target heading error deg", Math.toDegrees(headingError));
            telemetry.addData("Foresight heading error deg",
                    Math.toDegrees(robot.followerHeadingError()));
            telemetry.addData("Angular velocity deg/s", Math.toDegrees(robot.follower.twist().omega));
            telemetry.addData("Target / measured tangent speed in/s", "%.3f / %.3f",
                    robot.targetSpeed(), robot.measuredTangentialSpeed());
            telemetry.addData("Route speed limit in/s / selected coast kV", "%.3f / %.6f",
                    robot.velocityLimit(), robot.coastKV());
            telemetry.addData("Path speed fraction / acceleration in/s²", "%.2f / %.2f",
                    robot.pathSpeedFraction(), robot.accelerationLimit());
            telemetry.addData("Extra bench power ramp", robot.usesStartupPowerRamp());
            telemetry.addData("Braking", robot.isBraking());
            DrivePowers requested = robot.requestedDrivePowers();
            DrivePowers applied = robot.appliedDrivePowers();
            telemetry.addData("Requested forward / left / CCW", "%.4f / %.4f / %.4f",
                    requested.forward(), requested.strafe(), requested.turn());
            telemetry.addData("Applied forward / left / CCW", "%.4f / %.4f / %.4f",
                    applied.forward(), applied.strafe(), applied.turn());
            double[] wheelPowers = robot.commandedWheelPowers();
            String[] positions = {"Front left", "Front right", "Back left", "Back right"};
            double peakPower = 0;
            for (int i = 0; i < positions.length; i++) {
                telemetry.addData(positions[i] + " commanded power", wheelPowers[i]);
                peakPower = Math.max(peakPower, Math.abs(wheelPowers[i]));
            }
            telemetry.addData("Peak motor command / permitted cap", "%.4f / %.4f", peakPower, MAX_DRIVE_POWER);
            if ("RUNNING".equals(phase)) {
                telemetry.addData("Loop interval / sensor reads (ms)", "%.2f / %.2f",
                        trace.intervalMillis(), robot.localizer.sensorReadNanos() * 1e-6);
                telemetry.addData("Follower mode / busy / segment / progress", "%s / %s / %d / %.3f",
                        robot.follower.mode(), robot.follower.isBusy(), robot.follower.pathIndex(),
                        robot.follower.parametricCompletion());
            }
        }
        telemetry.update();
    }

    private static boolean isStopSignal(Throwable error) {
        return error instanceof OpModeManagerImpl.ForceStopException || error instanceof CancellationException
                || error instanceof InterruptedException;
    }

    private static double seconds() { return System.nanoTime() * 1e-9; }

    private void checkTimeout(double started) {
        if (seconds() - started > timeoutSeconds) throw new IllegalStateException("Pedro motion timed out");
    }
}
