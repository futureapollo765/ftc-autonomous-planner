package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

@Autonomous(name = "FTC Planner Pedro Autonomous", group = "Planner")
public final class PlannedPedroAuto extends LinearOpMode {
    @Override public void runOpMode() {
        try (PlannerPedroRobot robot = new PlannerPedroRobot(hardwareMap, PlannedPedroRoute.startPose())) {
            Path[] paths = PlannedPedroRoute.paths();
            int[] kinds = PlannedPedroRoute.kinds();
            double[] values = PlannedPedroRoute.values();
            telemetry.addLine("Place chassis origin at the exported starting pose, then press Start.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            robot.localizer.captureBaseline();
            int pathIndex = 0;
            for (int i = 0; i < kinds.length && running(); i++) {
                if (kinds[i] == 0) {
                    Path path = paths[pathIndex++];
                    robot.follower.follow(path);
                    double started = seconds();
                    do {
                        tick(robot.follower);
                        checkTimeout(started);
                    } while (running() && (robot.follower.isBusy() || !settled(robot.follower, path.endPose())));
                    if (running()) verifyEndpoint(robot.follower, path.endPose());
                } else if (kinds[i] == 1) {
                    turn(robot, values[i]);
                } else if (kinds[i] == 2) {
                    robot.follower.hold(robot.follower.pose());
                    double until = seconds() + values[i];
                    while (running() && seconds() < until) tick(robot.follower);
                } else throw new IllegalArgumentException("Unsupported route operation");
            }
        }
    }

    private boolean running() { return opModeIsActive() && !Thread.currentThread().isInterrupted(); }

    private void tick(Follower follower) {
        if (!running()) return;
        follower.update();
        idle();
    }

    private void turn(PlannerPedroRobot robot, double angle) {
        Pose start = robot.follower.pose();
        double target = robot.localizer.totalHeading() + angle;
        double started = seconds();
        while (running()) {
            double remaining = target - robot.localizer.totalHeading();
            if (Math.abs(remaining) <= HEADING_TOLERANCE) break;
            // A bounded lookahead preserves explicit full turns despite normalized Pedro Pose headings.
            double increment = Math.copySign(Math.min(Math.abs(remaining), Math.PI / 3), remaining);
            robot.follower.hold(new Pose(start.x(), start.y(), robot.follower.pose().heading() + increment));
            tick(robot.follower);
            checkTimeout(started);
        }
        robot.follower.hold(new Pose(start.x(), start.y(), target));
        if (!running()) return;
        do {
            tick(robot.follower);
            checkTimeout(started);
        } while (running() && (robot.follower.isBusy() || !settled(robot.follower, new Pose(start.x(), start.y(), target))));
        if (running()) verifyEndpoint(robot.follower, new Pose(start.x(), start.y(), target));
    }

    private static boolean settled(Follower follower, Pose expected) {
        Pose actual = follower.pose();
        double headingError = Math.atan2(Math.sin(expected.heading() - actual.heading()), Math.cos(expected.heading() - actual.heading()));
        double angularSpeed = Math.abs(follower.twist().omega);
        double angularStoppingDistance = angularSpeed * HEADING_LINEAR_BRAKE + angularSpeed * angularSpeed * HEADING_QUADRATIC_BRAKE;
        return actual.distance(expected) <= POSITION_TOLERANCE && Math.abs(headingError) <= HEADING_TOLERANCE
                && follower.velocity().linSpeed() <= VELOCITY_TOLERANCE && angularStoppingDistance <= HEADING_TOLERANCE;
    }

    private static void verifyEndpoint(Follower follower, Pose expected) {
        Pose actual = follower.pose();
        double error = Math.atan2(Math.sin(expected.heading() - actual.heading()), Math.cos(expected.heading() - actual.heading()));
        if (actual.distance(expected) > POSITION_TOLERANCE || Math.abs(error) > HEADING_TOLERANCE) {
            throw new IllegalStateException("Pedro ended outside the configured pose tolerance");
        }
    }

    private static double seconds() { return System.nanoTime() * 1e-9; }
    private static void checkTimeout(double started) {
        if (seconds() - started > PATH_TIMEOUT_SECONDS) throw new IllegalStateException("Pedro motion timed out");
    }
}
