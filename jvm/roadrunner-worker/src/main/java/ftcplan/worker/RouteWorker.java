package ftcplan.worker;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.NullAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TimeTurn;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Vector2d;
import com.google.gson.Gson;
import com.google.gson.Strictness;
import com.google.gson.GsonBuilder;

import java.io.InputStreamReader;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

public final class RouteWorker {
    private static final Gson JSON = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    private static final String GENERATED_CLASS = "org.firstinspires.ftc.teamcode.ftcplan.PlannedRoute";
    private static final double SAMPLE_INTERVAL_SECONDS = 0.025;
    private static final int TARGET_MAX_SAMPLES = 10_000;
    private static final double PARITY_EPSILON = 1e-9;

    private RouteWorker() {}

    private record Request(String projectRevision, String configurationRevision, Motion motion) {}

    private record Motion(Pose start, Constraints constraints, List<Operation> operations) {}

    private record Pose(Double x, Double y, Double heading) {
        Pose2d toRoadRunner() {
            return new Pose2d(finite(x, "start.x"), finite(y, "start.y"), finite(heading, "start.heading"));
        }
    }

    private record Constraints(Double maxWheelVel, Double minProfileAccel, Double maxProfileAccel,
                               Double maxAngVel, Double maxAngAccel, Double effectiveTrackWidth,
                               Double lateralMultiplier) {}

    private record Operation(String type, Double x, Double y, Double tangent, Double startTangent,
                             Double endTangent, Double angle, Double seconds, String deviceId, String command, Double value) {
        Vector2d position() {
            return new Vector2d(finite(x, "target x"), finite(y, "target y"));
        }
    }

    private record Sample(double time, double x, double y, double heading) {}
    private record Phase(String type, double startTime, double endTime) {}
    private record DeviceEvent(double time, String deviceId, String command, Double value) {}

    private record Preview(String projectRevision, String configurationRevision, double duration,
                           List<Sample> samples, List<Phase> phases, List<DeviceEvent> deviceEvents) {}

    private record Parity(int samples, int phases, int deviceEvents, double duration, double maximumTimeError,
                          double maximumPositionError, double maximumHeadingError) {}
    private record Generated(Action action, List<Device> callbacks) {}

    /**
     * The factories preserve Road Runner's profiles in the action tree. The worker samples those
     * profiles directly so preview timing does not depend on the system clock or FTC hardware.
     */
    private interface ProfileAction extends Action {
        String type();
        double duration();

        Pose2d sample(double time, Pose2d previousPose);

        default double heading(double time, double previousHeading, Pose2d pose) {
            return previousHeading + pose.heading.minus(Rotation2d.exp(previousHeading));
        }

        @Override
        default boolean run(TelemetryPacket packet) {
            throw new UnsupportedOperationException("Desktop profile actions can only be sampled");
        }
    }

    private record Follow(TimeTrajectory trajectory) implements ProfileAction {
        @Override
        public String type() {
            return "trajectory";
        }

        @Override
        public double duration() {
            return trajectory.duration;
        }

        @Override
        public Pose2d sample(double time, Pose2d previousPose) {
            return trajectory.get(time).value();
        }
    }

    private record Turn(TimeTurn turn) implements ProfileAction {
        @Override
        public String type() {
            return "turn";
        }

        @Override
        public double duration() {
            return turn.duration;
        }

        @Override
        public Pose2d sample(double time, Pose2d previousPose) {
            return turn.get(time).value();
        }

        @Override
        public double heading(double time, double previousHeading, Pose2d pose) {
            return previousHeading + Math.copySign(turn.profile.get(time).value(), turn.angle);
        }
    }

    private record Wait(double duration) implements ProfileAction {
        @Override
        public String type() {
            return "wait";
        }

        @Override
        public Pose2d sample(double time, Pose2d previousPose) {
            return previousPose;
        }
    }

    private record Device(String deviceId, String command, Double value) implements ProfileAction {
        Device {
            if (deviceId == null || deviceId.trim().isEmpty()) throw new IllegalArgumentException("Missing device ID");
            if (command == null || !List.of("power", "velocity", "position", "stop").contains(command)) throw new IllegalArgumentException("Unsupported device command");
            value = "stop".equals(command) ? null : finite(value, "device command value");
        }

        @Override public String type() { return "device"; }
        @Override public double duration() { return 0; }
        @Override public Pose2d sample(double time, Pose2d previousPose) { return previousPose; }
    }

    public static void main(String[] args) {
        try {
            if (args.length > 1 || (args.length == 1 && !args[0].equals("verify"))) {
                throw new IllegalArgumentException("Expected no arguments or verify");
            }
            Request request = JSON.fromJson(new InputStreamReader(System.in, StandardCharsets.UTF_8), Request.class);
            if (request == null || request.motion == null || request.motion.start == null
                    || request.motion.constraints == null || request.motion.operations == null) {
                throw new IllegalArgumentException("A start pose, constraints and operations are required");
            }
            if (request.projectRevision == null || request.configurationRevision == null) {
                throw new IllegalArgumentException("Project and configuration revisions are required");
            }
            Motion motion = request.motion;
            Pose2d start = motion.start.toRoadRunner();
            Action action = appendOperations(builder(start, motion.constraints), motion.operations).build();
            Preview preview = sample(request, start, action);
            if (args.length == 0) {
                System.out.println(JSON.toJson(preview));
            } else {
                Generated generated = buildGeneratedRoute(start, motion.constraints);
                System.out.println(JSON.toJson(compare(preview, sample(request, start, generated.action, generated.callbacks))));
            }
        } catch (Exception e) {
            Throwable cause = e instanceof InvocationTargetException && e.getCause() != null ? e.getCause() : e;
            System.err.println("Road Runner worker: " + (cause.getMessage() == null ? cause : cause.getMessage()));
            System.exit(1);
        }
    }

    private static TrajectoryActionBuilder builder(Pose2d start, Constraints constraints) {
        double angularVelocity = positive(constraints.maxAngVel, "maxAngVel");
        double angularAcceleration = positive(constraints.maxAngAccel, "maxAngAccel");
        double minAcceleration = -positive(-finite(constraints.minProfileAccel, "minProfileAccel"), "-minProfileAccel");
        MecanumKinematics kinematics = new MecanumKinematics(
                positive(constraints.effectiveTrackWidth, "effectiveTrackWidth"),
                positive(constraints.lateralMultiplier, "lateralMultiplier"));
        return new TrajectoryActionBuilder(
                Turn::new,
                Follow::new,
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                start,
                0.0,
                new TurnConstraints(angularVelocity, -angularAcceleration, angularAcceleration),
                new MinVelConstraint(List.of(
                        kinematics.new WheelVelConstraint(positive(constraints.maxWheelVel, "maxWheelVel")),
                        new AngularVelConstraint(angularVelocity))),
                new ProfileAccelConstraint(minAcceleration, positive(constraints.maxProfileAccel, "maxProfileAccel")));
    }

    private static TrajectoryActionBuilder appendOperations(TrajectoryActionBuilder builder,
                                                              List<Operation> operations) {
        for (int index = 0; index < operations.size(); index++) {
            Operation operation = operations.get(index);
            try {
                if (operation == null || operation.type == null) {
                    throw new IllegalArgumentException("Operation type is required");
                }
                builder = switch (operation.type) {
                    case "line" -> builder.setTangent(finite(operation.tangent, "tangent"))
                            .strafeToConstantHeading(operation.position());
                    case "spline" -> builder.setTangent(finite(operation.startTangent, "startTangent"))
                            .splineToConstantHeading(operation.position(), finite(operation.endTangent, "endTangent"));
                    case "turn" -> builder.turn(finite(operation.angle, "angle"));
                    case "wait" -> builder.waitSeconds(finite(operation.seconds, "seconds"));
                    case "device" -> builder.stopAndAdd(new Device(operation.deviceId, operation.command, operation.value));
                    default -> throw new IllegalArgumentException("Unsupported operation type " + operation.type);
                };
            } catch (IllegalArgumentException exception) {
                throw new IllegalArgumentException("Operation " + (index + 1) + ": " + exception.getMessage(), exception);
            }
        }
        return builder;
    }

    private static Preview sample(Request request, Pose2d start, Action action) {
        return sample(request, start, action, null);
    }

    private static Preview sample(Request request, Pose2d start, Action action, List<Device> callbacks) {
        List<ProfileAction> timeline = new ArrayList<>();
        collectProfiles(action, timeline, callbacks);
        double duration = timeline.stream().mapToDouble(profile -> finite(profile.duration(), "profile duration")).sum();
        finite(duration, "route duration");
        double interval = Math.max(SAMPLE_INTERVAL_SECONDS, duration / TARGET_MAX_SAMPLES);
        List<Sample> samples = new ArrayList<>();
        List<Phase> phases = new ArrayList<>();
        List<DeviceEvent> deviceEvents = new ArrayList<>();
        Pose2d pose = start;
        double heading = request.motion.start.heading;
        double time = 0;
        samples.add(sampleAt(time, pose, heading));
        for (ProfileAction profile : timeline) {
            if (profile instanceof Device device) deviceEvents.add(new DeviceEvent(time, device.deviceId, device.command, device.value));
            double profileDuration = profile.duration();
            if (profileDuration < 0) {
                throw new IllegalArgumentException("Road Runner returned a negative profile duration");
            }
            int intervals = (int) Math.ceil(profileDuration / interval);
            if (profile instanceof Turn turn) {
                // Scrubbing and playback interpolate heading from the unwrapped samples.
                intervals = Math.max(intervals, (int) Math.ceil(Math.abs(turn.turn.angle) / (Math.PI / 8)));
                if (intervals > TARGET_MAX_SAMPLES) {
                    throw new IllegalArgumentException("Turn is too large to preview. Split it into shorter turns.");
                }
            }
            Pose2d startPose = pose;
            double startHeading = heading;
            for (int i = 1; i <= intervals; i++) {
                double elapsed = profileDuration * (i / (double) intervals);
                pose = profile.sample(elapsed, startPose);
                heading = profile.heading(elapsed, startHeading, pose);
                double sampleTime = time + elapsed;
                if (sampleTime > samples.get(samples.size() - 1).time) {
                    samples.add(sampleAt(sampleTime, pose, heading));
                }
            }
            phases.add(new Phase(profile.type(), time, time + profileDuration));
            time += profileDuration;
        }
        return new Preview(request.projectRevision, request.configurationRevision, time, samples, phases, deviceEvents);
    }

    private static Sample sampleAt(double time, Pose2d pose, double heading) {
        return new Sample(time, finite(pose.position.x, "sample x"), finite(pose.position.y, "sample y"),
                finite(heading, "sample heading"));
    }

    private static void collectProfiles(Action action, List<ProfileAction> profiles, List<Device> callbacks) {
        if (action instanceof SequentialAction sequential) {
            for (Action child : sequential.getInitialActions()) {
                collectProfiles(child, profiles, callbacks);
            }
        } else if (action instanceof ProfileAction profile) {
            profiles.add(profile);
        } else if (action instanceof SleepAction sleep) {
            profiles.add(new Wait(sleep.getDt()));
        } else if (!(action instanceof NullAction)) {
            if (callbacks == null) throw new IllegalArgumentException("Unsupported Road Runner action " + action.getClass().getSimpleName());
            int before = callbacks.size();
            // Generated mechanism actions are instantaneous callbacks. Execute once without
            // hardware and retain the payload at this exact position in the action tree.
            if (action.run(new TelemetryPacket()) || callbacks.size() != before + 1) {
                throw new IllegalArgumentException("Generated device action must issue exactly one instantaneous command");
            }
            profiles.add(callbacks.get(before));
        }
    }

    private static Generated buildGeneratedRoute(Pose2d expectedStart, Constraints constraints)
            throws ReflectiveOperationException {
        Class<?> route = Class.forName(GENERATED_CLASS);
        Pose2d generatedStart = (Pose2d) route.getMethod("startPose").invoke(null);
        assertClose(0.0, Math.hypot(expectedStart.position.x - generatedStart.position.x,
                expectedStart.position.y - generatedStart.position.y), "start position");
        assertClose(0.0, generatedStart.heading.minus(expectedStart.heading), "start heading");
        List<Device> callbacks = new ArrayList<>();
        Object appended;
        try {
            Class<?> callbackType = Class.forName(GENERATED_CLASS + "$DeviceCommand");
            Object callback = Proxy.newProxyInstance(callbackType.getClassLoader(), new Class<?>[]{callbackType}, (proxy, method, arguments) -> {
                if (!method.getName().equals("apply")) throw new UnsupportedOperationException("Unexpected device callback method");
                callbacks.add(new Device((String) arguments[0], (String) arguments[1], (Double) arguments[2]));
                return null;
            });
            appended = route.getMethod("appendTo", TrajectoryActionBuilder.class, callbackType)
                    .invoke(null, builder(generatedStart, constraints), callback);
        } catch (ClassNotFoundException absentLegacyCallback) {
            appended = route.getMethod("appendTo", TrajectoryActionBuilder.class)
                    .invoke(null, builder(generatedStart, constraints));
        }
        return new Generated(((TrajectoryActionBuilder) appended).build(), callbacks);
    }

    private static Parity compare(Preview expected, Preview generated) {
        assertClose(expected.duration, generated.duration, "total duration");
        if (expected.phases.size() != generated.phases.size() || expected.samples.size() != generated.samples.size()) {
            throw new IllegalArgumentException("Generated Java has a different number of phases or samples");
        }
        for (int i = 0; i < expected.phases.size(); i++) {
            Phase phase = expected.phases.get(i);
            Phase other = generated.phases.get(i);
            if (!phase.type.equals(other.type)) {
                throw new IllegalArgumentException("Generated Java has a different phase " + (i + 1) + " type");
            }
            assertClose(phase.startTime, other.startTime, "phase start time");
            assertClose(phase.endTime, other.endTime, "phase end time");
        }
        if (expected.deviceEvents.size() != generated.deviceEvents.size()) throw new IllegalArgumentException("Generated Java has a different device action count");
        for (int i = 0; i < expected.deviceEvents.size(); i++) {
            DeviceEvent a = expected.deviceEvents.get(i), b = generated.deviceEvents.get(i);
            if (!a.deviceId.equals(b.deviceId) || !a.command.equals(b.command)
                    || (a.value == null ? b.value != null : b.value == null || !a.value.equals(b.value))) {
                throw new IllegalArgumentException("Generated Java device action payload or order differs");
            }
            assertClose(a.time, b.time, "device action time");
        }
        double maxTime = 0;
        double maxPosition = 0;
        double maxHeading = 0;
        for (int i = 0; i < expected.samples.size(); i++) {
            Sample sample = expected.samples.get(i);
            Sample other = generated.samples.get(i);
            maxTime = Math.max(maxTime, assertClose(sample.time, other.time, "sample time"));
            maxPosition = Math.max(maxPosition, assertClose(0, Math.hypot(sample.x - other.x, sample.y - other.y),
                    "sample position"));
            maxHeading = Math.max(maxHeading, assertClose(sample.heading, other.heading, "sample heading"));
        }
        return new Parity(expected.samples.size(), expected.phases.size(), expected.deviceEvents.size(), expected.duration,
                maxTime, maxPosition, maxHeading);
    }

    private static double assertClose(double expected, double actual, String label) {
        double error = Math.abs(expected - actual);
        if (!(error <= PARITY_EPSILON)) {
            throw new IllegalArgumentException("Generated Java " + label + " differs by " + error);
        }
        return error;
    }

    private static double finite(Double value, String label) {
        if (value == null || !Double.isFinite(value)) {
            throw new IllegalArgumentException(label + " must be a finite number");
        }
        return value;
    }

    private static double positive(Double value, String label) {
        if (finite(value, label) <= 0) {
            throw new IllegalArgumentException(label + " must be positive");
        }
        return value;
    }
}
