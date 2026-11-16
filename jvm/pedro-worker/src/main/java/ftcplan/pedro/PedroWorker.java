package ftcplan.pedro;

import com.google.gson.Gson;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.Piecewise;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.utils.Angle;

import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;

/** Actual Pedro geometry with explicitly estimated, non-follower playback timing. */
public final class PedroWorker {
    private static final Gson JSON = new Gson();
    private static final int POINTS_PER_CURVE = 256;
    private static final int MAX_SAMPLES = 250_000;

    static final class Point { double x, y, heading; }
    static final class Constraints { double maxWheelVel, maxAngVel; }
    static final class Operation {
        String type, headingMode, deviceId, command;
        Point start, end;
        Point[] controls;
        double angle, seconds;
        Double value;
    }
    static final class Motion { Point start; Constraints constraints; Operation[] operations; }
    static final class Request { String backend, projectRevision, configurationRevision; Motion motion; }
    static final class Sample {
        double time, x, y, heading;
        Sample(double time, double x, double y, double heading) {
            this.time = time; this.x = x; this.y = y; this.heading = heading;
        }
    }
    static final class Phase {
        String type;
        double startTime, endTime;
        Phase(String type, double startTime, double endTime) {
            this.type = type; this.startTime = startTime; this.endTime = endTime;
        }
    }
    static final class DeviceEvent {
        double time;
        String deviceId, command;
        Double value;
        DeviceEvent(double time, String deviceId, String command, Double value) {
            if (deviceId == null || deviceId.trim().isEmpty()) throw new IllegalArgumentException("Missing device ID");
            if (command == null || !List.of("power", "velocity", "position", "stop").contains(command)) throw new IllegalArgumentException("Unsupported device command");
            if (!"stop".equals(command) && (value == null || !Double.isFinite(value))) throw new IllegalArgumentException("Device command value must be finite");
            this.time = time; this.deviceId = deviceId; this.command = command;
            this.value = "stop".equals(command) ? null : value;
        }
    }
    static final class Result {
        String backend = "pedro-3.0.2", timing = "estimated";
        String projectRevision, configurationRevision;
        double duration, pathLength;
        List<Sample> samples = new ArrayList<>();
        List<Phase> phases = new ArrayList<>();
        List<String> warnings = new ArrayList<>();
        List<DeviceEvent> deviceEvents = new ArrayList<>();
    }
    static final class Segment {
        int kind;
        double value;
        Path path;
        DeviceEvent device;
        Segment(Path path) { this.path = path; }
        Segment(int kind, double value) { this.kind = kind; this.value = value; }
        Segment(DeviceEvent device) { this.kind = 3; this.device = device; }
    }

    private static void finite(double value, String label) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(label + " must be finite");
    }

    private static void checkPoint(Point point) {
        if (point == null) throw new IllegalArgumentException("Missing path point");
        finite(point.x, "Point x"); finite(point.y, "Point y"); finite(point.heading, "Point heading");
    }

    private static Pose pose(Point point) {
        checkPoint(point);
        return new Pose(point.x, point.y, point.heading);
    }

    private static Path path(Operation operation) {
        Curve curve;
        Pose start = pose(operation.start), end = pose(operation.end);
        if ("line".equals(operation.type)) {
            curve = new Line(start, end);
        } else {
            if (operation.controls == null || operation.controls.length != 2) {
                throw new IllegalArgumentException("Cubic Bezier requires exactly two control points");
            }
            curve = new BezierCurve(start, pose(operation.controls[0]), pose(operation.controls[1]), end);
        }
        double length = curve.length();
        if (!Double.isFinite(length) || length <= 0) throw new IllegalArgumentException("Pedro path length must be finite and positive");
        Path path = new AtomicPath(curve);
        switch (operation.headingMode) {
            case "constant": return path.constant(operation.start.heading);
            case "linear": return path.linear(operation.start.heading, operation.end.heading);
            case "tangent": return path.tangent();
            default: throw new IllegalArgumentException("Unsupported Pedro heading mode: " + operation.headingMode);
        }
    }

    private static void flush(List<Segment> segments, List<Path> moves) {
        if (moves.isEmpty()) return;
        segments.add(new Segment(new CompoundPath(moves.toArray(new Path[0]))));
        moves.clear();
    }

    private static List<Segment> build(Motion motion) {
        List<Segment> segments = new ArrayList<>();
        List<Path> moves = new ArrayList<>();
        if (motion.operations == null || motion.operations.length > 10_000) {
            throw new IllegalArgumentException("A route must contain at most 10000 operations");
        }
        for (Operation operation : motion.operations) {
            switch (operation.type) {
                case "line": case "bezier": moves.add(path(operation)); break;
                case "turn":
                    flush(segments, moves);
                    finite(operation.angle, "Turn angle");
                    segments.add(new Segment(1, operation.angle));
                    break;
                case "wait":
                    flush(segments, moves);
                    finite(operation.seconds, "Wait duration");
                    if (operation.seconds < 0) throw new IllegalArgumentException("Wait duration must be nonnegative");
                    segments.add(new Segment(2, operation.seconds));
                    break;
                case "device":
                    flush(segments, moves);
                    segments.add(new Segment(new DeviceEvent(0, operation.deviceId, operation.command, operation.value)));
                    break;
                default: throw new IllegalArgumentException("Unsupported Pedro operation: " + operation.type);
            }
        }
        flush(segments, moves);
        return segments;
    }

    private static TreeSet<Double> parameters(Path path) {
        TreeSet<Double> parameters = new TreeSet<>();
        parameters.add(0.0); parameters.add(1.0);
        if (path instanceof CompoundPath) {
            double total = path.curve.length();
            for (Piecewise.Segment<Path> segment : ((CompoundPath) path).segments()) {
                double fraction = segment.value().curve.length() / total;
                for (int i = 0; i <= POINTS_PER_CURVE; i++) {
                    parameters.add(Math.min(1.0, segment.startT() + fraction * i / POINTS_PER_CURVE));
                }
            }
        } else {
            for (int i = 1; i < POINTS_PER_CURVE; i++) parameters.add((double) i / POINTS_PER_CURVE);
        }
        return parameters;
    }

    private static void warn(Result result, String message) {
        if (!result.warnings.contains(message)) result.warnings.add(message);
    }

    private static Sample last(Result result) { return result.samples.get(result.samples.size() - 1); }

    private static void add(Result result, Sample sample) {
        for (double value : new double[]{sample.time, sample.x, sample.y, sample.heading}) finite(value, "Sample");
        if (result.samples.size() >= MAX_SAMPLES) throw new IllegalArgumentException("Route exceeds preview sample limit");
        if (!result.samples.isEmpty() && sample.time <= last(result).time) {
            if (sample.time == last(result).time) return;
            throw new IllegalArgumentException("Preview timestamps must be increasing");
        }
        result.samples.add(sample);
    }

    private static void samplePath(Result result, Path path, Constraints constraints) {
        double initialLength = result.pathLength;
        Pose initial = path.get(0.0);
        Sample before = last(result);
        if (Math.hypot(initial.x() - before.x, initial.y() - before.y) > 1e-6) {
            throw new IllegalArgumentException("Consecutive Pedro path positions must connect");
        }
        if (Math.abs(Angle.error(before.heading, initial.heading())) > 1e-5) {
            warn(result, "A path begins with a heading discontinuity. Align its heading or add a turn before following.");
        }
        if (path instanceof CompoundPath) {
            Pose previousEnd = null;
            for (Piecewise.Segment<Path> segment : ((CompoundPath) path).segments()) {
                Pose nextStart = segment.value().get(0.0);
                if (previousEnd != null && Math.abs(Angle.error(previousEnd.heading(), nextStart.heading())) > 1e-5) {
                    warn(result, "Neighboring paths have a heading discontinuity. Align their heading modes or insert a turn.");
                }
                previousEnd = segment.value().get(1.0);
            }
        }
        Vector2D previousTangent = null;
        for (double parameter : parameters(path)) {
            Pose point = path.get(parameter);
            Sample previous = last(result);
            double distance = Math.hypot(point.x() - previous.x, point.y() - previous.y);
            double headingDelta = Angle.error(previous.heading, point.heading());
            double elapsed = Math.max(distance / constraints.maxWheelVel, Math.abs(headingDelta) / constraints.maxAngVel);
            if (elapsed > 0) {
                add(result, new Sample(previous.time + elapsed, point.x(), point.y(), previous.heading + headingDelta));
                result.pathLength += distance;
            }
            Vector2D tangent = path.curve.tangent(parameter);
            if (previousTangent != null && Math.abs(Angle.error(previousTangent.theta(), tangent.theta())) > Math.PI / 6) {
                warn(result, "The route contains a sharp tangent change. Align neighboring control handles for smoother travel.");
            }
            previousTangent = tangent;
        }
        double sampledLength = result.pathLength - initialLength;
        if (Math.abs(path.curve.length() - sampledLength) > Math.max(0.1, sampledLength * 0.01)) {
            warn(result, "Pedro's internal arc-length estimate differs from dense geometric sampling for this curve. Playback timing is approximate; check robot braking and heading progression carefully or split this curve.");
        }
    }

    private static Result sample(Request request, List<Segment> segments) {
        checkPoint(request.motion.start);
        Constraints constraints = request.motion.constraints;
        if (constraints == null || !Double.isFinite(constraints.maxWheelVel) || constraints.maxWheelVel <= 0
                || !Double.isFinite(constraints.maxAngVel) || constraints.maxAngVel <= 0) {
            throw new IllegalArgumentException("Positive finite nominal linear and angular speeds are required");
        }
        Result result = new Result();
        result.projectRevision = request.projectRevision;
        result.configurationRevision = request.configurationRevision;
        Point start = request.motion.start;
        add(result, new Sample(0, start.x, start.y, start.heading));
        for (Segment segment : segments) {
            Sample initial = last(result);
            double startTime = initial.time;
            if (segment.kind == 0) {
                samplePath(result, segment.path, constraints);
            } else if (segment.kind == 1) {
                double duration = Math.abs(segment.value) / constraints.maxAngVel;
                finite(duration, "Turn duration");
                int count = (int) Math.min(4096, Math.max(1, Math.ceil(duration / 0.025)));
                for (int i = 1; i <= count; i++) {
                    double fraction = (double) i / count;
                    add(result, new Sample(startTime + fraction * duration, initial.x, initial.y, initial.heading + fraction * segment.value));
                }
            } else if (segment.kind == 2) {
                add(result, new Sample(startTime + segment.value, initial.x, initial.y, initial.heading));
            } else if (segment.kind == 3) {
                result.deviceEvents.add(new DeviceEvent(startTime, segment.device.deviceId, segment.device.command, segment.device.value));
            }
            result.phases.add(new Phase(segment.kind == 0 ? "trajectory" : segment.kind == 1 ? "turn" : segment.kind == 2 ? "wait" : "device", startTime, last(result).time));
        }
        result.duration = last(result).time;
        return result;
    }

    private static List<Segment> generatedPlan(Request request) throws ReflectiveOperationException {
        Class<?> route = Class.forName("org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroRoute");
        Pose generatedStart = (Pose) route.getMethod("startPose").invoke(null);
        Point start = request.motion.start;
        if (Math.hypot(generatedStart.x() - start.x, generatedStart.y() - start.y) > 1e-9
                || Math.abs(Angle.error(generatedStart.heading(), start.heading)) > 1e-9) {
            throw new IllegalStateException("Generated route starting pose differs from the resolved motion");
        }
        Path[] paths = (Path[]) route.getMethod("paths").invoke(null);
        int[] kinds = (int[]) route.getMethod("kinds").invoke(null);
        double[] values = (double[]) route.getMethod("values").invoke(null);
        if (kinds.length != values.length) throw new IllegalStateException("Generated route arrays differ in length");
        String[] deviceIds = null, commands = null;
        for (int kind : kinds) if (kind == 3) {
            deviceIds = (String[]) route.getMethod("deviceIds").invoke(null);
            commands = (String[]) route.getMethod("commands").invoke(null);
            if (deviceIds.length != kinds.length || commands.length != kinds.length) throw new IllegalStateException("Generated device arrays differ in length");
            break;
        }
        List<Segment> plan = new ArrayList<>();
        int nextPath = 0;
        for (int i = 0; i < kinds.length; i++) {
            if (kinds[i] == 0) plan.add(new Segment(paths[nextPath++]));
            else if (kinds[i] == 1 || kinds[i] == 2) plan.add(new Segment(kinds[i], values[i]));
            else if (kinds[i] == 3) plan.add(new Segment(new DeviceEvent(0, deviceIds[i], commands[i], values[i])));
            else throw new IllegalStateException("Unknown generated route step");
        }
        if (nextPath != paths.length) throw new IllegalStateException("Unused generated path");
        return plan;
    }

    static final class Parity {
        String backend = "pedro-3.0.2";
        int samples, phases, deviceEvents;
        double duration, maximumTimeError, maximumPositionError, maximumHeadingError;
    }

    private static Parity verify(Request request, Result expected) throws ReflectiveOperationException {
        Result actual = sample(request, generatedPlan(request));
        if (expected.samples.size() != actual.samples.size() || expected.phases.size() != actual.phases.size()) {
            throw new IllegalStateException("Generated route differs in sampled path structure");
        }
        for (int i = 0; i < expected.phases.size(); i++) {
            Phase a = expected.phases.get(i), b = actual.phases.get(i);
            if (!a.type.equals(b.type) || Math.abs(a.startTime - b.startTime) > 1e-8
                    || Math.abs(a.endTime - b.endTime) > 1e-8) {
                throw new IllegalStateException("Generated route differs in operation sequence");
            }
        }
        if (expected.deviceEvents.size() != actual.deviceEvents.size()) throw new IllegalStateException("Generated route differs in device action count");
        for (int i = 0; i < expected.deviceEvents.size(); i++) {
            DeviceEvent a = expected.deviceEvents.get(i), b = actual.deviceEvents.get(i);
            if (!a.deviceId.equals(b.deviceId) || !a.command.equals(b.command) || Math.abs(a.time - b.time) > 1e-8
                    || (a.value == null ? b.value != null : b.value == null || Math.abs(a.value - b.value) > 1e-8)) {
                throw new IllegalStateException("Generated route differs in device action order, value, or timing");
            }
        }
        Parity parity = new Parity();
        parity.samples = expected.samples.size(); parity.phases = expected.phases.size(); parity.duration = expected.duration;
        parity.deviceEvents = expected.deviceEvents.size();
        for (int i = 0; i < expected.samples.size(); i++) {
            Sample a = expected.samples.get(i), b = actual.samples.get(i);
            parity.maximumTimeError = Math.max(parity.maximumTimeError, Math.abs(a.time - b.time));
            parity.maximumPositionError = Math.max(parity.maximumPositionError, Math.hypot(a.x - b.x, a.y - b.y));
            parity.maximumHeadingError = Math.max(parity.maximumHeadingError, Math.abs(a.heading - b.heading));
        }
        if (Math.max(parity.maximumPositionError, Math.max(parity.maximumTimeError, parity.maximumHeadingError)) > 1e-8) {
            throw new IllegalStateException("Generated Pedro path differs from the worker");
        }
        return parity;
    }

    public static void main(String[] args) throws Exception {
        Request request = JSON.fromJson(new InputStreamReader(System.in, StandardCharsets.UTF_8), Request.class);
        if (request == null || request.motion == null || !"pedro-3.0".equals(request.backend)) {
            throw new IllegalArgumentException("Provide a resolved Pedro 3.0 motion request");
        }
        Result result = sample(request, build(request.motion));
        System.out.println(JSON.toJson(args.length > 0 && "verify".equals(args[0]) ? verify(request, result) : result));
    }
}
