package ftcplan.pedro;

import com.google.gson.Gson;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathTracker;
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
import java.util.Comparator;
import java.util.Objects;

/** Actual Pedro geometry with explicitly estimated, non-follower playback timing. */
public final class PedroWorker {
    private static final Gson JSON = new Gson();
    private static final int POINTS_PER_CURVE = 256;
    private static final int MAX_SAMPLES = 250_000;

    static final class Point { double x, y, heading; }
    static final class Constraints { double maxWheelVel, maxAngVel, minProfileAccel, maxProfileAccel; }
    static final class Operation {
        String type, headingMode, deviceId, command, stopAtEnd;
        Point start, end;
        Point[] controls;
        double angle, seconds;
        Double value, speedLimit;
        Integer stepIndex;
        Marker[] markers;
    }
    static final class Marker {
        String id, deviceId, command;
        double progress;
        Double value;
    }
    static final class Move {
        int stepIndex;
        Path path;
        Marker[] markers;
        double[] markerParameters;
        final double speedLimit;
        Move(int stepIndex, Path path, Marker[] markers, double speedLimit) {
            if (!Double.isFinite(speedLimit) || speedLimit <= 0) throw new IllegalArgumentException("Move speed must be finite and positive");
            this.speedLimit = speedLimit;
            this.stepIndex = stepIndex; this.path = path; this.markers = markers == null ? new Marker[0] : markers;
        }
    }
    static final class PathPoint {
        double progress, x, y;
        PathPoint(double progress, double x, double y) { this.progress = progress; this.x = x; this.y = y; }
    }
    static final class MotionPath {
        int stepIndex;
        List<PathPoint> samples = new ArrayList<>();
        MotionPath(int stepIndex) { this.stepIndex = stepIndex; }
    }
    static final class Motion { Point start; Constraints constraints; Operation[] operations; }
    static final class Request { String backend, projectRevision, configurationRevision; Motion motion; }
    static final class Sample {
        double time, x, y, heading;
        Double targetSpeed;
        Sample(double time, double x, double y, double heading) {
            this.time = time; this.x = x; this.y = y; this.heading = heading;
        }
    }
    static final class Phase {
        String type, stopAtEnd;
        double startTime, endTime;
        Phase(String type, double startTime, double endTime) {
            this.type = type; this.startTime = startTime; this.endTime = endTime;
        }
    }
    static final class DeviceEvent {
        double time;
        String deviceId, command;
        Double value;
        String markerId;
        Integer stepIndex;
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
        List<MotionPath> motionPaths = new ArrayList<>();
    }
    static final class Segment {
        int kind;
        boolean endsAtReversal;
        double value;
        Path path;
        DeviceEvent device;
        List<Move> moves;
        Segment(Path path) { this.path = path; }
        Segment(Path path, List<Move> moves) { this.path = path; this.moves = new ArrayList<>(moves); }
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

    private static void flush(List<Segment> segments, List<Move> moves) {
        if (moves.isEmpty()) return;
        segments.add(new Segment(new CompoundPath(moves.stream().map(move -> move.path).toArray(Path[]::new)), moves));
        moves.clear();
    }

    private static List<Segment> build(Motion motion) {
        List<Segment> segments = new ArrayList<>();
        List<Move> moves = new ArrayList<>();
        if (motion.operations == null || motion.operations.length > 10_000) {
            throw new IllegalArgumentException("A route must contain at most 10000 operations");
        }
        for (int operationIndex = 0; operationIndex < motion.operations.length; operationIndex++) {
            Operation operation = motion.operations[operationIndex];
            switch (operation.type) {
                case "line": case "bezier":
                    moves.add(new Move(operation.stepIndex == null ? operationIndex : operation.stepIndex, path(operation), operation.markers,
                            operation.speedLimit == null ? motion.constraints.maxWheelVel : Math.min(motion.constraints.maxWheelVel, operation.speedLimit)));
                    if ("reversal".equals(operation.stopAtEnd)) {
                        flush(segments, moves);
                        segments.get(segments.size() - 1).endsAtReversal = true;
                    }
                    break;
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

    private static double parameterAt(double[] distance, double progress) {
        if (progress <= 0) return 0;
        if (progress >= 1) return 1;
        double target = progress * distance[POINTS_PER_CURVE];
        for (int i = 1; i <= POINTS_PER_CURVE; i++) {
            if (distance[i] >= target) {
                double span = distance[i] - distance[i - 1];
                return (i - 1 + (span == 0 ? 0 : (target - distance[i - 1]) / span)) / POINTS_PER_CURVE;
            }
        }
        return 1;
    }

    private static double timeAt(List<Double> parameters, List<Double> times, double parameter) {
        for (int i = 1; i < parameters.size(); i++) {
            if (parameters.get(i) >= parameter) {
                double fraction = (parameter - parameters.get(i - 1)) / (parameters.get(i) - parameters.get(i - 1));
                return times.get(i - 1) + fraction * (times.get(i) - times.get(i - 1));
            }
        }
        return times.get(times.size() - 1);
    }

    // Time for a sampled chord under v² = 2ad, where distances are measured from a required stop.
    private static double timeFromRest(double distance, double from, double to, double acceleration) {
        if (distance <= 0) return 0;
        return 2 * distance / (Math.sqrt(2 * acceleration * Math.max(0, from)) + Math.sqrt(2 * acceleration * Math.max(0, to)));
    }

    private static void samplePath(Result result, Segment routeSegment, Constraints constraints, boolean startsAtReversal) {
        Path path = routeSegment.path;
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
        List<Double> parameters = new ArrayList<>(parameters(path));
        List<Double> times = new ArrayList<>();
        double blockLength = 0, traveled = 0;
        if (routeSegment.endsAtReversal) {
            Pose previous = initial;
            for (double parameter : parameters) {
                Pose current = path.get(parameter);
                blockLength += Math.hypot(current.x() - previous.x(), current.y() - previous.y());
                previous = current;
            }
        }
        int childIndex = 0;
        List<Piecewise.Segment<Path>> children = ((CompoundPath) path).segments();
        double previousParameter = 0;
        for (double parameter : parameters) {
            // Each interval ends at or before a child boundary. At the boundary itself
            // use the speed of the move just traversed; the next interval starts there.
            double midpoint = (previousParameter + parameter) / 2;
            while (childIndex + 1 < children.size() && midpoint >= children.get(childIndex + 1).startT()) childIndex++;
            double speedLimit = routeSegment.moves.get(childIndex).speedLimit;
            previousParameter = parameter;
            Pose point = path.get(parameter);
            Sample previous = last(result);
            double distance = Math.hypot(point.x() - previous.x, point.y() - previous.y);
            double headingDelta = Angle.error(previous.heading, point.heading());
            double elapsed = Math.max(distance / speedLimit, Math.abs(headingDelta) / constraints.maxAngVel);
            double nextDistance = traveled + distance;
            if (startsAtReversal) elapsed = Math.max(elapsed, timeFromRest(distance, traveled, nextDistance, constraints.maxProfileAccel));
            if (routeSegment.endsAtReversal) elapsed = Math.max(elapsed, timeFromRest(distance, blockLength - traveled, blockLength - nextDistance, -constraints.minProfileAccel));
            traveled = nextDistance;
            if (elapsed > 0) {
                add(result, new Sample(previous.time + elapsed, point.x(), point.y(), previous.heading + headingDelta));
                result.pathLength += distance;
            }
            Vector2D tangent = path.curve.tangent(parameter);
            if (previousTangent != null && Math.abs(Angle.error(previousTangent.theta(), tangent.theta())) > Math.PI / 6) {
                warn(result, "The route contains a sharp tangent change. Align neighboring control handles for smoother travel.");
            }
            previousTangent = tangent;
            times.add(last(result).time);
        }
        double sampledLength = result.pathLength - initialLength;
        if (Math.abs(path.curve.length() - sampledLength) > Math.max(0.1, sampledLength * 0.01)) {
            warn(result, "Pedro's internal arc-length estimate differs from dense geometric sampling for this curve. Playback timing is approximate; check robot braking and heading progression carefully or split this curve.");
        }
        double startParameter = 0;
        for (Move move : routeSegment.moves) {
            MotionPath motionPath = new MotionPath(move.stepIndex);
            double[] distance = new double[POINTS_PER_CURVE + 1];
            Vector2D previous = move.path.curve.get(0);
            motionPath.samples.add(new PathPoint(0, previous.x(), previous.y()));
            for (int i = 1; i <= POINTS_PER_CURVE; i++) {
                Vector2D point = move.path.curve.get((double) i / POINTS_PER_CURVE);
                distance[i] = distance[i - 1] + Math.hypot(point.x() - previous.x(), point.y() - previous.y());
                motionPath.samples.add(new PathPoint(distance[i], point.x(), point.y()));
                previous = point;
            }
            if (distance[POINTS_PER_CURVE] <= 0) throw new IllegalArgumentException("Moving path must have positive geometric length");
            for (PathPoint point : motionPath.samples) point.progress /= distance[POINTS_PER_CURVE];
            result.motionPaths.add(motionPath);
            double fraction = move.path.curve.length() / path.curve.length();
            for (int i = 0; i < move.markers.length; i++) {
                Marker marker = move.markers[i];
                if (marker.id == null || marker.id.trim().isEmpty() || !Double.isFinite(marker.progress)
                        || marker.progress < 0 || marker.progress > 1) throw new IllegalArgumentException("Invalid path marker ID or progress");
                double localParameter = move.markerParameters == null ? parameterAt(distance, marker.progress) : move.markerParameters[i];
                double time = timeAt(parameters, times, Math.min(1, startParameter + fraction * localParameter));
                DeviceEvent event = new DeviceEvent(time, marker.deviceId, marker.command, marker.value);
                event.markerId = marker.id; event.stepIndex = move.stepIndex;
                result.deviceEvents.add(event);
            }
            startParameter += fraction;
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
        boolean startsAtReversal = false;
        for (Segment segment : segments) {
            Sample initial = last(result);
            double startTime = initial.time;
            if (segment.kind == 0) {
                samplePath(result, segment, constraints, startsAtReversal);
            } else if (segment.kind == 1) {
                double duration = Math.abs(segment.value) / constraints.maxAngVel;
                finite(duration, "Turn duration");
                int count = (int) Math.min(4096, Math.max(1, Math.ceil(duration / 0.025)));
                for (int i = 1; i <= count; i++) {
                    double fraction = (double) i / count;
                    add(result, new Sample(startTime + fraction * duration, initial.x, initial.y, initial.heading + fraction * segment.value));
                }
            } else if (segment.kind == 2) {
                Sample hold = new Sample(startTime + segment.value, initial.x, initial.y, initial.heading);
                if (startsAtReversal) hold.targetSpeed = 0.0;
                add(result, hold);
            } else if (segment.kind == 3) {
                result.deviceEvents.add(new DeviceEvent(startTime, segment.device.deviceId, segment.device.command, segment.device.value));
            }
            Phase phase = new Phase(segment.kind == 0 ? "trajectory" : segment.kind == 1 ? "turn" : segment.kind == 2 ? "wait" : "device", startTime, last(result).time);
            if (segment.endsAtReversal) {
                last(result).targetSpeed = 0.0;
                phase.stopAtEnd = "reversal";
            }
            result.phases.add(phase);
            if (segment.kind == 0) startsAtReversal = segment.endsAtReversal;
            else if (segment.kind == 1) startsAtReversal = false;
        }
        result.duration = last(result).time;
        // List.sort is stable: ties retain routine order and each marker's authored order.
        result.deviceEvents.sort(Comparator.comparingDouble(event -> event.time));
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
        ConfigVar<Double> velocityLimit = ConfigVar.of(request.motion.constraints.maxWheelVel);
        boolean timed = java.util.Arrays.stream(request.motion.operations).anyMatch(operation -> operation.speedLimit != null);
        Path[] paths = timed ? (Path[]) route.getMethod("paths", ConfigVar.class).invoke(null, velocityLimit)
                : (Path[]) route.getMethod("paths").invoke(null);
        boolean[] stops;
        try {
            stops = (boolean[]) route.getMethod("reversalStops").invoke(null);
        } catch (NoSuchMethodException earlierExport) {
            stops = new boolean[paths.length];
        }
        int[][] steps = (int[][]) route.getMethod("stepIndices").invoke(null);
        Object[][] markers = (Object[][]) route.getMethod("markers").invoke(null);
        if (stops.length != paths.length || steps.length != paths.length || markers.length != paths.length) throw new IllegalStateException("Generated path metadata differs in length");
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
            if (kinds[i] == 0) {
                Path path = paths[nextPath];
                List<Piecewise.Segment<Path>> children = ((CompoundPath) path).segments();
                if (steps[nextPath].length != children.size()) throw new IllegalStateException("Generated move metadata differs in length");
                List<Move> moves = new ArrayList<>();
                // Apply and revert the emitted modifiers with Pedro's own PathTracker,
                // just as Follower does on the robot, instead of reading planner metadata.
                PathTracker tracker = new PathTracker(path);
                for (int child = 0; child < children.size(); child++) {
                    List<Marker> moveMarkers = new ArrayList<>();
                    for (Object generated : markers[nextPath]) {
                        Class<?> type = generated.getClass();
                        int segmentIndex = type.getField("segmentIndex").getInt(generated);
                        if (segmentIndex < 0 || segmentIndex >= children.size()) throw new IllegalStateException("Generated marker segment is invalid");
                        if (segmentIndex != child) continue;
                        if (type.getField("stepIndex").getInt(generated) != steps[nextPath][child]) throw new IllegalStateException("Generated marker step differs from its move");
                        Marker marker = new Marker();
                        marker.id = (String) type.getField("id").get(generated);
                        marker.deviceId = (String) type.getField("deviceId").get(generated);
                        marker.command = (String) type.getField("command").get(generated);
                        marker.progress = type.getField("progress").getDouble(generated);
                        marker.value = type.getField("value").getDouble(generated);
                        moveMarkers.add(marker);
                    }
                    Move move = new Move(steps[nextPath][child], children.get(child).value(), moveMarkers.toArray(new Marker[0]), velocityLimit.get());
                    move.markerParameters = new double[move.markers.length];
                    for (int marker = 0; marker < move.markers.length; marker++) {
                        move.markerParameters[marker] = (Double) route.getMethod("markerParameter", Curve.class, double.class)
                                .invoke(null, move.path.curve, move.markers[marker].progress);
                    }
                    moves.add(move);
                    tracker.advance();
                }
                tracker.release();
                if (velocityLimit.get() != request.motion.constraints.maxWheelVel) throw new IllegalStateException("Generated speed modifier did not restore the global limit");
                verifyCursor(path, markers[nextPath], moves);
                Segment segment = new Segment(path, moves);
                segment.endsAtReversal = stops[nextPath++];
                plan.add(segment);
            }
            else if (kinds[i] == 1 || kinds[i] == 2) plan.add(new Segment(kinds[i], values[i]));
            else if (kinds[i] == 3) plan.add(new Segment(new DeviceEvent(0, deviceIds[i], commands[i], values[i])));
            else throw new IllegalStateException("Unknown generated route step");
        }
        if (nextPath != paths.length) throw new IllegalStateException("Unused generated path");
        return plan;
    }

    /** Execute the exported one-shot dispatcher at real curve parameters, including repeats
     * and backwards localization jitter, so schedule parity covers runtime behavior too. */
    private static void verifyCursor(Path path, Object[] generatedMarkers, List<Move> moves) throws ReflectiveOperationException {
        Class<?> cursorType = Class.forName("org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroRoute$MarkerCursor");
        Object cursor = cursorType.getConstructor(Path.class, generatedMarkers.getClass()).newInstance(path, generatedMarkers);
        java.lang.reflect.Method advance = cursorType.getMethod("advance", int.class, double.class,
                java.util.function.BooleanSupplier.class, java.util.function.Consumer.class);
        List<Object> fired = new ArrayList<>();
        java.util.function.Consumer<Object> sink = fired::add;
        java.util.function.BooleanSupplier running = () -> true;
        int expectedCount = 0;
        for (int segment = 0; segment < moves.size(); segment++) {
            Move move = moves.get(segment);
            double[] distance = new double[POINTS_PER_CURVE + 1];
            Vector2D previous = move.path.curve.get(0);
            for (int i = 1; i <= POINTS_PER_CURVE; i++) {
                Vector2D point = move.path.curve.get((double) i / POINTS_PER_CURVE);
                distance[i] = distance[i - 1] + Math.hypot(point.x() - previous.x(), point.y() - previous.y()); previous = point;
            }
            int before = expectedCount;
            for (int i = 0; i <= POINTS_PER_CURVE; i++) {
                double parameter = (double) i / POINTS_PER_CURVE;
                expectedCount = before;
                for (Marker marker : move.markers) if (parameterAt(distance, marker.progress) <= parameter) expectedCount++;
                advance.invoke(cursor, segment, parameter, running, sink);
                advance.invoke(cursor, segment, Math.max(0, parameter - 0.001), running, sink);
                if (fired.size() != expectedCount) throw new IllegalStateException("Generated marker callback timing or exactly-once behavior differs");
            }
        }
        if (fired.size() != generatedMarkers.length) throw new IllegalStateException("Generated marker callbacks are missing");
        for (int i = 0; i < fired.size(); i++) if (fired.get(i) != generatedMarkers[i]) throw new IllegalStateException("Generated marker callback order differs");
        Object stopped = cursorType.getConstructor(Path.class, generatedMarkers.getClass()).newInstance(path, generatedMarkers);
        List<Object> afterStop = new ArrayList<>();
        java.util.function.Consumer<Object> stoppedSink = afterStop::add;
        advance.invoke(stopped, moves.size(), 1.0, (java.util.function.BooleanSupplier) () -> false, stoppedSink);
        advance.invoke(stopped, moves.size(), 1.0, running, stoppedSink);
        if (!afterStop.isEmpty()) throw new IllegalStateException("Generated marker fired after Stop");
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
            if (!a.type.equals(b.type) || !Objects.equals(a.stopAtEnd, b.stopAtEnd) || Math.abs(a.startTime - b.startTime) > 1e-8
                    || Math.abs(a.endTime - b.endTime) > 1e-8) {
                throw new IllegalStateException("Generated route differs in operation sequence");
            }
        }
        if (expected.deviceEvents.size() != actual.deviceEvents.size()) throw new IllegalStateException("Generated route differs in device action count");
        for (int i = 0; i < expected.deviceEvents.size(); i++) {
            DeviceEvent a = expected.deviceEvents.get(i), b = actual.deviceEvents.get(i);
            if (!a.deviceId.equals(b.deviceId) || !a.command.equals(b.command) || Math.abs(a.time - b.time) > 1e-8
                    || !Objects.equals(a.markerId, b.markerId) || !Objects.equals(a.stepIndex, b.stepIndex)
                    || (a.value == null ? b.value != null : b.value == null || Math.abs(a.value - b.value) > 1e-8)) {
                throw new IllegalStateException("Generated route differs in device action order, value, or timing");
            }
        }
        if (expected.motionPaths.size() != actual.motionPaths.size()) throw new IllegalStateException("Generated move geometry count differs");
        for (int i = 0; i < expected.motionPaths.size(); i++) {
            MotionPath a = expected.motionPaths.get(i), b = actual.motionPaths.get(i);
            if (a.stepIndex != b.stepIndex || a.samples.size() != b.samples.size()) throw new IllegalStateException("Generated move geometry metadata differs");
            for (int j = 0; j < a.samples.size(); j++) {
                PathPoint p = a.samples.get(j), q = b.samples.get(j);
                if (Math.abs(p.progress - q.progress) > 1e-8 || Math.hypot(p.x - q.x, p.y - q.y) > 1e-8) throw new IllegalStateException("Generated move arc-length geometry differs");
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
