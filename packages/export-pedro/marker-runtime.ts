/** Java 8 helper embedded in the route so desktop parity and Android use identical thresholds. */
export const markerRuntime = `
    public static final class Marker {
        public final String id, deviceId, command;
        public final int stepIndex, segmentIndex;
        public final double progress, value;
        public Marker(String id, int stepIndex, int segmentIndex, double progress, String deviceId, String command, double value) {
            this.id = id; this.stepIndex = stepIndex; this.segmentIndex = segmentIndex;
            this.progress = progress; this.deviceId = deviceId; this.command = command; this.value = value;
        }
    }

    // Dense geometric arc length avoids relying on Pedro's approximate Bezier length table.
    // The worker uses the same 256 intervals on the actual Pedro curve for placement and parity.
    public static double markerParameter(com.pedropathing.paths.curves.Curve curve, double progress) {
        if (progress <= 0) return 0;
        if (progress >= 1) return 1;
        double[] distance = new double[257];
        Vector2D previous = curve.get(0);
        for (int i = 1; i <= 256; i++) {
            Vector2D point = curve.get(i / 256.0);
            distance[i] = distance[i - 1] + Math.hypot(point.x() - previous.x(), point.y() - previous.y());
            previous = point;
        }
        double target = progress * distance[256];
        for (int i = 1; i <= 256; i++) {
            if (distance[i] >= target) {
                double span = distance[i] - distance[i - 1];
                return (i - 1 + (span == 0 ? 0 : (target - distance[i - 1]) / span)) / 256.0;
            }
        }
        return 1;
    }

    public static final class MarkerCursor {
        private final Marker[] markers;
        private final double[] parameters;
        private final int finalSegment;
        private int next;
        private boolean cancelled, deferEndpoint;
        public MarkerCursor(Path path, Marker[] markers) {
            this(path, markers, false);
        }
        public MarkerCursor(Path path, Marker[] markers, boolean deferEndpoint) {
            this.markers = markers;
            this.deferEndpoint = deferEndpoint;
            this.parameters = new double[markers.length];
            java.util.List<com.pedropathing.paths.PathSegment> segments = path.getSegments();
            finalSegment = segments.size() - 1;
            for (int i = 0; i < markers.length; i++) {
                parameters[i] = markerParameter(segments.get(markers[i].segmentIndex).curve, markers[i].progress);
            }
        }

        // Poll after each successful follower update. Segment transitions count as passing
        // the previous segment (including Pedro's momentum-preserving path skipping).
        // The cursor never uses elapsed time, never rewinds, and never delays the follower.
        public void advance(int segmentIndex, double parameter, java.util.function.BooleanSupplier running,
                java.util.function.Consumer<Marker> apply) {
            if (cancelled) return;
            if (!running.getAsBoolean()) { cancelled = true; return; }
            if (!Double.isFinite(parameter)) {
                cancelled = true;
                throw new IllegalStateException("Pedro returned non-finite path progress");
            }
            while (next < markers.length) {
                Marker marker = markers[next];
                if (deferEndpoint && marker.segmentIndex == finalSegment && marker.progress == 1) return;
                if (segmentIndex < marker.segmentIndex || (segmentIndex == marker.segmentIndex && parameter < parameters[next])) return;
                if (!running.getAsBoolean()) { cancelled = true; return; }
                next++;
                try { apply.accept(marker); }
                catch (RuntimeException | Error failure) { cancelled = true; throw failure; }
            }
        }

        // Pedro can finish a tracker before the robot is physically settled at a reversal.
        public void releaseEndpoint(java.util.function.BooleanSupplier running,
                                    java.util.function.Consumer<Marker> apply) {
            deferEndpoint = false;
            advance(finalSegment, 1, running, apply);
        }
    }
`;
