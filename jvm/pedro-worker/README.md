# Pedro geometry worker

This worker loads the real `com.pedropathing:core:3.0.2` artifact. Every downloaded
dependency is SHA-256 checked against `dependencies.lock.json`. Java 17 or newer
is required on the desktop. Generated route sources are checked with Java 8
language compatibility, matching the robot library.

Pedro 3 calls the line primitive `Line` and a connected sequence `CompoundPath`;
these replace Pedro 2's `BezierLine` and `PathChain`. Cubic paths use
`BezierCurve`. Adjacent movements form one compound path; turns and waits split
that sequence. Positions stay in the planner's centered field frame, in inches,
and headings are radians. No field-origin translation is applied.

The worker samples Pedro's own path geometry, including its constant, linear,
and tangent heading interpolators. It unwraps headings for playback and retains
the full angle of explicit turn commands. The exported route is compiled and
sampled through the same core library by the `verify` command; both samples and
operation boundaries must agree.

Device commands end the current compound path and become zero-duration `device`
phases. The result's `deviceEvents` preserves their IDs, command values, order and
estimated times, including several commands at the same time and routes with
only device commands. Commands latch while later motion proceeds. This reports
the authored command schedule, not flywheel spin-up, servo travel, sensor feedback
or mechanism physics. Robot cleanup at completion is handled by the generated
runtime rather than an extra authored event. The generated-route parity check
also verifies device payloads and their exact positions in the motion sequence.

## Timing is estimated

Pedro is a feedback path follower, not a desktop time-profile generator. Preview
durations are estimated from densely sampled distance and heading changes using
the project's nominal linear/angular speed limits. They do not model
acceleration, braking, motor saturation, or physical tracking error. The result
therefore carries `timing: "estimated"`; matching generated geometry does not
prove robot motion or match a Road Runner time profile.

There are 256 intervals per curve. Sharp tangent/heading transitions produce
warnings. Pedro 3.0.2's internal arc-length approximation can underestimate some
S-shaped curves; the worker reports a warning if that length differs materially
from its dense geometric sample. Preview distance uses the dense sample.
That correction does not change the robot library's internal length, which also
affects braking and heading progression. Split curves with large discrepancies
and validate the resulting motion on the robot. Curves with stationary tangents
or cusps are rejected before preview and export.

Legacy Road Runner spline steps are converted to cubic Bézier controls a third
of the endpoint chord length along their saved start/end tangents. That is an
approximation when switching backends, not an identical Road Runner spline.

```sh
node jvm/pedro-worker/worker.mjs < jvm/pedro-worker/proof-request.json
node jvm/pedro-worker/worker.mjs verify /path/to/PlannedPedroRoute.java < request.json
```

Sources: [Pedro 3.0.2](https://github.com/Pedro-Pathing/PedroPathing/tree/v3.0.2),
[installation](https://pedropathing.com/docs/pathing/installation),
[published artifact](https://repo.maven.apache.org/maven2/com/pedropathing/core/3.0.2/).
