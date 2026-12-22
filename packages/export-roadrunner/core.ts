import { licensedBundle, licensedJava } from '../export/license.ts';
import {
  CALIBRATION_KEYS,
  WHEEL_ROLES,
  canonicalJson,
  configurationHash,
  projectHash,
  podHardwareName,
  serializeProject,
  validateProject,
  type Project,
} from "../project/index.ts";
import { trackingWheelModel } from "../geometry/index.ts";
import { resolveProject, type ResolvedMotion } from "../planning/index.ts";
import { deviceIntegrationGuide, deviceJavaFiles, hasEnabledDevices } from "../export-devices/index.ts";

const javaDirectory =
  "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/";
const packageLine = "package org.firstinspires.ftc.teamcode.ftcplan;\n";
const LIMIT_KEYS = [
  "maxWheelVel",
  "minProfileAccel",
  "maxProfileAccel",
  "maxAngVel",
  "maxAngAccel",
] as const;

function number(value: number): string {
  const literal = String(value);
  return /[.e]/u.test(literal) ? literal : `${literal}.0`;
}

function constantName(key: string): string {
  return key.replace(/[A-Z]/g, (character) => `_${character}`).toUpperCase();
}

export function generateRoute(motion: ResolvedMotion): string {
  let previous = motion.start;
  const commands: string[] = [];
  const schedule = (command: string) => { commands.push(`        commands.add(() -> ${command});`); return commands.length - 1; };
  const operations = motion.operations
    .map((operation, operationIndex) => {
      let markers = "";
      let velocityArgument = "";
      if (operation.type === "line" || operation.type === "spline") {
        if (operation.speedLimit !== undefined) {
          velocityArgument = `, new MinVelConstraint(Arrays.asList(builder.getBaseVelConstraint(), new TranslationalVelConstraint(${number(operation.speedLimit)})))`;
        }
        const start = previous;
        previous = { ...previous, x: operation.x, y: operation.y };
        if (operation.markers?.length) {
          const length = operation.type === "line"
            ? number(Math.hypot(operation.x - start.x, operation.y - start.y))
            : `new PositionPathSeqBuilder(new Vector2d(${number(start.x)}, ${number(start.y)}), ${number(operation.startTangent)}, 1e-6).splineTo(new Vector2d(${number(operation.x)}, ${number(operation.y)}), ${number(operation.endTangent)}).build().get(0).length()`;
          markers = `        final double length${operationIndex} = ${length};\n` + [...operation.markers].sort((a, b) => a.progress - b.progress).map(marker => {
            const commandIndex = schedule(`devices.marker(${JSON.stringify(marker.id)}, ${operation.stepIndex ?? operationIndex}, ${JSON.stringify(marker.deviceId)}, ${JSON.stringify(marker.command)}, ${number(marker.value ?? 0)})`);
            return `        builder = builder.afterDisp(length${operationIndex} * ${number(marker.progress)}, packet -> { commands.run(${commandIndex}); return false; });`;
          }).join("\n") + "\n";
        }
      }
      switch (operation.type) {
        case "line":
          return markers + `        builder = builder.setTangent(${number(operation.tangent)}).strafeToConstantHeading(new Vector2d(${number(operation.x)}, ${number(operation.y)})${velocityArgument});`;
        case "spline":
          return markers + `        builder = builder.setTangent(${number(operation.startTangent)}).splineToConstantHeading(new Vector2d(${number(operation.x)}, ${number(operation.y)}), ${number(operation.endTangent)}${velocityArgument});`;
        case "turn":
          return `        builder = builder.turn(${number(operation.angle)});`;
        case "wait":
          return `        builder = builder.waitSeconds(${number(operation.seconds)});`;
        case "device": {
          const commandIndex = schedule(`devices.apply(${JSON.stringify(operation.deviceId)}, ${JSON.stringify(operation.command)}, ${number(operation.value ?? 0)})`);
          return `        builder = builder.stopAndAdd(packet -> { commands.run(${commandIndex}); return false; });`;
        }
      }
    })
    .join("\n");
  return licensedJava(`${packageLine}
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import java.util.Arrays;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.PositionPathSeqBuilder;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

// Generated from the same resolved operations used by the desktop worker.
public final class PlannedRoute {
    private PlannedRoute() {}
    public interface DeviceCommand {
        void apply(String deviceId, String command, double value);
        default void marker(String markerId, int stepIndex, String deviceId, String command, double value) {
            apply(deviceId, command, value);
        }
    }
    // Native parallel branches can reach a boundary in different orders. Drain earlier
    // commands first so endpoint markers precede the next move or standalone Stop.
    private static final class OrderedCommands {
        private final java.util.List<Runnable> commands = new java.util.ArrayList<>();
        private int next;
        private boolean failed;
        void add(Runnable command) { commands.add(command); }
        void run(int index) {
            if (failed) return;
            try {
                while (next <= index) commands.get(next++).run();
            } catch (RuntimeException | Error failure) {
                failed = true;
                throw failure;
            }
        }
    }
    public static Pose2d startPose() {
        return new Pose2d(${number(motion.start.x)}, ${number(motion.start.y)}, ${number(motion.start.heading)});
    }
    public static TrajectoryActionBuilder appendTo(TrajectoryActionBuilder builder) {
        ${motion.operations.some(operation => operation.type === 'device' || ((operation.type === 'line' || operation.type === 'spline') && operation.markers?.length))
          ? 'throw new IllegalStateException("This route has device actions. Supply the DeviceCommand handler.");'
          : 'return appendTo(builder, (deviceId, command, value) -> {});'}
    }
    public static TrajectoryActionBuilder appendTo(TrajectoryActionBuilder builder, DeviceCommand devices) {
        final OrderedCommands commands = new OrderedCommands();
${commands.join("\n")}
${operations}
        return builder;
    }
}
`);
}

function generateConfiguration(
  project: Project,
  constraints: ResolvedMotion["constraints"],
): string {
  const constants: string[] = [];
  const add = (type: string, key: string, value: string) =>
    constants.push(`    public static final ${type} ${key} = ${value};`);
  for (const role of WHEEL_ROLES) {
    const motor = project.robot.drive.motors[role];
    const prefix = constantName(role);
    add("String", `${prefix}_NAME`, JSON.stringify(motor.name));
    add("int", `${prefix}_MOTOR_DIRECTION`, String(motor.direction));
    add("int", `${prefix}_ENCODER_DIRECTION`, String(motor.encoder.direction));
  }
  add("String", "IMU_NAME", JSON.stringify(project.robot.imu.name));
  add("String", "LOGO_FACING", JSON.stringify(project.robot.imu.logoFacing));
  add("String", "USB_FACING", JSON.stringify(project.robot.imu.usbFacing));
  const imu = project.robot.imu;
  add("boolean", "USE_ARBITRARY_IMU_MOUNT", String(imu.mountingMode === "arbitrary"));
  for (const axis of ["z", "y", "x"] as const) {
    add("double", `IMU_ROTATION_${axis.toUpperCase()}_DEGREES`, number(imu.rotationDegrees?.[axis] ?? 0));
  }
  const tracking = project.robot.localization.type !== "drive-encoders";
  const pods = tracking ? trackingWheelModel(project.robot.localization.pods, project.robot.geometry.poseOrigin) : [];
  add("boolean", "USE_TRACKING_WHEELS", String(tracking));
  const sourceNames = tracking ? project.robot.localization.pods.map(podHardwareName) : [];
  add("String[]", "POD_NAMES", `new String[]{${sourceNames.map(name => JSON.stringify(name)).join(", ")}}`);
  add("int[]", "POD_DIRECTIONS", `new int[]{${pods.map(pod => String(pod.direction)).join(", ")}}`);
  const arrays = {
    POD_IN_PER_TICK: pods.map(pod => pod.inPerTick),
    POD_COS: pods.map(pod => pod.cos),
    POD_SIN: pods.map(pod => pod.sin),
    POD_OFFSETS: pods.map(pod => pod.signedOffset),
  };
  for (const [key, values] of Object.entries(arrays)) {
    add("double[]", key, `new double[]{${values.map(number).join(", ")}}`);
  }
  for (const key of CALIBRATION_KEYS) {
    const value =
      key === "effectiveTrackWidth"
        ? constraints.effectiveTrackWidth
        : project.calibration[key];
    if (value === null) throw new Error(`Missing calibration value ${key}`);
    add("double", constantName(key), number(value));
  }
  add("double", "LATERAL_MULTIPLIER", number(constraints.lateralMultiplier));
  for (const key of LIMIT_KEYS)
    add("double", constantName(key), number(constraints[key]));
  return `${packageLine}\n// Calibration provenance: ${project.calibration.provenance}. Distances in inches, time in seconds.\npublic final class PlannedRobotConfig {\n    private PlannedRobotConfig() {}\n${constants.join("\n")}\n}\n`;
}

const opMode = `${packageLine}
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "FTC Planner Autonomous", group = "Planner")
public final class PlannedAuto extends LinearOpMode {
    @Override public void runOpMode() {
        try (PlannerMecanumDrive drive = new PlannerMecanumDrive(hardwareMap, PlannedRoute.startPose())) {
            Action route = PlannedRoute.appendTo(drive.actionBuilder(PlannedRoute.startPose())).build();
            telemetry.addLine("Route ready. Place chassis origin at the documented starting pose.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            drive.captureLocalizationBaseline();
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                drive.updatePoseEstimate();
                if (isStopRequested()) break;
                if (!route.run(new TelemetryPacket())) break;
            }
        }
    }
}
`;

export type RoadRunnerExportAssets = {
  pins: typeof import('../../fixtures/ftc/pin.json');
  drive: string;
  trackingMath: string;
};

/** Shared browser/CLI generator; templates are supplied by the host at build/load time. */
export function exportRoadRunnerBundleWithAssets(
  project: Project,
  assets: RoadRunnerExportAssets,
): Record<string, string> {
  const issues = validateProject(project, "export");
  const errors = issues.filter((issue) => issue.severity === "error");
  if (errors.length)
    throw new Error(
      errors.map((issue) => `${issue.path} — ${issue.message}`).join("\n"),
    );
  const resolved = resolveProject(project);
  const { pins, drive, trackingMath } = assets;
  const hasDevices = hasEnabledDevices(project);
  const generatedOpMode = hasDevices ? opMode
    .replace('try (PlannerMecanumDrive drive =', 'try (PlannedDevices devices = new PlannedDevices(hardwareMap);\n             PlannerMecanumDrive drive =')
    .replace('PlannedRoute.appendTo(drive.actionBuilder(PlannedRoute.startPose())).build()', 'PlannedRoute.appendTo(drive.actionBuilder(PlannedRoute.startPose()), (id, command, value) -> {\n                if (opModeIsActive() && !isStopRequested() && !Thread.currentThread().isInterrupted()) devices.apply(id, command, value);\n            }).build()')
    .replace('drive.captureLocalizationBaseline();', 'devices.start();\n            drive.captureLocalizationBaseline();') : opMode;
  const localizationGuide = project.robot.localization.type === "drive-encoders"
    ? "The localizer uses all four drive encoders and the universal IMU."
    : "The localizer uses the configured tracking-wheel encoders and universal IMU. Each pod's rolling direction and signed offset are derived from its position relative to the pose origin. The runtime subtracts rotational wheel travel before solving translation, for both position increments and velocity. Bind each pod to the DcMotorEx hardware-map device for its encoder port. Each pod must use its own encoder channel. A passive pod may use the encoder connector of a drive motor or an open-loop mechanism motor. Use the existing motor's SDK hardware name for the pod source. The localizer reads those devices without setting motor mode, direction, or power. Counts per revolution means decoded counts per tracking wheel revolution, including any gearing. Measure effective diameter and encoder signs on the robot.";
  return licensedBundle({
    ...deviceJavaFiles(project),
    [`${javaDirectory}TrackingWheelMath.java`]: trackingMath,
    [`${javaDirectory}PlannedRoute.java`]: generateRoute(resolved.motion),
    [`${javaDirectory}PlannedRobotConfig.java`]: generateConfiguration(
      project,
      resolved.motion.constraints,
    ),
    [`${javaDirectory}PlannerMecanumDrive.java`]: drive,
    [`${javaDirectory}PlannedAuto.java`]: generatedOpMode,
    "project.ftcplan.json": serializeProject(project),
    "resolved-motion.json": canonicalJson(resolved, 2) + "\n",
    "manifest.json":
      JSON.stringify(
        {
          formatVersion: 1,
          projectHash: projectHash(project),
          configurationHash: configurationHash(project),
          calibration: project.calibration.provenance,
          dependencies: pins,
          warnings: issues.filter((issue) => issue.severity === "warning"),
        },
        null,
        2,
      ) + "\n",
    "INTEGRATION.md": `# Generated robot autonomous\n\nUse the Road Runner quickstart at commit ${pins.quickstartCommit}. Copy this bundle's TeamCode directory into that checkout. The generated classes are confined to the ftcplan package.\n\nThe runtime uses hardware-map names from PlannedRobotConfig. Hub and port references remain wiring notes. Configure those names in the Robot Controller. ${localizationGuide}\n\nBefore pressing Start, place the chassis origin at (${resolved.motion.start.x}, ${resolved.motion.start.y}) inches with heading ${resolved.motion.start.heading} radians, measured counterclockwise from field +X. The OpMode sets this field pose during initialization and captures the encoder and IMU baselines on Start. Stop or failure zeros the drive outputs.\n\nCalibration provenance is **${project.calibration.provenance}**. The example values are assumptions and require robot measurement and Road Runner tuning. Feedforward uses volts, inches/second, and inches/second². Effective track width is a calibrated kinematic parameter. Encoder direction is relative to SDK motor FORWARD counts. RawEncoder removes motor direction before applying encoder direction.\n\nRoad Runner path markers use each move’s arc-length fraction (0 at its start, 1 at its end). Native afterDisp callbacks follow commanded trajectory progress, preserving the continuous motion profile; actual robot tracking can lag the planned trigger location. Same-position markers follow their listed order, and endpoint markers run before a following standalone device command. Physical trigger placement requires robot testing.\n\nPer-move travel speed limits are combined with the drivetrain’s wheel and angular velocity limits. A target travel time supplies a nominal translation speed from the move’s geometric length. The native trajectory profile also applies acceleration and braking, so an actual move can take longer. A Wait step holds for its configured duration.\n\nThe preview describes commanded motion. Physical tracking and calibration require robot testing. ${hasDevices ? "This export includes configured mechanism actions." : "This export contains drivetrain actions only."}\n\n${hasDevices ? deviceIntegrationGuide : ""}`,
  });
}
