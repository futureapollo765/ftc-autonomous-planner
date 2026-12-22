import { licensedJava } from '../export/license.ts';
import type { Project } from '../project/index.ts';
import { groupOutputs, sharedMotorPod } from '../project/devices.ts';

const javaDirectory = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
function number(value: number): string {
  if (!Number.isFinite(value)) throw new Error('Cannot export a non-finite device value');
  const literal = String(value);
  return /[.e]/u.test(literal) ? literal : `${literal}.0`;
}
export const hasEnabledDevices = (project: Project) => Boolean(project.robot.devices?.some(device => device.enabled));

export const deviceIntegrationGuide = `## Mechanism devices

Configure hardware-map names in the Robot Controller exactly as entered in the editor. The generated PlannedDevices class binds enabled mechanisms and protects drivetrain and sensor objects from accidental motor commands. A passive tracking pod may share a REV motor channel with an open-loop mechanism when both use the same SDK hardware name and the same explicit hub and port. Enter the channel once in the Robot Controller configuration. The pod reads that channel's encoder pins and the motor uses its power socket. Velocity-controlled mechanisms require their own motor encoder.

An actuator group accepts one universal call such as \`devices.apply(groupId, "power", 1.0)\` or \`devices.apply(groupId, "stop", 0.0)\`. The project lists stable group IDs under robot.actuatorGroups. Group input ranges from −1 to +1. Power outputs and velocity motors multiply that input by their signed scale and configured maximum power or RPM. A positional servo interpolates between its two recorded positions. A zero input sends it to the midpoint. Group STOP uses its configured stop position or holds its previous target when that position is unset. An individual command can subsequently override that member. A failure during dispatch stops all owned outputs.

Motor and continuous-servo outputs initialize at zero. No route device command runs before Start. A standalone device step ends the current motion block. Path-action markers instead change outputs once during a move without splitting the continuous path. Marker progress is a fraction of the attached move's arc length; equal-position markers retain saved order. Settings persist through subsequent driving, turns and waits until changed or stopped. Start a flywheel early on an approach, or use a Wait step when stopped spin-up is intended. Starting velocity control does not wait for measured speed. Preview shows commanded states only; it does not simulate mechanism motion, load, acceleration or readiness.

Motor power and continuous-servo power use -1 to +1 within the configured limit. Flywheel velocity uses output-shaft RPM, converted with the configured decoded encoder counts per output revolution to FTC ticks/second. Include gearing in that count. A null velocity PIDF retains the Robot Controller motor's configured controller coefficients; entered PIDF values use FTC's native ticks/second velocity-loop units. Measure encoder counts and tune the controller on the robot.

Stop, interruption, failure and normal completion attempt to zero all owned motor and continuous-servo outputs independently. Positional servos hold their last position unless a stop position was explicitly configured. That stop position applies only after Start, including normal completion. Positional limits use the logical 0..1 range after the configured servo direction; they do not establish physical clearance or angle calibration. Device mounting markers are visual references and do not change drivetrain localization.
`;

export function deviceJavaFiles(project: Project, includeEmpty = false): Record<string,string> {
  if (!includeEmpty && !hasEnabledDevices(project)) return {};
  const devices = (project.robot.devices ?? []).filter(device => device.enabled);
  const bindings = devices.map(device => {
    const common = `${JSON.stringify(device.id)}, ${JSON.stringify(device.hardwareName)}, ${device.direction}`;
    if (device.kind === 'motor') {
      const pidf = device.velocityPidf ? `new double[]{${[device.velocityPidf.p,device.velocityPidf.i,device.velocityPidf.d,device.velocityPidf.f].map(number).join(', ')}}` : 'null';
      return `            bindMotor(map, ${common}, ${device.mode === 'velocity'}, ${number(device.maxPower)}, ${number(device.countsPerRevolution ?? 0)}, ${number(device.maxRpm ?? 0)}, DcMotor.ZeroPowerBehavior.${device.zeroPowerBehavior}, ${pidf}, ${!!sharedMotorPod(project, device)});`;
    }
    if (device.kind === 'servo') return `            bindServo(map, ${common}, ${number(device.minPosition)}, ${number(device.maxPosition)}, ${device.stopPosition === null ? 'null' : number(device.stopPosition)});`;
    return `            bindContinuousServo(map, ${common}, ${number(device.maxPower)});`;
  });
  const groups = project.robot.actuatorGroups ?? [];
  const groupCases = groups.map(group => {
    const members = groupOutputs(project, group);
    if (!members.length || members.length !== group.members.length) throw new Error(`Incomplete actuator group: ${group.id}`);
    const stop = members.map(member => `                    outputs.get(${JSON.stringify(member.deviceId)}).stop(true);`);
    const drive = members.map(member => {
      const target = member.command === 'position'
        ? `groupPosition(value, ${number(member.negative)}, ${number(member.positive)})`
        : `value * ${number(member.factor)}`;
      return `                    outputs.get(${JSON.stringify(member.deviceId)}).apply("${member.command}", ${target});`;
    });
    return [`            case ${JSON.stringify(group.id)}:`, '                if ("stop".equals(command)) {', ...stop,
      '                } else {', '                    if (!"power".equals(command)) throw new IllegalArgumentException("Actuator group requires power or stop");',
      '                    range(value, -1.0, 1.0);', ...drive, '                }', '                return;'].join('\n');
  });
  const groupDispatch = groupCases.length ? `
            switch (id) {
${groupCases.join('\n')}
            }` : '';
  const pedro = project.exportTarget === 'pedro-3.0';
  const configImport = `import static org.firstinspires.ftc.teamcode.ftcplan.${pedro ? 'PlannedPedroConfig' : 'PlannedRobotConfig'}.*;\n`;
  const driveNames = pedro ? 'MOTOR_NAMES.clone()' : 'new String[]{FRONT_LEFT_NAME, BACK_LEFT_NAME, BACK_RIGHT_NAME, FRONT_RIGHT_NAME}';
  const encoderNames = pedro ? 'POD_SOURCE_NAMES' : 'POD_NAMES';
  const reservations = `            // Reserve the channels used by the active hardware configuration.
            for (String name : ${driveNames}) claimed.add(required(map, DcMotorEx.class, name));
            if (USE_TRACKING_WHEELS) {
                for (String name : ${encoderNames}.clone()) reservePod(map, name);
            }
            claimed.add(required(map, IMU.class, IMU_NAME));`;
  return {[`${javaDirectory}PlannedDevices.java`]: licensedJava(`package org.firstinspires.ftc.teamcode.ftcplan;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CancellationException;
${configImport}

/** Explicitly configured mechanism outputs. Commands latch until changed or cleanup. */
public final class PlannedDevices implements AutoCloseable {
    interface DeviceLookup {
        <T> T get(Class<T> type, String name);
    }

    private interface Output {
        void apply(String command, double value);
        void stop(boolean started);
    }
    private final Map<String, Output> outputs = new LinkedHashMap<>();
    private final Set<Object> claimed = Collections.newSetFromMap(new IdentityHashMap<Object, Boolean>());
    private final Map<Object, String> trackingPods = new IdentityHashMap<>();
    private boolean started;
    private boolean closed;

    public PlannedDevices(HardwareMap map) {
        this(new DeviceLookup() {
            @Override public <T> T get(Class<T> type, String name) {
                return map.get(type, name);
            }
        });
    }

    PlannedDevices(DeviceLookup map) {
        try {
${reservations}
${bindings.join('\n')}
        } catch (RuntimeException | Error error) {
            closeAfterFailure(error);
            throw error;
        }
    }

    private void reservePod(DeviceLookup map, String name) {
        DcMotorEx pod = required(map, DcMotorEx.class, name);
        if (trackingPods.put(pod, name) != null)
            throw new IllegalArgumentException("Tracking pods alias the same motor encoder: " + name);
    }

    private static <T> T required(DeviceLookup map, Class<T> type, String name) {
        try {
            T device = map.get(type, name);
            if (device == null) throw new IllegalArgumentException("Device not found");
            return device;
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            throw new IllegalArgumentException("Required " + type.getSimpleName() + " '" + name
                    + "' missing/wrong type in the active robot configuration", error);
        }
    }

    public void start() {
        if (closed) throw new IllegalStateException("Device controller is closed");
        started = true;
    }

    public void apply(String id, String command, double value) {
        if (!started || closed) throw new IllegalStateException("Device commands require an active started controller");
        try {
            if (!Double.isFinite(value)) throw new IllegalArgumentException("Non-finite device command");${groupDispatch}
            Output output = outputs.get(id);
            if (output == null) throw new IllegalArgumentException("Unknown or disabled device: " + id);
            output.apply(command, value);
        } catch (RuntimeException | Error error) {
            closeAfterFailure(error);
            throw error;
        }
    }

${groups.some(group => group.members.some(member => 'position' in member)) ? `    private static double groupPosition(double input, double negative, double positive) {
        if (input == -1.0) return negative;
        if (input == 1.0) return positive;
        double target = negative + (positive - negative) * ((input + 1.0) / 2.0);
        return Math.min(Math.max(negative, positive), Math.max(Math.min(negative, positive), target));
    }

` : ''}    private void claim(String id, Object device, Output output) {
        claim(id, device, output, null);
    }

    private void claim(String id, Object device, Output output, String allowedPodName) {
        if (outputs.containsKey(id)) throw new IllegalArgumentException("Duplicate device id: " + id);
        String podName = trackingPods.get(device);
        if (device == null || (podName != null && !podName.equals(allowedPodName)) || !claimed.add(device))
            throw new IllegalArgumentException("Device aliases an existing motor, sensor or mechanism: " + id);
        outputs.put(id, output);
    }

    private static DcMotorSimple.Direction direction(int sign) {
        if (sign != 1 && sign != -1) throw new IllegalArgumentException("Invalid device direction");
        return sign == 1 ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
    }

    private static void range(double value, double minimum, double maximum) {
        if (!Double.isFinite(value) || value < minimum || value > maximum)
            throw new IllegalArgumentException("Device command exceeds configured limits");
    }

    private void bindMotor(DeviceLookup map, String id, String name, int sign, final boolean velocity,
            final double maxPower, final double counts, final double maxRpm,
            DcMotor.ZeroPowerBehavior zeroBehavior, double[] pidf, boolean sharesPod) {
        final DcMotorEx motor = required(map, DcMotorEx.class, name);
        Output output = new Output() {
            public void apply(String command, double value) {
                if ("stop".equals(command)) { stop(true); return; }
                if (velocity && "velocity".equals(command)) {
                    range(value, -maxRpm, maxRpm);
                    double ticksPerSecond = value * counts / 60.0;
                    if (!Double.isFinite(ticksPerSecond)) throw new IllegalArgumentException("Velocity conversion overflow");
                    motor.setVelocity(ticksPerSecond);
                } else if (!velocity && "power".equals(command)) {
                    range(value, -maxPower, maxPower);
                    motor.setPower(value);
                } else throw new IllegalArgumentException("Command is incompatible with motor mode");
            }
            public void stop(boolean ignored) {
                // Try both operations even if a disconnected controller rejects one.
                RuntimeException failure = null;
                if (velocity) {
                    try { motor.setVelocity(0); } catch (RuntimeException error) { failure = error; }
                }
                try { motor.setPower(0); } catch (RuntimeException error) { failure = combine(failure, error); }
                if (failure != null) throw failure;
            }
        };
        claim(id, motor, output, sharesPod && !velocity ? name : null);
        motor.setPower(0);
        motor.setDirection(direction(sign));
        motor.setZeroPowerBehavior(zeroBehavior);
        motor.setMode(velocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (velocity) {
            motor.setVelocity(0);
            if (pidf != null) motor.setVelocityPIDFCoefficients(pidf[0], pidf[1], pidf[2], pidf[3]);
        }
    }

    private void bindContinuousServo(DeviceLookup map, String id, String name, int sign, final double maxPower) {
        final CRServo servo = required(map, CRServo.class, name);
        claim(id, servo, new Output() {
            public void apply(String command, double value) {
                if ("stop".equals(command)) { stop(true); return; }
                if (!"power".equals(command)) throw new IllegalArgumentException("Continuous servo requires a power command");
                range(value, -maxPower, maxPower);
                servo.setPower(value);
            }
            public void stop(boolean ignored) { servo.setPower(0); }
        });
        servo.setPower(0);
        servo.setDirection(direction(sign));
    }

    private void bindServo(DeviceLookup map, String id, String name, int sign,
            final double minimum, final double maximum, final Double stopPosition) {
        final Servo servo = required(map, Servo.class, name);
        claim(id, servo, new Output() {
            public void apply(String command, double value) {
                if ("stop".equals(command)) {
                    if (stopPosition == null) throw new IllegalArgumentException("No stop position configured for servo");
                    stop(true); return;
                }
                if (!"position".equals(command)) throw new IllegalArgumentException("Positional servo requires a position command");
                range(value, minimum, maximum);
                servo.setPosition(value);
            }
            public void stop(boolean active) { if (active && stopPosition != null) servo.setPosition(stopPosition); }
        });
        servo.setDirection(sign == 1 ? Servo.Direction.FORWARD : Servo.Direction.REVERSE);
        // A positional servo receives no target until a route action after Start.
    }

    @Override public void close() {
        if (closed) return;
        closed = true;
        RuntimeException failure = null;
        for (Output output : outputs.values()) {
            try {
                output.stop(started);
            } catch (RuntimeException error) {
                failure = combine(failure, error);
            }
        }
        if (failure != null) throw failure;
    }

    // SDK stop signals take priority. Keep other controller failures for diagnostics.
    private static RuntimeException combine(RuntimeException first, RuntimeException next) {
        if (first == null || first == next) return next;
        if (isStopSignal(next) && !isStopSignal(first)) {
            next.addSuppressed(first);
            return next;
        }
        first.addSuppressed(next);
        return first;
    }

    private void closeAfterFailure(Throwable error) {
        try {
            close();
        } catch (RuntimeException stopError) {
            if (isStopSignal(stopError) && !isStopSignal(error)) {
                stopError.addSuppressed(error);
                throw stopError;
            }
            if (error != stopError) error.addSuppressed(stopError);
        }
    }

    private static boolean isStopSignal(Throwable error) {
        return error instanceof OpModeManagerImpl.ForceStopException
                || error instanceof CancellationException;
    }
}
`)};
}
