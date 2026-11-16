import { WHEEL_ROLES, type Project } from '../project/index.ts';

const javaDirectory = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ftcplan/';
function number(value: number): string {
  if (!Number.isFinite(value)) throw new Error('Cannot export a non-finite device value');
  const literal = String(value);
  return /[.e]/u.test(literal) ? literal : `${literal}.0`;
}
export const hasEnabledDevices = (project: Project) => Boolean(project.robot.devices?.some(device => device.enabled));

export const deviceIntegrationGuide = `## Mechanism devices

Configure hardware-map names in the Robot Controller exactly as entered in the editor. Disabled devices are not bound or commanded. The generated PlannedDevices class configures only enabled devices, checks object identity against drive motors, the IMU and active tracking encoders, and rejects duplicate mechanism hardware aliases.

Motor and continuous-servo outputs initialize at zero. No route device command runs before Start. A standalone device step ends the current motion block. Path-action markers instead change outputs once during a move without splitting the continuous path. Marker progress is a fraction of the attached move's arc length; equal-position markers retain saved order. Settings persist through subsequent driving, turns and waits until changed or stopped. Start a flywheel early on an approach, or use a Wait step when stopped spin-up is intended. Starting velocity control does not wait for measured speed. Preview shows commanded states only; it does not simulate mechanism motion, load, acceleration or readiness.

Motor power and continuous-servo power use -1 to +1 within the configured limit. Flywheel velocity uses output-shaft RPM, converted with the configured decoded encoder counts per output revolution to FTC ticks/second. Include gearing in that count. A null velocity PIDF retains the Robot Controller motor's configured controller coefficients; entered PIDF values use FTC's native ticks/second velocity-loop units. Measure encoder counts and tune the controller on the robot.

Stop, interruption, failure and normal completion attempt to zero all owned motor and continuous-servo outputs independently. Positional servos hold their last position unless a stop position was explicitly configured. That stop position applies only after Start, including normal completion. Positional limits use the logical 0..1 range after the configured servo direction; they do not establish physical clearance or angle calibration. Device mounting markers are visual references and do not change drivetrain localization.
`;

export function deviceJavaFiles(project: Project): Record<string,string> {
  if (!hasEnabledDevices(project)) return {};
  const devices = project.robot.devices!.filter(device => device.enabled);
  const reserved = [...WHEEL_ROLES.map(role => project.robot.drive.motors[role].name),
    ...(project.robot.localization.type === 'drive-encoders' ? [] : project.robot.localization.pods.map(pod => pod.name))];
  const bindings = devices.map(device => {
    const common = `${JSON.stringify(device.id)}, ${JSON.stringify(device.hardwareName)}, ${device.direction}`;
    if (device.kind === 'motor') {
      const pidf = device.velocityPidf ? `new double[]{${[device.velocityPidf.p,device.velocityPidf.i,device.velocityPidf.d,device.velocityPidf.f].map(number).join(', ')}}` : 'null';
      return `            bindMotor(map, ${common}, ${device.mode === 'velocity'}, ${number(device.maxPower)}, ${number(device.countsPerRevolution ?? 0)}, ${number(device.maxRpm ?? 0)}, DcMotor.ZeroPowerBehavior.${device.zeroPowerBehavior}, ${pidf});`;
    }
    if (device.kind === 'servo') return `            bindServo(map, ${common}, ${number(device.minPosition)}, ${number(device.maxPosition)}, ${device.stopPosition === null ? 'null' : number(device.stopPosition)});`;
    return `            bindContinuousServo(map, ${common}, ${number(device.maxPower)});`;
  });
  return {[`${javaDirectory}PlannedDevices.java`]: `package org.firstinspires.ftc.teamcode.ftcplan;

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

/** Explicitly configured mechanism outputs. Commands latch until changed or cleanup. */
public final class PlannedDevices implements AutoCloseable {
    private interface Output {
        void apply(String command, double value);
        void stop(boolean started);
    }
    private final Map<String, Output> outputs = new LinkedHashMap<>();
    private final Set<Object> claimed = Collections.newSetFromMap(new IdentityHashMap<Object, Boolean>());
    private boolean started;
    private boolean closed;

    public PlannedDevices(HardwareMap map) {
        try {
            // Look up reserved devices before acquiring any outputs; aliases must not reconfigure them.
            for (String name : new String[]{${[...new Set(reserved)].map(name => JSON.stringify(name)).join(', ')}})
                claimed.add(map.get(DcMotorEx.class, name));
            claimed.add(map.get(IMU.class, ${JSON.stringify(project.robot.imu.name)}));
${bindings.join('\n')}
        } catch (RuntimeException | Error error) {
            close();
            throw error;
        }
    }

    public void start() {
        if (closed) throw new IllegalStateException("Device controller is closed");
        started = true;
    }

    public void apply(String id, String command, double value) {
        if (!started || closed) throw new IllegalStateException("Device commands require an active started controller");
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Non-finite device command");
        Output output = outputs.get(id);
        if (output == null) throw new IllegalArgumentException("Unknown or disabled device: " + id);
        output.apply(command, value);
    }

    private void claim(String id, Object device, Output output) {
        if (outputs.containsKey(id)) throw new IllegalArgumentException("Duplicate device id: " + id);
        if (device == null || !claimed.add(device)) throw new IllegalArgumentException("Device aliases an existing motor, sensor or mechanism: " + id);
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

    private void bindMotor(HardwareMap map, String id, String name, int sign, final boolean velocity,
            final double maxPower, final double counts, final double maxRpm,
            DcMotor.ZeroPowerBehavior zeroBehavior, double[] pidf) {
        final DcMotorEx motor = map.get(DcMotorEx.class, name);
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
                try { if (velocity) motor.setVelocity(0); }
                finally { motor.setPower(0); }
            }
        };
        claim(id, motor, output);
        motor.setPower(0);
        motor.setDirection(direction(sign));
        motor.setZeroPowerBehavior(zeroBehavior);
        motor.setMode(velocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (velocity) {
            motor.setVelocity(0);
            if (pidf != null) motor.setVelocityPIDFCoefficients(pidf[0], pidf[1], pidf[2], pidf[3]);
        }
    }

    private void bindContinuousServo(HardwareMap map, String id, String name, int sign, final double maxPower) {
        final CRServo servo = map.get(CRServo.class, name);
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

    private void bindServo(HardwareMap map, String id, String name, int sign,
            final double minimum, final double maximum, final Double stopPosition) {
        final Servo servo = map.get(Servo.class, name);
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
        for (Output output : outputs.values()) {
            try { output.stop(started); } catch (RuntimeException ignored) { }
        }
    }
}
`};
}
