package org.firstinspires.ftc.teamcode.ftcplan;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.CancellationException;

/** Named hardware lookup with read-only active-configuration diagnostics on failure. */
public final class PlannerHardwareLookup {
    private PlannerHardwareLookup() { }

    /**
     * trackingEncoder describes the frozen active localizer schema, not a live mode
     * switch. Successful lookups perform no inventory work and never alter a device.
     */
    public static <T> T required(HardwareMap map, Class<T> type, String name,
                                 boolean trackingEncoder) {
        try {
            T device = map.get(type, name);
            if (device == null) throw new IllegalArgumentException("Device not found");
            return device;
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            String message = "Required " + type.getSimpleName() + " '" + name
                    + "' is missing/wrong type in the active Robot Controller configuration.";
            if (trackingEncoder && DcMotorEx.class.equals(type)) {
                message += " Tracking-wheel mode requires this encoder source as a DcMotorEx."
                        + " Configured DcMotorEx names: " + motorNames(map) + "."
                        + " Set POD_SOURCE_NAMES to the actual configured encoder-source names;"
                        + " planner labels do not create Robot Controller devices."
                        + " A direct REV encoder socket is read through its associated"
                        + " motor-channel configuration name. Verify its real wiring/name,"
                        + " then STOP and INIT again. Localization has not been changed.";
            }
            throw new IllegalArgumentException(message, error);
        }
    }

    private static String motorNames(HardwareMap map) {
        try {
            Set<String> names = new TreeSet<>();
            for (DcMotorEx motor : map.getAll(DcMotorEx.class)) {
                names.addAll(map.getNamesOf(motor));
            }
            return names.isEmpty() ? "(none)" : names.toString();
        } catch (RuntimeException error) {
            if (isStopSignal(error)) throw error;
            return "(inventory unavailable: " + error.getClass().getSimpleName() + ")";
        }
    }

    private static boolean isStopSignal(RuntimeException error) {
        return error instanceof OpModeManagerImpl.ForceStopException
                || error instanceof CancellationException;
    }
}
