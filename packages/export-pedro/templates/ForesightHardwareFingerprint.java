package org.firstinspires.ftc.teamcode.ftcplan;

import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.ftcplan.PlannedPedroConfig.*;

/** Signature of the active hardware/localization model, independent of tuning gains or arming. */
public final class ForesightHardwareFingerprint {
    private ForesightHardwareFingerprint() { }

    public static String current() {
        try {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            DataOutputStream out = new DataOutputStream(bytes);
            out.writeUTF(SAVED_PROFILE_ID.toUpperCase(Locale.ROOT) + " Foresight profile 1; Pedro 3.0.2");
            strings(out, MOTOR_NAMES.clone());
            ints(out, MOTOR_DIRECTIONS.clone());
            out.writeUTF(IMU_NAME);
            out.writeUTF(captureImuMount().description());
            boolean tracking = USE_TRACKING_WHEELS;
            out.writeBoolean(tracking);
            if (tracking) {
                strings(out, POD_SOURCE_NAMES.clone());
                ints(out, POD_DIRECTIONS.clone());
                doubles(out, POD_IN_PER_TICK.clone());
                doubles(out, POD_COS.clone());
                doubles(out, POD_SIN.clone());
                doubles(out, POD_OFFSETS.clone());
            } else {
                ints(out, ENCODER_DIRECTIONS.clone());
                out.writeDouble(IN_PER_TICK);
                out.writeDouble(LATERAL_MULTIPLIER);
            }
            out.flush();
            byte[] digest = MessageDigest.getInstance("SHA-256").digest(bytes.toByteArray());
            StringBuilder hex = new StringBuilder(64);
            for (byte value : digest) {
                int unsigned = value & 255;
                hex.append(Character.forDigit(unsigned >>> 4, 16));
                hex.append(Character.forDigit(unsigned & 15, 16));
            }
            return hex.toString();
        } catch (IOException | NoSuchAlgorithmException failure) {
            throw new IllegalStateException("Unable to fingerprint Foresight hardware", failure);
        }
    }

    private static void strings(DataOutputStream out, String[] values) throws IOException {
        out.writeInt(values.length);
        for (String value : values) out.writeUTF(value);
    }

    private static void ints(DataOutputStream out, int[] values) throws IOException {
        out.writeInt(values.length);
        for (int value : values) out.writeInt(value);
    }

    private static void doubles(DataOutputStream out, double[] values) throws IOException {
        out.writeInt(values.length);
        for (double value : values) out.writeDouble(value);
    }
}
