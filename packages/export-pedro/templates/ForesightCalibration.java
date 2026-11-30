package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.Set;

/**
 * A complete official Foresight AutoTune result, tied to one hardware/localization fingerprint.
 * No assumed defaults or run authorization are persisted. Units are Pedro inches, seconds and radians.
 */
public final class ForesightCalibration {
    public static final String MAX_FORWARD_VELOCITY = "maxAchievableForwardVelocity";
    public static final String MAX_STRAFE_VELOCITY = "maxAchievableStrafeVelocity";
    public static final String FORWARD_DECELERATION = "naturalForwardDeceleration";
    public static final String STRAFE_DECELERATION = "naturalStrafeDeceleration";
    public static final String HEADING_LINEAR_BRAKE = "headingBrakingLinearCoefficient";
    public static final String HEADING_QUADRATIC_BRAKE = "headingBrakingQuadraticCoefficient";
    public static final String HEADING_P = "heading kP";
    public static final String FORWARD_LINEAR_BRAKE = "forwardBrakingLinearCoefficient";
    public static final String FORWARD_QUADRATIC_BRAKE = "forwardBrakingQuadraticCoefficient";
    public static final String STRAFE_LINEAR_BRAKE = "strafeBrakingLinearCoefficient";
    public static final String STRAFE_QUADRATIC_BRAKE = "strafeBrakingQuadraticCoefficient";
    public static final String FORWARD_PRIMARY_P = "forwardTranslational Primary kP";
    public static final String FORWARD_SECONDARY_P = "forwardTranslational Secondary kP";
    public static final String STRAFE_PRIMARY_P = "strafeTranslational Primary kP";
    public static final String STRAFE_SECONDARY_P = "strafeTranslational Secondary kP";
    public static final String COAST_KV = "coast kV";
    public static final String BRAKE_KV = "brake kV";

    public static final Set<String> REQUIRED_KEYS = Collections.unmodifiableSet(new LinkedHashSet<>(
            Arrays.asList(MAX_FORWARD_VELOCITY, MAX_STRAFE_VELOCITY,
                    FORWARD_DECELERATION, STRAFE_DECELERATION,
                    HEADING_LINEAR_BRAKE, HEADING_QUADRATIC_BRAKE, HEADING_P,
                    FORWARD_LINEAR_BRAKE, FORWARD_QUADRATIC_BRAKE,
                    STRAFE_LINEAR_BRAKE, STRAFE_QUADRATIC_BRAKE,
                    FORWARD_PRIMARY_P, FORWARD_SECONDARY_P,
                    STRAFE_PRIMARY_P, STRAFE_SECONDARY_P, COAST_KV, BRAKE_KV)));

    private static final Set<String> POSITIVE_KEYS = Collections.unmodifiableSet(new LinkedHashSet<>(
            Arrays.asList(MAX_FORWARD_VELOCITY, MAX_STRAFE_VELOCITY,
                    FORWARD_DECELERATION, STRAFE_DECELERATION, HEADING_P,
                    FORWARD_PRIMARY_P, FORWARD_SECONDARY_P, STRAFE_PRIMARY_P, STRAFE_SECONDARY_P)));
    private static final Set<String> METADATA_KEYS = Collections.unmodifiableSet(new LinkedHashSet<>(
            Arrays.asList("schema", "hardwareFingerprint", "fullPower", "complete", "timestampMillis")));
    private static final Object SAVE_LOCK = new Object();
    private static final long MAX_FILE_BYTES = 64 * 1024;

    private final String hardwareFingerprint;
    private final long timestampMillis;
    private final Map<String, Double> results;

    private ForesightCalibration(String fingerprint, long timestamp, Map<String, Double> measured) {
        hardwareFingerprint = validateFingerprint(fingerprint);
        if (timestamp <= 0) throw new IllegalArgumentException("Calibration timestamp must be positive");
        if (measured == null || !measured.keySet().equals(REQUIRED_KEYS)) {
            throw new IllegalArgumentException("Calibration requires exactly all 17 official AutoTune results");
        }
        Map<String, Double> copy = new LinkedHashMap<>();
        for (String key : REQUIRED_KEYS) {
            Double value = measured.get(key);
            if (value == null || !Double.isFinite(value)) {
                throw new IllegalArgumentException("Non-finite/missing AutoTune result: " + key);
            }
            if (POSITIVE_KEYS.contains(key) && value <= 0) {
                throw new IllegalArgumentException("AutoTune result must be positive: " + key);
            }
            // Official regression fits can contain signed brake/feedforward coefficients.
            // Preserve their native units/signs; reject non-finite fits above.
            copy.put(key, value);
        }
        timestampMillis = timestamp;
        results = Collections.unmodifiableMap(copy);
    }

    public static ForesightCalibration fromResults(String hardwareFingerprint, Map<String, Double> measured) {
        return new ForesightCalibration(hardwareFingerprint, System.currentTimeMillis(), measured);
    }

    public String fingerprint() { return hardwareFingerprint; }
    public long timestampMillis() { return timestampMillis; }
    public Map<String, Double> results() { return results; }

    public double value(String key) {
        Double result = results.get(key);
        if (result == null) throw new IllegalArgumentException("Unknown calibration result: " + key);
        return result;
    }

    /** Updates measured tuning only; path, end tolerances, limits and timeout stay in base. */
    public ForesightConfig applyTo(ForesightConfig base) {
        if (base == null) throw new IllegalArgumentException("Foresight base configuration is required");
        base.maxAchievableForwardVelocity.set(value(MAX_FORWARD_VELOCITY));
        base.maxAchievableStrafeVelocity.set(value(MAX_STRAFE_VELOCITY));
        base.naturalForwardDeceleration.set(value(FORWARD_DECELERATION));
        base.naturalStrafeDeceleration.set(value(STRAFE_DECELERATION));
        base.headingFeedback.set(Controller.proportional(value(HEADING_P)));
        base.forwardTranslational.set(Controller.piecewise(
                Controller.proportional(value(FORWARD_SECONDARY_P)))
                .put(2.5, Controller.proportional(value(FORWARD_PRIMARY_P))));
        base.strafeTranslational.set(Controller.piecewise(
                Controller.proportional(value(STRAFE_SECONDARY_P)))
                .put(2.5, Controller.proportional(value(STRAFE_PRIMARY_P))));
        base.linearBrakeCoefficients.set(Matrix.diag(value(FORWARD_LINEAR_BRAKE), value(STRAFE_LINEAR_BRAKE)));
        base.quadraticBrakeCoefficients.set(Matrix.diag(value(FORWARD_QUADRATIC_BRAKE), value(STRAFE_QUADRATIC_BRAKE)));
        base.headingBrakeCoefficients.set(Vector2D.cartesian(value(HEADING_LINEAR_BRAKE), value(HEADING_QUADRATIC_BRAKE)));
        base.coast.set(Controller.proportionalFeedforward(value(COAST_KV)));
        base.brake.set(Controller.proportionalFeedforward(value(BRAKE_KV)));
        return base;
    }

    /** Writes a complete profile, fsyncs a sibling temporary file, then replaces atomically on Android/Linux. */
    public void save(File target) throws IOException {
        if (target == null) throw new IOException("Calibration target is required");
        Properties properties = properties();
        synchronized (SAVE_LOCK) {
            File destination = target.getAbsoluteFile();
            File parent = destination.getParentFile();
            if (parent == null || (!parent.isDirectory() && !parent.mkdirs())) {
                throw new IOException("Cannot create calibration directory: " + parent);
            }
            if (destination.exists() && !destination.isFile()) {
                throw new IOException("Calibration target is not a file: " + destination);
            }
            File temporary = new File(parent, destination.getName() + ".new");
            boolean created = false;
            try {
                try (FileOutputStream output = new FileOutputStream(temporary)) {
                    created = true;
                    properties.store(output, "Complete Foresight AutoTune at full motor power; schema 1");
                    output.flush();
                    output.getFD().sync();
                }
                if (!temporary.renameTo(destination)) {
                    throw new IOException("Cannot atomically replace calibration: " + destination);
                }
                created = false;
            } finally {
                // A leftover .new is never loaded as a measured profile.
                if (created) temporary.delete();
            }
        }
    }

    /** Never falls back to a temporary, partial, stale, or assumed calibration. */
    public static ForesightCalibration load(File target, String expectedFingerprint) throws IOException {
        try {
            String expected = validateFingerprint(expectedFingerprint);
            if (target == null || !target.isFile() || target.length() > MAX_FILE_BYTES) {
                throw new IOException("Missing/oversized calibration file: " + target);
            }
            Properties properties = new UniqueProperties();
            try (FileInputStream input = new FileInputStream(target)) {
                properties.load(input);
            }
            Set<String> expectedKeys = new LinkedHashSet<>(REQUIRED_KEYS);
            expectedKeys.addAll(METADATA_KEYS);
            if (!properties.stringPropertyNames().equals(expectedKeys)) {
                throw new IllegalArgumentException("Calibration has missing or unknown keys");
            }
            if (!"1".equals(properties.getProperty("schema"))
                    || !"true".equals(properties.getProperty("complete"))
                    || Double.parseDouble(properties.getProperty("fullPower")) != 1.0) {
                throw new IllegalArgumentException("Calibration must be complete schema 1 measured at full power");
            }
            String fingerprint = validateFingerprint(properties.getProperty("hardwareFingerprint"));
            if (!expected.equals(fingerprint)) {
                throw new IllegalArgumentException("Calibration hardware/localization fingerprint is stale");
            }
            long timestamp = Long.parseLong(properties.getProperty("timestampMillis"));
            Map<String, Double> values = new LinkedHashMap<>();
            for (String key : REQUIRED_KEYS) values.put(key, Double.parseDouble(properties.getProperty(key)));
            return new ForesightCalibration(fingerprint, timestamp, values);
        } catch (IllegalArgumentException failure) {
            throw new IOException("Invalid Foresight calibration: " + failure.getMessage(), failure);
        }
    }

    private Properties properties() {
        Properties properties = new Properties();
        properties.setProperty("schema", "1");
        properties.setProperty("hardwareFingerprint", hardwareFingerprint);
        properties.setProperty("fullPower", "1.0");
        properties.setProperty("complete", "true");
        properties.setProperty("timestampMillis", Long.toString(timestampMillis));
        for (String key : REQUIRED_KEYS) properties.setProperty(key, Double.toString(value(key)));
        return properties;
    }

    private static String validateFingerprint(String value) {
        if (value == null || !value.matches("[0-9a-fA-F]{64}")) {
            throw new IllegalArgumentException("Hardware fingerprint must be a 64-character SHA-256 hex string");
        }
        return value.toLowerCase(Locale.ROOT);
    }

    private static final class UniqueProperties extends Properties {
        private static final long serialVersionUID = 1L;
        @Override public synchronized Object put(Object key, Object value) {
            if (containsKey(key)) throw new IllegalArgumentException("Duplicate calibration key: " + key);
            return super.put(key, value);
        }
    }
}
