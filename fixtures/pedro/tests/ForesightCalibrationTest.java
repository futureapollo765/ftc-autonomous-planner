package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Properties;

import static org.firstinspires.ftc.teamcode.ftcplan.ForesightCalibration.*;
import static org.junit.Assert.*;

/** Synthetic official-result units and file transactions; no robot or Android APIs are used. */
public class ForesightCalibrationTest {
    private static final String FINGERPRINT =
            "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    private static final String OTHER_FINGERPRINT =
            "1123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    private static final double EPS = 1e-12;

    @Rule public TemporaryFolder temporary = new TemporaryFolder();

    static Map<String, Double> measured() {
        Map<String, Double> values = new LinkedHashMap<>();
        values.put(MAX_FORWARD_VELOCITY, 48.0);
        values.put(MAX_STRAFE_VELOCITY, 42.0);
        values.put(FORWARD_DECELERATION, 32.0);
        values.put(STRAFE_DECELERATION, 27.0);
        values.put(HEADING_LINEAR_BRAKE, .12);
        values.put(HEADING_QUADRATIC_BRAKE, .08);
        values.put(HEADING_P, 1.75);
        values.put(FORWARD_LINEAR_BRAKE, .07);
        values.put(FORWARD_QUADRATIC_BRAKE, .009);
        values.put(STRAFE_LINEAR_BRAKE, .09);
        values.put(STRAFE_QUADRATIC_BRAKE, .013);
        values.put(FORWARD_PRIMARY_P, .14);
        values.put(FORWARD_SECONDARY_P, .06);
        values.put(STRAFE_PRIMARY_P, .16);
        values.put(STRAFE_SECONDARY_P, .08);
        values.put(COAST_KV, .023);
        values.put(BRAKE_KV, .031);
        return values;
    }

    @Test public void completeMeasuredProfileRoundTripsWithoutLosingUnitsOrMetadata() throws Exception {
        ForesightCalibration original = fromResults(FINGERPRINT, measured());
        File target = new File(temporary.getRoot(), "calibration.properties");
        original.save(target);
        ForesightCalibration loaded = load(target, FINGERPRINT);
        assertEquals(17, loaded.results().size());
        assertEquals(measured(), loaded.results());
        assertEquals(FINGERPRINT, loaded.fingerprint());
        assertEquals(original.timestampMillis(), loaded.timestampMillis());
        assertFalse(new File(target.getPath() + ".new").exists());
        Properties stored = read(target);
        assertEquals("1", stored.getProperty("schema"));
        assertEquals("1.0", stored.getProperty("fullPower"));
        assertEquals("true", stored.getProperty("complete"));
        assertEquals(22, stored.size());
    }

    @Test public void measuredInputAndExposedResultsCannotMutateTheProfile() {
        Map<String, Double> input = measured();
        ForesightCalibration profile = fromResults(FINGERPRINT, input);
        input.clear();
        assertEquals(48, profile.value(MAX_FORWARD_VELOCITY), 0);
        assertThrows(UnsupportedOperationException.class,
                () -> profile.results().put(HEADING_P, 99.0));
        assertThrows(UnsupportedOperationException.class, () -> REQUIRED_KEYS.clear());
        assertThrows(IllegalArgumentException.class, () -> profile.value("assumedFallback"));
    }

    @Test public void incompleteExtraAndNonfiniteResultMapsCannotCreateCalibration() {
        Map<String, Double> incomplete = measured();
        incomplete.remove(STRAFE_SECONDARY_P);
        assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, incomplete));
        Map<String, Double> extra = measured();
        extra.put("not an official result", 1.0);
        assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, extra));
        assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, null));
        for (String key : REQUIRED_KEYS) {
            for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                Map<String, Double> badFit = measured();
                badFit.put(key, invalid);
                assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, badFit));
            }
        }
    }

    @Test public void nonpositiveSpeedsDecelerationsAndFeedbackAreRejected() {
        for (String key : new String[] {MAX_FORWARD_VELOCITY, MAX_STRAFE_VELOCITY,
                FORWARD_DECELERATION, STRAFE_DECELERATION, HEADING_P,
                FORWARD_PRIMARY_P, FORWARD_SECONDARY_P, STRAFE_PRIMARY_P, STRAFE_SECONDARY_P}) {
            for (double invalid : new double[] {0, -1}) {
                Map<String, Double> bad = measured();
                bad.put(key, invalid);
                assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, bad));
            }
        }
    }

    @Test public void nativeSignedRegressionCoefficientsArePreservedRatherThanClipped() throws Exception {
        Map<String, Double> fit = measured();
        fit.put(HEADING_LINEAR_BRAKE, -.01);
        fit.put(FORWARD_LINEAR_BRAKE, -.02);
        fit.put(STRAFE_LINEAR_BRAKE, 0.0);
        fit.put(COAST_KV, -.03);
        ForesightCalibration profile = fromResults(FINGERPRINT, fit);
        File target = new File(temporary.getRoot(), "signed.properties");
        profile.save(target);
        assertEquals(fit, load(target, FINGERPRINT).results());
    }

    @Test public void signedTestCoefficientsSurviveStorageAndControllerOverlay() throws Exception {
        Map<String, Double> fit = measured();
        fit.put(HEADING_QUADRATIC_BRAKE, -0.007);
        fit.put(STRAFE_LINEAR_BRAKE, -0.006);
        File target = new File(temporary.getRoot(), "test-signed.properties");
        fromResults(FINGERPRINT, fit).save(target);
        ForesightCalibration loaded = load(target, FINGERPRINT);
        assertEquals(Double.doubleToLongBits(-0.007),
                Double.doubleToLongBits(loaded.value(HEADING_QUADRATIC_BRAKE)));
        assertEquals(Double.doubleToLongBits(-0.006),
                Double.doubleToLongBits(loaded.value(STRAFE_LINEAR_BRAKE)));
        ForesightConfig config = loaded.applyTo(base());
        assertEquals(-0.007, config.headingBrakeCoefficients.get().y(), 0);
        assertEquals(-0.006, config.linearBrakeCoefficients.get().data[3], 0);
    }

    @Test public void fingerprintsMustBeSha256HexAndStaleHardwareCannotLoad() throws Exception {
        for (String invalid : new String[] {null, "", "abc", FINGERPRINT + "0", FINGERPRINT.replace('a', 'z')}) {
            assertThrows(IllegalArgumentException.class, () -> fromResults(invalid, measured()));
        }
        File target = new File(temporary.getRoot(), "profile.properties");
        fromResults(FINGERPRINT.toUpperCase(java.util.Locale.ROOT), measured()).save(target);
        assertEquals(FINGERPRINT, load(target, FINGERPRINT).fingerprint());
        assertThrows(IOException.class, () -> load(target, OTHER_FINGERPRINT));
        assertThrows(IOException.class, () -> load(target, "not a fingerprint"));
    }

    @Test public void corruptPartialUnknownAndDuplicatePropertiesAreRejected() throws Exception {
        File target = new File(temporary.getRoot(), "profile.properties");
        ForesightCalibration profile = fromResults(FINGERPRINT, measured());

        profile.save(target);
        Properties partial = read(target);
        partial.remove(FORWARD_PRIMARY_P);
        write(target, partial);
        assertThrows(IOException.class, () -> load(target, FINGERPRINT));

        profile.save(target);
        Properties unknown = read(target);
        unknown.setProperty("legacyAssumedGain", ".5");
        write(target, unknown);
        assertThrows(IOException.class, () -> load(target, FINGERPRINT));

        profile.save(target);
        try (FileOutputStream append = new FileOutputStream(target, true)) {
            append.write("\nschema=1\n".getBytes(StandardCharsets.ISO_8859_1));
        }
        assertThrows(IOException.class, () -> load(target, FINGERPRINT));

        try (FileOutputStream output = new FileOutputStream(target)) {
            output.write("schema=1\nhardwareFingerprint=".getBytes(StandardCharsets.ISO_8859_1));
        }
        assertThrows(IOException.class, () -> load(target, FINGERPRINT));
    }

    @Test public void unmeasuredWrongSchemaAndInvalidNumericMetadataCannotLoad() throws Exception {
        File target = new File(temporary.getRoot(), "profile.properties");
        ForesightCalibration profile = fromResults(FINGERPRINT, measured());
        String[][] changes = {
                {"schema", "2"}, {"complete", "false"}, {"fullPower", ".2"},
                {"fullPower", "NaN"}, {"timestampMillis", "0"}, {"timestampMillis", "not a long"},
                {MAX_STRAFE_VELOCITY, "-2"}, {BRAKE_KV, "Infinity"}
        };
        for (String[] change : changes) {
            profile.save(target);
            Properties values = read(target);
            values.setProperty(change[0], change[1]);
            write(target, values);
            assertThrows(IOException.class, () -> load(target, FINGERPRINT));
        }
    }

    @Test public void temporaryPartialFileIsNeverLoadedAsACompletedTune() throws Exception {
        File target = new File(temporary.getRoot(), "profile.properties");
        File pending = new File(target.getPath() + ".new");
        fromResults(FINGERPRINT, measured()).save(pending);
        assertThrows(IOException.class, () -> load(target, FINGERPRINT));
        assertTrue(pending.isFile());
        fromResults(FINGERPRINT, measured()).save(target);
        try (FileOutputStream corruptPending = new FileOutputStream(pending)) {
            corruptPending.write("incomplete".getBytes(StandardCharsets.ISO_8859_1));
        }
        assertEquals(measured(), load(target, FINGERPRINT).results());
    }

    @Test public void failedWriteAndInvalidReplacementPreserveTheLastGoodCalibration() throws Exception {
        File target = new File(temporary.getRoot(), "profile.properties");
        ForesightCalibration original = fromResults(FINGERPRINT, measured());
        original.save(target);
        File pendingDirectory = new File(target.getPath() + ".new");
        assertTrue(pendingDirectory.mkdir());
        Map<String, Double> different = measured();
        different.put(MAX_FORWARD_VELOCITY, 60.0);
        ForesightCalibration replacement = fromResults(FINGERPRINT, different);
        assertThrows(IOException.class, () -> replacement.save(target));
        assertEquals(original.results(), load(target, FINGERPRINT).results());

        Map<String, Double> invalid = measured();
        invalid.put(HEADING_P, Double.NaN);
        assertThrows(IllegalArgumentException.class, () -> fromResults(FINGERPRINT, invalid));
        assertEquals(original.results(), load(target, FINGERPRINT).results());
    }

    @Test public void loadedProfileUsesNativeSecondaryControllerAndFeedforwardUnits() throws Exception {
        File target = new File(temporary.getRoot(), "profile.properties");
        fromResults(FINGERPRINT, measured()).save(target);
        ForesightConfig config = load(target, FINGERPRINT).applyTo(base());
        assertEquals(.06, config.forwardTranslational.get().calculate(99, 1), EPS);
        assertEquals(.14 * 3, config.forwardTranslational.get().calculate(0, 3), EPS);
        assertEquals(-.06, config.forwardTranslational.get().calculate(99, -1), EPS);
        assertEquals(-.14 * 3, config.forwardTranslational.get().calculate(0, -3), EPS);
        assertEquals(.08, config.strafeTranslational.get().calculate(99, 1), EPS);
        assertEquals(.16 * 3, config.strafeTranslational.get().calculate(0, 3), EPS);
        // Feedforward consumes target speed, not tracking error; heading feedback consumes radians.
        assertEquals(.023 * 11, config.coast.get().calculate(11, -100), EPS);
        assertEquals(.031 * -7, config.brake.get().calculate(-7, 100), EPS);
        assertEquals(1.75 * Math.PI / 6,
                config.headingFeedback.get().calculate(0, Math.PI / 6), EPS);
        assertArrayEquals(new double[] {.07, 0, 0, .09}, config.linearBrakeCoefficients.get().data, EPS);
        assertArrayEquals(new double[] {.009, 0, 0, .013}, config.quadraticBrakeCoefficients.get().data, EPS);
        assertEquals(.12, config.headingBrakeCoefficients.get().x(), EPS);
        assertEquals(.08, config.headingBrakeCoefficients.get().y(), EPS);
        assertEquals(48, config.maxAchievableForwardVelocity.get(), 0);
        assertEquals(42, config.maxAchievableStrafeVelocity.get(), 0);
        assertEquals(32, config.naturalForwardDeceleration.get(), 0);
        assertEquals(27, config.naturalStrafeDeceleration.get(), 0);
    }

    @Test public void measuredOverlayPreservesPathLimitsTolerancesAndTimeout() {
        ForesightConfig base = base();
        assertSame(base, fromResults(FINGERPRINT, measured()).applyTo(base));
        assertEquals(31, base.maxVelocityConstraint.get(), 0);
        assertEquals(17, base.maxAccelerationConstraint.get(), 0);
        assertEquals(13, base.maxDecelerationConstraint.get(), 0);
        assertEquals(1.25, base.translationalConstraint.get(), 0);
        assertEquals(.07, base.headingConstraint.get(), 0);
        assertEquals(.8, base.velocityConstraint.get(), 0);
        assertEquals(1234, base.timeoutConstraint.get(), 0);
        assertFalse(base.pathSkip.get());
        assertFalse(base.brakeAtEnd.get());
    }

    private static ForesightConfig base() {
        return new ForesightConfig(c -> {
            c.maxAchievableForwardVelocity.set(40.0);
            c.maxAchievableStrafeVelocity.set(35.0);
            c.naturalForwardDeceleration.set(30.0);
            c.naturalStrafeDeceleration.set(25.0);
            c.headingFeedback.set(Controller.proportional(1));
            c.forwardTranslational.set(Controller.proportional(.1));
            c.strafeTranslational.set(Controller.proportional(.1));
            c.coast.set(Controller.proportionalFeedforward(.02));
            c.brake.set(Controller.proportionalFeedforward(.02));
            c.linearBrakeCoefficients.set(Matrix.diag(.05, .05));
            c.quadraticBrakeCoefficients.set(Matrix.diag(.01, .01));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(.05, .1));
            c.maxVelocityConstraint.set(31.0);
            c.maxAccelerationConstraint.set(17.0);
            c.maxDecelerationConstraint.set(13.0);
            c.translationalConstraint.set(1.25);
            c.headingConstraint.set(.07);
            c.velocityConstraint.set(.8);
            c.timeoutConstraint.set(1234.0);
            c.pathSkip.set(false);
            c.brakeAtEnd.set(false);
        });
    }

    private static Properties read(File file) throws IOException {
        Properties properties = new Properties();
        try (FileInputStream input = new FileInputStream(file)) { properties.load(input); }
        return properties;
    }

    private static void write(File file, Properties properties) throws IOException {
        try (FileOutputStream output = new FileOutputStream(file)) { properties.store(output, "test fixture"); }
    }
}
