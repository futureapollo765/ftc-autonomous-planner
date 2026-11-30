package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

public class PlannerPedroLocalizerTest {
    private static final double EPS = 1e-8;
    private static final int[] RAW_POLARITY = {-1, 1, -1, 1};

    private static final class Encoder implements PlannerPedroLocalizer.EncoderSource {
        int raw;
        Runnable onRead;
        DcMotorSimple.Direction operationalDirection;

        Encoder(int direction) {
            operationalDirection = direction == 1
                    ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
        }

        @Override public int position() {
            if (onRead != null) onRead.run();
            return raw * (operationalDirection == DcMotorSimple.Direction.FORWARD ? 1 : -1);
        }

        @Override public DcMotorSimple.Direction direction() { return operationalDirection; }
    }

    private static final class Robot {
        final Encoder[] encoders;
        final PlannerPedroLocalizer localizer;
        long now = 1_000_000_000L;
        double yaw;

        Robot(int[] operationalDirections, PlannerPedroLocalizer.Calibration calibration,
              Pose initial, double initialYaw) {
            encoders = new Encoder[operationalDirections.length];
            for (int i = 0; i < encoders.length; i++) encoders[i] = new Encoder(operationalDirections[i]);
            yaw = initialYaw;
            localizer = new PlannerPedroLocalizer(encoders, () -> yaw, () -> now, calibration, initial);
        }

        Robot(int[] operationalDirections) {
            this(operationalDirections, driveCalibration(1), Pose.zero(), 0);
        }

        void step(int[] rawIncrement, double absoluteYaw) {
            for (int i = 0; i < encoders.length; i++) encoders[i].raw += rawIncrement[i];
            yaw = absoluteYaw;
            now += 100_000_000L;
            localizer.update();
        }
    }

    private static PlannerPedroLocalizer.Calibration driveCalibration(double lateral) {
        // Synthetic scale: 100 encoder ticks = 10 inches, not a robot measurement.
        return new PlannerPedroLocalizer.Calibration(false, RAW_POLARITY,
                new double[] {.1, .1, .1, .1}, lateral, null, null, null);
    }

    private static final long MS = 1_000_000L;

    private static final class TimedRobot {
        long now = 1000 * MS, stamp = now, encoderDelay = 4 * MS, imuDelay = 6 * MS;
        double yaw;
        final Encoder[] encoders = {new Encoder(1), new Encoder(1)};
        final PlannerPedroLocalizer localizer;

        TimedRobot() { this(true); }

        TimedRobot(boolean timestamped) {
            if (!timestamped) stamp = 0;
            encoders[1].onRead = () -> now += encoderDelay;
            PlannerPedroLocalizer.YawSource source = new PlannerPedroLocalizer.YawSource() {
                @Override public double radians() { now += imuDelay; return yaw; }
                @Override public long acquisitionNanos() { return stamp; }
            };
            localizer = new PlannerPedroLocalizer(encoders, source, () -> now,
                    new PlannerPedroLocalizer.Calibration(true, new int[] {1, 1}, new double[] {.1, .1},
                            1, new double[] {1, 0}, new double[] {0, 1}, new double[] {-2, 5}),
                    Pose.zero());
        }
    }

    @Test public void variableSensorLatencyUsesConsistentEncoderAndImuObservationIntervals() {
        TimedRobot r = new TimedRobot();
        assertEquals(1004 * MS, r.localizer.observationNanos());
        assertEquals(10 * MS, r.localizer.sensorReadNanos());

        r.now = 1020 * MS;
        r.encoderDelay = 8 * MS;
        r.imuDelay = 17 * MS;
        r.stamp = 1030 * MS;
        r.yaw = .2;
        r.encoders[0].raw = 20; // 2.4 inches forward plus -0.4 from pod rotation
        r.encoders[1].raw = 10; // 1.0 inch from pod rotation
        r.localizer.update();
        assertEquals(100, r.localizer.state().twist().vx, EPS); // 2.4 / .024 s
        assertEquals(.2 / .030, r.localizer.state().twist().omega, EPS);
        assertEquals(0, r.localizer.state().twist().vy, EPS);
        assertEquals(25 * MS, r.localizer.sensorReadNanos());
        assertEquals(15 * MS, r.localizer.imuAgeNanos());
        assertEquals(1030 * MS, r.localizer.imuAcquisitionNanos());
        assertEquals(1028 * MS, r.localizer.observationNanos());
        assertEquals(1, r.localizer.observationSequence());
        org.junit.Assert.assertTrue(r.localizer.imuTimestampAdvanced());
    }

    @Test public void repeatedAndOutOfOrderYawDoNotFeedAFalseStopOrAnOffsetPodVelocitySpike() {
        TimedRobot r = new TimedRobot();
        r.encoderDelay = r.imuDelay = 0;
        r.now = r.stamp = 1024 * MS;
        r.encoders[0].raw = 10;
        r.localizer.update();
        assertEquals(50, r.localizer.state().twist().vx, EPS);

        r.now = 1034 * MS;
        r.encoders[0].raw = 8;
        r.encoders[1].raw = 5; // pod travel due to turning, before the matching yaw arrives
        r.localizer.update();
        r.now = 1044 * MS;
        r.stamp = 1010 * MS;
        r.yaw = -.8; // older yaw must not overwrite the latest accepted heading
        r.localizer.update();
        assertEquals(1, r.localizer.observationSequence());
        assertEquals(50, r.localizer.state().twist().vx, EPS);
        assertEquals(0, r.localizer.totalHeading(), EPS);
        org.junit.Assert.assertFalse(r.localizer.imuTimestampAdvanced());

        r.now = 1054 * MS;
        r.stamp = 0; // The SDK can return an identity quaternion and zero stamp on read failure.
        r.yaw = 0;
        r.localizer.update();
        assertEquals(1, r.localizer.observationSequence());

        r.now = 1064 * MS;
        r.stamp = 1054 * MS;
        r.yaw = .2;
        r.encoders[0].raw = 6;
        r.encoders[1].raw = 10;
        r.localizer.update();
        assertPose(1, 0, .2, r.localizer.poseEstimate());
        assertEquals(0, r.localizer.state().twist().vx, EPS);
        assertEquals(0, r.localizer.state().twist().vy, EPS);
        assertEquals(.2 / .030, r.localizer.state().twist().omega, EPS);
        assertEquals(2, r.localizer.observationSequence());
    }

    @Test public void timestampUnavailableUsesHostClockAndPersistentKnownStalenessFailsClosed() {
        TimedRobot r = new TimedRobot(false);
        r.localizer.captureBaseline();
        r.now += 20 * MS;
        r.encoders[0].raw = 30;
        r.localizer.update();
        assertEquals(100, r.localizer.state().twist().vx, EPS); // 3 / .030 s
        assertEquals(-1, r.localizer.imuAgeNanos());
        assertEquals(1, r.localizer.observationSequence());
        org.junit.Assert.assertFalse(r.localizer.imuTimestampAdvanced());

        r.stamp = r.now;
        r.localizer.captureBaseline();
        r.now += 300 * MS;
        assertThrows(IllegalStateException.class, () -> r.localizer.update());
        assertEquals(1, r.localizer.observationSequence());
    }

    @Test public void forwardTravelDoesNotDoubleInvertReversedLeftMotors() {
        for (int[] operational : new int[][] {{-1, 1, -1, 1}, {1, 1, 1, 1}, {1, -1, 1, -1}}) {
            Robot robot = new Robot(operational);
            // These are raw encoder wiring signs for physical forward wheel movement.
            robot.step(new int[] {-100, 100, -100, 100}, 0);
            assertPose(10, 0, 0, robot.localizer.poseEstimate());
            robot.step(new int[] {100, -100, 100, -100}, 0);
            assertPose(0, 0, 0, robot.localizer.poseEstimate());
        }
    }

    @Test public void nativeRightStrafeBecomesNegativePedroBodyY() {
        Robot robot = new Robot(RAW_POLARITY);
        // After SDK direction adjustment this is FL+, FR-, BL-, BR+.
        robot.step(new int[] {-100, -100, 100, 100}, 0);
        assertPose(0, -10, 0, robot.localizer.poseEstimate());
        robot.step(new int[] {100, 100, -100, -100}, 0);
        assertPose(0, 0, 0, robot.localizer.poseEstimate());
    }

    @Test public void pureRotationUsesImuAndDoesNotInventEncoderTranslation() {
        Robot robot = new Robot(RAW_POLARITY);
        robot.step(new int[] {100, 100, 100, 100}, .4);
        assertPose(0, 0, .4, robot.localizer.poseEstimate());
        assertEquals(.4, robot.localizer.totalHeading(), EPS);
    }

    @Test public void generatedNorthFacingStartUsesFieldCoordinatesWithoutRouteRotation() {
        Robot robot = new Robot(RAW_POLARITY, driveCalibration(1),
                new Pose(3, 6, Math.PI / 2), 0);
        robot.step(new int[] {-100, 100, -100, 100}, 0);
        assertPose(3, 16, Math.PI / 2, robot.localizer.poseEstimate());
    }

    @Test public void turningTranslationUsesBodyTwistIntegration() {
        Robot robot = new Robot(RAW_POLARITY);
        robot.step(new int[] {-100, 100, -100, 100}, Math.PI / 2);
        assertPose(20 / Math.PI, 20 / Math.PI, Math.PI / 2, robot.localizer.poseEstimate());
    }

    @Test public void lateralCalibrationChangesOnlyLateralDistance() {
        Robot robot = new Robot(RAW_POLARITY, driveCalibration(2), Pose.zero(), 0);
        robot.step(new int[] {-100, -100, 100, 100}, 0);
        assertPose(0, -5, 0, robot.localizer.poseEstimate());
        robot.step(new int[] {-100, 100, -100, 100}, 0);
        assertPose(10, -5, 0, robot.localizer.poseEstimate());
    }

    @Test public void wrappedImuYawAccumulatesFullTurnWithoutHeadingJump() {
        Robot robot = new Robot(RAW_POLARITY, driveCalibration(1), Pose.zero(), Math.toRadians(179));
        for (double degrees : new double[] {-179, -90, 0, 90, 179, -179}) {
            robot.step(new int[] {0, 0, 0, 0}, Math.toRadians(degrees));
        }
        assertEquals(Math.toRadians(362), robot.localizer.totalHeading(), EPS);
        assertPose(0, 0, Math.toRadians(2), robot.localizer.poseEstimate());
    }

    @Test public void startBaselineIgnoresManualInitRepositioningWithoutResettingEncoders() {
        Robot robot = new Robot(RAW_POLARITY);
        for (int i = 0; i < robot.encoders.length; i++) robot.encoders[i].raw = RAW_POLARITY[i] * 100;
        robot.yaw = .3;
        robot.now += 100_000_000L;
        robot.localizer.captureBaseline();
        for (int i = 0; i < robot.encoders.length; i++) {
            assertEquals(RAW_POLARITY[i] * 100, robot.encoders[i].raw);
        }
        robot.step(new int[] {0, 0, 0, 0}, .3);
        assertPose(0, 0, 0, robot.localizer.poseEstimate());
        robot.step(new int[] {-100, 100, -100, 100}, .3);
        assertPose(10, 0, 0, robot.localizer.poseEstimate());
    }

    @Test public void changingSourceArraysCannotChangeActiveCalibration() {
        int[] polarity = RAW_POLARITY.clone();
        double[] scales = {.1, .1, .1, .1};
        PlannerPedroLocalizer.Calibration calibration = new PlannerPedroLocalizer.Calibration(
                false, polarity, scales, 1, null, null, null);
        for (int i = 0; i < polarity.length; i++) {
            polarity[i] *= -1;
            scales[i] = 100;
        }
        Robot robot = new Robot(RAW_POLARITY, calibration, Pose.zero(), 0);
        robot.step(new int[] {-100, 100, -100, 100}, 0);
        assertPose(10, 0, 0, robot.localizer.poseEstimate());
    }

    @Test public void encoderIntegerWrapPreservesSmallIncrement() {
        PlannerPedroLocalizer.Calibration calibration = new PlannerPedroLocalizer.Calibration(
                false, new int[] {1, 1, 1, 1}, new double[] {.1, .1, .1, .1},
                1, null, null, null);
        Robot robot = new Robot(new int[] {1, 1, 1, 1}, calibration, Pose.zero(), 0);
        for (Encoder encoder : robot.encoders) encoder.raw = Integer.MAX_VALUE - 5;
        robot.localizer.captureBaseline();
        robot.step(new int[] {10, 10, 10, 10}, 0);
        assertPose(1, 0, 0, robot.localizer.poseEstimate());
    }

    @Test public void nonfiniteImuReadFailsWithoutCommittingHalfAnObservation() {
        Robot robot = new Robot(RAW_POLARITY);
        assertThrows(IllegalStateException.class,
                () -> robot.step(new int[] {-100, 100, -100, 100}, Double.NaN));
        assertPose(0, 0, 0, robot.localizer.poseEstimate());
        robot.step(new int[] {0, 0, 0, 0}, 0);
        assertPose(10, 0, 0, robot.localizer.poseEstimate());
    }

    @Test public void activeTrackingWheelSchemaCompensatesRotationAndFreezesGeometry() {
        double[] cosine = {1, 0}, sine = {0, 1}, offsets = {-2, 5};
        PlannerPedroLocalizer.Calibration calibration = new PlannerPedroLocalizer.Calibration(
                true, new int[] {1, 1}, new double[] {.1, .1}, 1, cosine, sine, offsets);
        cosine[0] = 0;
        sine[0] = 1;
        offsets[0] = 100;
        Robot robot = new Robot(new int[] {1, 1}, calibration, Pose.zero(), 0);
        robot.step(new int[] {-10, 25}, .5);
        assertPose(0, 0, .5, robot.localizer.poseEstimate());
        robot.step(new int[] {100, -60}, .5);
        assertPose(10 * Math.cos(.5) + 6 * Math.sin(.5),
                10 * Math.sin(.5) - 6 * Math.cos(.5), .5, robot.localizer.poseEstimate());
    }

    @Test public void trackingPodRawCountsAreIndependentOfSensorChannelsSdkDirection() {
        PlannerPedroLocalizer.Calibration calibration = new PlannerPedroLocalizer.Calibration(
                true, new int[] {1, 1}, new double[] {.1, .1}, 1,
                new double[] {1, 0}, new double[] {0, 1}, new double[] {-2, 5});
        // Reversed sensor directions test SDK normalization.
        Robot robot = new Robot(new int[] {-1, -1}, calibration, Pose.zero(), 0);
        robot.step(new int[] {100, 0}, 0);
        assertPose(10, 0, 0, robot.localizer.poseEstimate());
        robot.step(new int[] {0, 60}, 0);
        assertPose(10, 6, 0, robot.localizer.poseEstimate());
        // Pure rotation contributes offsets*dHeading only, even with reversed SDK sensor directions.
        robot.step(new int[] {-10, 25}, .5);
        assertPose(10, 6, .5, robot.localizer.poseEstimate());
        assertEquals(DcMotorSimple.Direction.REVERSE, robot.encoders[0].direction());
        assertEquals(DcMotorSimple.Direction.REVERSE, robot.encoders[1].direction());
    }

    @Test public void invalidCalibrationAndDuplicateSensorAliasesAreRejected() {
        assertThrows(IllegalArgumentException.class, () -> new PlannerPedroLocalizer.Calibration(
                false, RAW_POLARITY, new double[] {0, .1, .1, .1}, 1, null, null, null));
        assertThrows(IllegalArgumentException.class, () -> new PlannerPedroLocalizer.Calibration(
                false, new int[] {0, 1, -1, 1}, new double[] {.1, .1, .1, .1},
                1, null, null, null));
        assertThrows(IllegalArgumentException.class, () -> driveCalibration(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> driveCalibration(0));
        Encoder aliased = new Encoder(1);
        assertThrows(IllegalArgumentException.class, () -> new PlannerPedroLocalizer(
                new Encoder[] {aliased, aliased, new Encoder(1), new Encoder(1)},
                () -> 0, () -> 1, driveCalibration(1), Pose.zero()));
        assertThrows(IllegalStateException.class, () -> new Robot(RAW_POLARITY,
                driveCalibration(1), Pose.zero(), Double.POSITIVE_INFINITY));
    }

    private static void assertPose(double x, double y, double heading, Pose actual) {
        assertEquals(0, actual.distance(new Pose(x, y, heading)), EPS);
        assertEquals(0, Math.atan2(Math.sin(actual.heading() - heading),
                Math.cos(actual.heading() - heading)), EPS);
    }
}
