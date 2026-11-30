package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;

/** One in-memory observation per completed follower update. File I/O runs only after cleanup. */
final class PlannerControlTrace {
    static final String FILENAME = "planner-pedro-last.csv";
    private final Frame[] frames;
    private long count, lastLoopStart;
    private int operation, path;

    PlannerControlTrace(int capacity) {
        frames = new Frame[capacity];
        for (int i = 0; i < capacity; i++) frames[i] = new Frame();
    }

    void operation(int operation, int path) {
        this.operation = operation;
        this.path = path;
    }

    long count() { return count; }
    double intervalMillis() {
        return count == 0 ? 0 : frames[(int) ((count - 1) % frames.length)].interval * 1e-6;
    }

    Frame next(long loopStart) {
        Frame f = frames[(int) (count % frames.length)];
        f.number = count++;
        f.loopStart = loopStart;
        f.interval = f.number == 0 ? 0 : loopStart - lastLoopStart;
        f.operation = operation;
        f.path = path;
        lastLoopStart = loopStart;
        return f;
    }

    static final class Frame {
        long number, loopStart, interval, observation, sequence, readTime, acquisition, imuAge;
        int operation, path, segment;
        Follower.Mode mode;
        boolean advanced, transition, braking;
        double x, y, heading, progress, targetX, targetY, measuredX, measuredY;
        double lateralError, correctionX, correctionY, headingCorrection;
        final double[] wheels = new double[4];

        void motion(Follower follower, Follower.Mode before, Vector2D pathCorrection,
                    double turnFeedback, double speed, DrivePowers requested) {
            mode = follower.mode();
            transition = mode != before;
            segment = follower.pathIndex();
            progress = follower.parametricCompletion();
            Pose pose = follower.pose();
            x = pose.x();
            y = pose.y();
            heading = pose.heading();
            Velocity velocity = follower.velocity();
            measuredX = velocity.vx;
            measuredY = velocity.vy;

            // A transition-only update may keep the previous motor command without a new calculation.
            targetX = targetY = lateralError = correctionX = correctionY = headingCorrection = Double.NaN;
            if (transition) return;
            if (mode == Follower.Mode.FOLLOW) {
                if (follower.currentSegment() == null) {
                    // The final tracker advance returns zero before switching to HOLD next update.
                    targetX = targetY = correctionX = correctionY = headingCorrection = 0;
                    return;
                }
                Vector2D tangent = follower.closestTangent();
                Pose closest = follower.closestPose();
                if (tangent != null && !tangent.isZero()) {
                    targetX = speed * tangent.x();
                    targetY = speed * tangent.y();
                    if (closest != null) {
                        // Positive when the measured chassis is left of its directed path.
                        lateralError = tangent.x() * (y - closest.y()) - tangent.y() * (x - closest.x());
                    }
                }
                if (pathCorrection != null) {
                    correctionX = pathCorrection.x();
                    correctionY = pathCorrection.y();
                }
                headingCorrection = turnFeedback;
            } else if (mode == Follower.Mode.HOLD) {
                targetX = targetY = 0;
                // Pedro's hold command consists of translational and angular corrections.
                double c = Math.cos(heading), s = Math.sin(heading);
                correctionX = c * requested.forward() - s * requested.strafe();
                correctionY = s * requested.forward() + c * requested.strafe();
                headingCorrection = requested.turn();
            }
        }
    }

    void writeCsv(Writer writer) throws IOException {
        writer.write("sample,loop_start_ns,loop_interval_ns,observation_ns,observation_sequence,sensor_read_ns,"
                + "imu_acquisition_ns,imu_age_ns,imu_stamp_advanced,operation,path,segment,mode,transition,progress,"
                + "x_in,y_in,heading_rad,path_target_vx_in_s,path_target_vy_in_s,measured_vx_in_s,measured_vy_in_s,"
                + "cross_track_left_in,correction_x,correction_y,heading_correction,braking,fl,fr,bl,br\n");
        for (long n = Math.max(0, count - frames.length); n < count; n++) {
            Frame f = frames[(int) (n % frames.length)];
            writer.write(f.number + "," + f.loopStart + "," + f.interval + "," + f.observation + ","
                    + f.sequence + "," + f.readTime + "," + f.acquisition + "," + f.imuAge + "," + f.advanced + ","
                    + f.operation + "," + f.path + "," + f.segment + "," + f.mode + "," + f.transition + ","
                    + f.progress + "," + f.x + "," + f.y + "," + f.heading + "," + f.targetX + "," + f.targetY + ","
                    + f.measuredX + "," + f.measuredY + "," + f.lateralError + "," + f.correctionX + ","
                    + f.correctionY + "," + f.headingCorrection + "," + f.braking + "," + f.wheels[0] + ","
                    + f.wheels[1] + "," + f.wheels[2] + "," + f.wheels[3] + "\n");
        }
    }

    void save(File directory) throws IOException {
        if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory()) {
            throw new IOException("Cannot create the FTC data directory");
        }
        File pending = File.createTempFile("planner-trace-", ".tmp", directory);
        try {
            try (Writer out = new BufferedWriter(new OutputStreamWriter(
                    new FileOutputStream(pending), StandardCharsets.UTF_8))) {
                writeCsv(out);
            }
            // Android/Linux rename within the directory atomically replaces the previous complete run.
            if (!pending.renameTo(new File(directory, FILENAME))) throw new IOException("Cannot replace trace CSV");
        } finally {
            if (pending.exists()) pending.delete();
        }
    }
}
