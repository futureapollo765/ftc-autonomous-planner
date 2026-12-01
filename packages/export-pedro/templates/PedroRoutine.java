package org.firstinspires.ftc.teamcode.ftcplan;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.function.Function;

/** One planner export. Paths are built at INIT with the active follower's velocity constraint. */
final class PedroRoutine {
    final Pose startPose;
    final Function<ConfigVar<Double>, Path[]> paths;
    final int[] kinds;
    final double[] values;
    final String[] deviceIds;
    final String[] commands;
    final boolean[] reversalStops;
    final PlannedPedroRoute.Marker[][] markers;

    PedroRoutine(Pose startPose, Function<ConfigVar<Double>, Path[]> paths,
                 int[] kinds, double[] values, String[] deviceIds, String[] commands,
                 boolean[] reversalStops, PlannedPedroRoute.Marker[][] markers) {
        this.startPose = startPose;
        this.paths = paths;
        this.kinds = kinds;
        this.values = values;
        this.deviceIds = deviceIds;
        this.commands = commands;
        this.reversalStops = reversalStops;
        this.markers = markers;
    }
}
