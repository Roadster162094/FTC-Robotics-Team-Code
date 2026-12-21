package org.firstinspires.ftc.teamcode.hive;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's field position (and alliance) from Autonomous to TeleOp.
 *
 * Static fields survive between OpModes while the Robot Controller app stays running, so the auto
 * writes its final pose here and the teleop starts from it. If you power-cycle the robot, or run
 * the teleop on its own, this is null and the teleop falls back to its default start pose.
 */
public final class PoseStorage {

    private PoseStorage() {}

    public static Pose pose = null;
    public static HiveTargets.Alliance alliance = null;

    public static void clear() {
        pose = null;
        alliance = null;
    }
}