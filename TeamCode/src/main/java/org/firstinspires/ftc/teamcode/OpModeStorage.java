package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * State handed from one OpMode to the next.
 * <p>
 * Pedro does not carry the robot's pose out of an auto by itself, so the auto
 * writes where it finished into {@link #autonomousEndPose} and Main Teleop reads
 * it back. The value lives as long as the robot controller app does: a restart
 * or a power cycle clears it.
 */
public final class OpModeStorage {

    /**
     * Where the last auto finished, or {@code null} when no auto has run since
     * the app started. Teleop checks for null so a fresh start never reads a
     * pose from a previous match.
     */
    public static Pose autonomousEndPose = null;

    private OpModeStorage() {
    }
}
