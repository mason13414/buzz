package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The one object teleop and autos talk to.
 * <p>
 * Only the hardware this year's subsystems actually own is wired here: the intake
 * and the transfer. Everything from last season that has no subsystem behind it is
 * gone: the Pedro follower and pose, the shooter and its per-distance flywheel
 * speed, the turret tracker and its goal, {@code ShooterConstants}, and the
 * {@code telemetry} handle. There is no drive subsystem in the project, so this
 * class does not move the robot either.
 * <p>
 * The Limelight lives on the {@code limelight} branch instead of here: nothing in
 * this class touches the camera, so an OpMode never needs one in the robot
 * configuration.
 */
public class Robot {

    public final Intake intake;
    public final Feed feed;

    public Robot(HardwareMap hardwareMap) {
        this.intake = new Intake(hardwareMap);
        this.feed = new Feed(hardwareMap);
    }

    public void stopAll() {
        intake.stop();
        feed.stop();
    }
}
