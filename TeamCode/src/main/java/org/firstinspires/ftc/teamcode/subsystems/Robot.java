package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The one object teleop and autos talk to.
 * <p>
 * Driving is Pedro Pathing: the follower comes from {@link Constants#create} and
 * {@link #drive} feeds the sticks into it in manual mode. The intake and the
 * transfer are the only mechanisms wired here. Still gone because no subsystem
 * backs them: the shooter and its per-distance flywheel speed, the turret tracker
 * and its goal, {@code ShooterConstants}, and the {@code telemetry} handle.
 * <p>
 * The Limelight lives on the {@code limelight} branch instead of here: nothing in
 * this class touches the camera, so an OpMode never needs one in the robot
 * configuration.
 */
public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Feed feed;

    public Robot(HardwareMap hardwareMap) {
        this.follower = Constants.create(hardwareMap);
        this.intake = new Intake(hardwareMap);
        this.feed = new Feed(hardwareMap);
    }

    /** Call once per loop, before anything that uses the pose. */
    public void update() {
        follower.update();
    }

    /** Robot-centric drive: forward, lateral and turn from the sticks, -1 to 1. */
    public void drive(double forward, double lateral, double turn) {
        follower.manual(forward, lateral, turn);
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public void stopAll() {
        intake.stop();
        feed.stop();
        follower.stop();
    }
}
