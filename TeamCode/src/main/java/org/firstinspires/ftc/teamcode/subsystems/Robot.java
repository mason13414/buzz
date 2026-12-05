package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The one object teleop and autos talk to.
 * <p>
 * Driving is Pedro Pathing: the follower comes from {@link Constants#create} and
 * {@link #drive} feeds the sticks into it in manual mode. The turret, the intake,
 * the transfer, the shooter and the toggle servo are the mechanisms wired here.
 * Still gone because no subsystem backs it: the {@code telemetry} handle.
 * <p>
 * The goal the turret aims at and the pose the robot starts on are not decided
 * here: teleop passes them in, so this class never has an opinion about the field.
 * <p>
 * The Limelight lives on the {@code limelight} branch instead of here: nothing in
 * this class touches the camera, so an OpMode never needs one in the robot
 * configuration.
 */
public class Robot {

    public final Follower follower;
    public final Turret turret;
    public final Intake intake;
    public final Feed feed;
    public final Shooter shooter;
    public final ToggleServo toggleServo;

    public Robot(HardwareMap hardwareMap) {
        this.follower = Constants.create(hardwareMap);
        this.turret = new Turret(hardwareMap, follower);
        this.intake = new Intake(hardwareMap);
        this.feed = new Feed(hardwareMap);
        this.shooter = new Shooter(hardwareMap);
        this.toggleServo = new ToggleServo(hardwareMap);
    }

    /**
     * Call once per loop, before anything that uses the pose. The turret updates
     * the follower's pose and then aims, because it aims relative to where the
     * robot is.
     *
     * @param goalX field X of the point to aim at, in inches
     * @param goalY field Y of the point to aim at, in inches
     */
    public void update(double goalX, double goalY) {
        turret.setGoal(goalX, goalY);
        turret.update();
    }

    /**
     * Call once per loop when nothing should aim: only the pose moves, and the
     * turret is left exactly as it is.
     */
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
        turret.stop();
        intake.stop();
        feed.stop();
        shooter.stop();
        follower.stop();
    }
}
