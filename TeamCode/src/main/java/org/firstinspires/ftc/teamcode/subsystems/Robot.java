package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.ShooterConstants;
import org.firstinspires.ftc.teamcode.teleops.TurretTracker;

/**
 * The one object teleop and autos talk to.
 * <p>
 * Last season this class was a 1077-line hub that also ran the climb, the LEDs and the
 * shot solver. Everything that had no hardware this year was removed; what is left
 * wires the follower, intake, shooter and turret together.
 * <p>
 * The Limelight lives on the {@code limelight} branch instead of here: nothing in this
 * file touches the camera, so an OpMode never needs one in the robot configuration.
 */
public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Feed feed;
    public final Shooter shooter;
    public final TurretTracker turret;

    private final Telemetry telemetry;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        this.intake = new Intake(hardwareMap);
        this.feed = new Feed(hardwareMap);
        this.shooter = new Shooter(hardwareMap);
        this.turret = new TurretTracker(hardwareMap);
    }

    /**
     * Call once when the OpMode starts. The pose is NOT set here: autos set their own
     * starting pose, so setting it here would fight them.
     */
    public void start() {
        turret.resetEncoder();
    }

    /** Call once per loop. Order matters: pose first, then anything that uses it. */
    public void update() {
        follower.update();

        // The turret tracker owns its own aiming: hand it the fresh pose and it decides
        // which goal to shoot at and drives itself there.
        turret.update(follower.pose());
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    /** Robot-centric drive, matching how the robot was driven last season. */
    public void drive(double forward, double lateral, double turn) {
        follower.manual(forward, lateral, turn);
    }

    public double distanceToGoal() {
        Pose pose = follower.pose();
        // The turret already decided which goal this pose is shooting at (with the dead
        // band), so ask it rather than re-deriving a possibly different answer.
        Pose goal = turret.getGoal();
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    /**
     * Picks the flywheel speed for the current distance from the measured Desmos fit in
     * {@link ShooterConstants}, which replaces the old NEAR_RPM / FAR_RPM interpolation.
     */
    public void spinUpForDistance() {
        shooter.setTargetRpm(ShooterConstants.flywheelSpeed(distanceToGoal()));
    }

    public void stopShooter() {
        shooter.stop();
    }

    /** Runs the feed motor while the flywheel is up to speed. */
    public void feed() {
        feed.run();
    }

    public void stopFeed() {
        feed.stop();
    }

    /** True when the flywheel and turret are both where they need to be. */
    public boolean readyToShoot() {
        return shooter.atSpeed() && turret.atTarget();
    }

    public void stopAll() {
        intake.stop();
        feed.stop();
        shooter.stop();
        turret.stop();
        follower.stop();
    }

    /** Convenience for teleop telemetry and for AutoTune-style debugging. */
    public Telemetry getTelemetry() {
        return telemetry;
    }

}
