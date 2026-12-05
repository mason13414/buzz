package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * The second blue-side autonomous: {@code secondRed} mirrored across the field.
 * <p>
 * Every pose below is written in red-side numbers and passed through a
 * {@code PoseFactory} that mirrors it across both centre lines of the 144 inch
 * field: x becomes {@code 144 - x}, y becomes {@code 144 - y} and the heading
 * turns 180 degrees. The routine is the same as {@code secondRed}: hold the
 * start pose for ten seconds, then drive, shoot and park.
 * <p>
 * The flywheel spins up to {@link #FLYWHEEL_SPEED} on start and the robot holds
 * the start pose for {@link #WAIT_SECONDS} before driving to the score pose. It
 * runs the intake and the transfer together for {@link #SHOOT_MS}, then parks.
 * <p>
 * The turret does not aim in this auto: like {@code secondRed} it is held at
 * {@code 0} degrees the whole way, so the shot relies on the robot's own
 * heading.
 * <p>
 * The follower is updated exactly once per loop, here. {@link Robot}'s turret
 * would update the follower a second time in its own {@code update()}, so this
 * auto commands the turret with {@code setTargetAngle(0)} instead.
 * <p>
 * When the OpMode ends the pose is written to {@link OpModeStorage} so Blue
 * Teleop starts where this auto finished.
 */
@Autonomous
public class secondBlue extends OpMode {

    /** Field centre, in inches: blue is red mirrored across both centre lines. */
    private static final double FIELD_MIRROR_X = 72.0;
    private static final double FIELD_MIRROR_Y = 72.0;

    /** Flywheel speed for the whole auto, in the flywheel tuner's units. */
    private static final double FLYWHEEL_SPEED = 1350.0;

    /** How long the robot holds the start pose before it moves, in seconds. */
    private static final double WAIT_SECONDS = 10.0;

    /** How long the intake and the transfer run to feed the shot, in milliseconds. */
    private static final double SHOOT_MS = 2000.0;

    /** Heading the turret is held at for the whole auto, in degrees. */
    private static final double TURRET_HOLD_DEG = 0.0;

    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees()
            .mirrorX(FIELD_MIRROR_X)
            .mirrorY(FIELD_MIRROR_Y);

    // Poses. Headings are Pedro headings: 270 faces -y, down the field.
    private final Pose startPose = poseFactory.of(60, 133, 270);
    private final Pose scorePose = poseFactory.of(58, 114, 270);
    private final Pose parkPose = poseFactory.of(15, 120, 180);

    // Path methods
    private Path startToScore() {
        return line(startPose, scorePose).linear(startPose, scorePose);
    }

    private Path park() {
        return line(scorePose, parkPose).linear(scorePose, parkPose);
    }

    /** Runs the intake and the transfer together for {@link #SHOOT_MS}, then stops both. */
    private Command shoot() {
        return sequential(
                instant(() -> {
                    robot.intake.run();
                    robot.feed.run();
                }),
                waitMs(SHOOT_MS),
                instant(() -> {
                    robot.intake.stop();
                    robot.feed.stop();
                })
        );
    }

    /** Everything the auto does, in order. */
    private Command autoRoutine() {
        return sequential(
                instant(() -> robot.shooter.setSpeed(FLYWHEEL_SPEED)),
                waitMs(WAIT_SECONDS * 1000.0),
                follow(follower, startToScore()),
                shoot(),
                follow(follower, park()),
                // The routine stops its own mechanisms: an iterative OpMode's
                // stop() is not allowed to drive actuators.
                instant(() -> {
                    robot.shooter.stop();
                    robot.intake.stop();
                    robot.feed.stop();
                    robot.turret.stop();
                })
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(hardwareMap);
        follower = robot.follower;
        robot.setPose(startPose);
        follower.update();

        // Hold the turret at zero for the whole auto.
        robot.turret.setTargetAngle(TURRET_HOLD_DEG);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        robot.turret.setTargetAngle(TURRET_HOLD_DEG);
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Turret", "angle %.1f deg  target %.1f deg",
                robot.turret.getCurrentAngle(), robot.turret.getTargetAngle());
        telemetry.addData("Flywheel", "%.0f of %.0f",
                robot.shooter.getSpeed(), FLYWHEEL_SPEED);
        telemetry.update();
    }

    /** Hands the ending pose to Red Teleop. */
    @Override
    public void stop() {
        if (follower != null) {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }
}
