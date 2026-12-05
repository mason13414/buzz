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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * The blue-side autonomous: the red-side auto mirrored across the field.
 * <p>
 * Every pose below is written in red-side numbers and passed through a
 * {@code PoseFactory} that mirrors it across both centre lines of the 144 inch
 * field: x becomes {@code 144 - x}, y becomes {@code 144 - y} and the heading
 * turns 180 degrees. That is the point reflection between the two alliances, so
 * this file stays line for line comparable with {@code redStart}.
 * <p>
 * On start the flywheel spins up to {@link #FLYWHEEL_SPEED} and the auto waits
 * {@link #SPIN_UP_SECONDS} for it to get there, then the robot drives to the score
 * pose, runs the intake and the transfer together for {@link #SHOOT_MS}, then
 * parks. The turret does not aim in this auto: it is
 * held at {@code 0} degrees the whole way, so the shot relies on the robot's own
 * heading.
 * <p>
 * {@code follow()} finishes when the follower reaches the end of the path, so
 * each next command in the sequence starts on its own. Pedro's {@code holdEnd}
 * is on by default, so the robot sits on the score pose while it shoots instead
 * of drifting.
 * <p>
 * The follower is updated exactly once per loop, here. {@link Robot}'s turret
 * also updates the follower in its own {@code update()}, so this auto calls
 * {@code turret.setTargetAngle(0)} instead of {@code turret.update()} — two
 * updates per loop would tick the Pinpoint twice and run the pose fast.
 * <p>
 * When the OpMode ends the pose is written to {@link OpModeStorage} so Blue
 * Teleop starts where this auto finished.
 */
@Autonomous
public class blueStart extends OpMode {

    /** Field centre, in inches: blue is red mirrored across both centre lines. */
    private static final double FIELD_MIRROR_X = 72.0;
    private static final double FIELD_MIRROR_Y = 72.0;

    /** Flywheel speed for the whole auto, in the flywheel tuner's units. */
    private static final double FLYWHEEL_SPEED = 1325.0;

    /** How long the robot waits on the start pose while the flywheel spins up, in seconds. */
    private static final double SPIN_UP_SECONDS = 3.0;

    /** How long the intake and the transfer run to feed the shot, in milliseconds. */
    private static final double SHOOT_MS = 2000.0;

    /** Heading the turret is held at for the whole auto, in degrees. */
    private static final double TURRET_HOLD_DEG = 0.0;

    /** Fraction of the drivetrain's top speed the park path is driven at: 20 percent. */
    private static final double PARK_SPEED = 0.2;

    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees()
            .mirrorX(FIELD_MIRROR_X)
            .mirrorY(FIELD_MIRROR_Y);

    // Poses
    private final Pose startPose = poseFactory.of(59, 8, 90);
    private final Pose scorePose = poseFactory.of(59, 29, 90);
    private final Pose parkPose = poseFactory.of(16, 95, 360);

    /** Control point that bends the park path; it pulls the curve toward it, the robot does not stop here. */
    private final Pose parkControlPose = poseFactory.of(16, 22, 90);

    // Path methods
    private Path startToScore() {
        return line(startPose, scorePose).linear(startPose, scorePose);
    }

    /** The park path, held to {@link #PARK_SPEED} of the top speed so the finish is gentle. */
    private Path park() {
        return curve(scorePose, parkControlPose, parkPose)
                .linear(scorePose, parkPose)
                .with(Constants.foresightConfig.maxPathSpeed.at(PARK_SPEED));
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
                waitMs(SPIN_UP_SECONDS * 1000.0),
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
