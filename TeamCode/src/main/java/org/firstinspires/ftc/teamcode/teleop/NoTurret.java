package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * The main teleop with no turret: the whole robot turns to the goal instead,
 * the turret motor is only told to hold, and the flywheel always spins.
 * <p>
 * The robot starts where the Speed From Distance Tuner starts, at 58, 42
 * facing 90 degrees: the same place the speed is measured from.
 * <p>
 * Same drive, intake and transfer as {@code MainTeleop}, with two changes.
 * The turret subsystem is never used to aim: it is not pointed at anything,
 * its motor is just told to hold where it is, so nothing on the turret moves
 * and the dpad trim and its encoder re-zero are gone. The intake spit moves
 * off the left trigger and onto the x button.
 * <p>
 * Holding the left trigger turns the whole chassis with Pedro Pathing until
 * the robot faces the goal at {@link #GOAL_X}, {@link #GOAL_Y}: the heading
 * error drives a capped turn rate in manual mode, so the robot tracks the
 * goal instead of the turret turning to it. The sticks still drive forward and
 * sideways while it turns; only the turn is taken over. Release the trigger and
 * the right stick turns again.
 * <p>
 * The flywheel spins at {@link #FLYWHEEL_SPEED} the whole time this OpMode
 * runs, so it is already up to speed when a shot is taken. Because of that, the
 * transfer turns slowly backwards at {@link #HOLD_BACK_POWER} whenever nothing
 * feeds, so a game element waiting in it never falls into the spinning wheel;
 * pressing feed pushes it in.
 * <p>
 * The turn is a line from where the robot points to the goal: the heading
 * error, negated because Pedro's positive turn is clockwise, is capped and cuts
 * out inside a small deadband so the robot settles instead of hunting.
 * <p>
 * Controls, all on gamepad1:
 * <ul>
 *   <li>left stick drives, right stick turns</li>
 *   <li>left trigger: turn the robot to face the goal while held</li>
 *   <li>left bumper toggles the intake; x held spits it backwards</li>
 *   <li>right bumper toggles the transfer; right trigger feeds while held</li>
 * </ul>
 */
@TeleOp(name = "No Turret", group = "Teleop")
public class NoTurret extends LinearOpMode {

    /** Field point the robot turns to face, in inches. */
    private static final double GOAL_X = 6.0;
    private static final double GOAL_Y = 138.0;

    /**
     * Where this OpMode puts the robot at the start, in inches and degrees: the
     * same place the Speed From Distance Tuner starts, since that is where the
     * shot is measured from.
     */
    private static final double START_X = 58.0;
    private static final double START_Y = 42.0;
    private static final double START_HEADING_DEG = 90.0;

    /** The flywheel speed this OpMode holds, in the tuner's units. */
    private static final double FLYWHEEL_SPEED = 1300.0;

    /** Close enough to call the flywheel up to speed, in the same units. */
    private static final double AT_SPEED = 50.0;

    /**
     * Power that holds the transfer backwards while nothing feeds, so a game
     * element waiting in the transfer never drifts into a flywheel that is
     * already spinning at {@link #FLYWHEEL_SPEED}. Press feed and it goes in.
     */
    private static final double HOLD_BACK_POWER = -0.5;

    /**
     * Turn per degree of heading error, in manual mode's -1 to 1. At
     * {@link #TRACK_TURN_MAX} the robot is turning as hard as it is allowed
     * to, so 0.6 / 0.02 = 30 degrees of error.
     */
    private static final double TRACK_TURN_PER_DEG = 0.02;
    /** Cap on the tracking turn, so it does not spin at full speed sideways. */
    private static final double TRACK_TURN_MAX = 0.6;
    /** Inside this many degrees of the goal, stop turning: no hunting. */
    private static final double TRACK_DEADBAND_DEG = 1.5;
    /**
     * Flips the tracking direction. Measured on the robot: with +1.0 the robot
     * circles left instead of turning to the goal, because Pedro's positive
     * manual turn is clockwise while a positive heading error is
     * counter-clockwise. -1.0 turns the error the right way round.
     */
    private static final double TRACK_SIGN = -1.0;

    private Robot robot;

    private boolean intakeOn = false;
    private boolean feedOn = false;

    /** Edge detection so one button press is one action, not one per loop. */
    private boolean prevLeftBumper = false;
    private boolean prevRightBumper = false;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        robot.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        telemetry.addLine("No Turret: Pedro drive, flywheel always on, turret held");
        telemetry.addLine();
        telemetry.addLine("left stick    drive");
        telemetry.addLine("right stick   turn");
        telemetry.addLine("left trigger  turn the robot to the goal");
        telemetry.addLine("left bumper   toggle intake");
        telemetry.addLine("x (held)      spit intake backwards");
        telemetry.addLine("right bumper  toggle transfer");
        telemetry.addLine("right trigger feed while held");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Robot-centric drive, the same as MainTeleop. If strafing is
            // inverted on the real robot, flip the left_stick_x sign.
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;

            Pose pose = robot.getPose();

            double turn;
            if (gamepad1.left_trigger > 0.1) {
                // The whole robot turns to the goal, not the turret: the
                // shortest way round, capped so it does not whip past it.
                double angleToGoalDeg = Math.toDegrees(
                        Math.atan2(GOAL_Y - pose.y(), GOAL_X - pose.x()));
                double headingErrorDeg = wrap180(
                        angleToGoalDeg - Math.toDegrees(pose.heading()));

                if (Math.abs(headingErrorDeg) < TRACK_DEADBAND_DEG) {
                    turn = 0;
                } else {
                    turn = TRACK_SIGN * clamp(headingErrorDeg * TRACK_TURN_PER_DEG,
                            -TRACK_TURN_MAX, TRACK_TURN_MAX);
                }
            } else {
                turn = -gamepad1.right_stick_x;
            }
            robot.drive(forward, lateral, turn);

            if (gamepad1.left_bumper && !prevLeftBumper) {
                intakeOn = !intakeOn;
            }
            prevLeftBumper = gamepad1.left_bumper;

            // The spit is on x now, so the left trigger is free to turn.
            if (gamepad1.x) {
                robot.intake.spit();
            } else if (intakeOn) {
                robot.intake.run();
            } else {
                robot.intake.stop();
            }

            if (gamepad1.right_bumper && !prevRightBumper) {
                feedOn = !feedOn;
            }
            prevRightBumper = gamepad1.right_bumper;

            // Feeding pushes it in; otherwise the transfer turns slowly
            // backwards so nothing falls into the spinning flywheel.
            if (gamepad1.right_trigger > 0.1 || feedOn) {
                robot.feed.run();
            } else {
                robot.feed.setPower(HOLD_BACK_POWER);
            }

            // The turret subsystem is not used to aim: its motor is only told
            // to hold, and the brake mode keeps it there.
            robot.turret.stop();

            // The flywheel always spins, so a shot never waits for it. The
            // follower updates the pose; nothing aims.
            robot.shooter.setSpeed(FLYWHEEL_SPEED);
            robot.update();

            pose = robot.getPose();
            double distanceToGoal = Math.hypot(pose.x() - GOAL_X, pose.y() - GOAL_Y);

            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("goal", "x %.1f  y %.1f  %.1f in away",
                    GOAL_X, GOAL_Y, distanceToGoal);
            telemetry.addData("turret", "held  angle %.1f deg",
                    robot.turret.getAngleDeg());
            telemetry.addData("flywheel", "%.0f set  %.0f measured  %s",
                    FLYWHEEL_SPEED, robot.shooter.getSpeed(),
                    robot.shooter.atSpeed(AT_SPEED) ? "at speed" : "");
            telemetry.addLine();
            telemetry.addData("intake", "%s  power %.2f", intakeOn ? "on" : "off",
                    robot.intake.getPower());
            telemetry.addData("transfer", "%s  power %.2f", feedOn ? "on" : "holding back",
                    robot.feed.getPower());
            telemetry.update();
        }

        robot.stopAll();
    }

    /** Wraps degrees into -180 to 180, the shortest way round. */
    private static double wrap180(double degrees) {
        while (degrees > 180) {
            degrees -= 360;
        }
        while (degrees < -180) {
            degrees += 360;
        }
        return degrees;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
