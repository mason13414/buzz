package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Finds the flywheel speed a distance from the hive needs.
 * <p>
 * The robot starts at {@link #START_X}, {@link #START_Y} facing {@link
 * #START_HEADING_DEG}, and the hive is at {@link #HIVE_X}, {@link #HIVE_Y}, so
 * the screen always shows how far the robot is from it right now. Drive to a
 * distance, step the speed until the shots land, and read the pair off the
 * screen: that is one row of the table in {@link Shooter#speedForDistance}.
 * <p>
 * The speed is in the same units the flywheel tuner used, because it is the
 * same number {@link Shooter#setSpeed} hands to the motor. The flywheel runs
 * on {@link Shooter}'s final gains, never a hand-mixed power, so whatever
 * works here is what teleop will do.
 * <p>
 * The intake and the transfer are on real buttons too: a speed is only right
 * when the game elements actually go in and through.
 * <p>
 * Controls, all on gamepad1:
 * <ul>
 *   <li>left stick drives, right stick turns (Pedro manual mode)</li>
 *   <li>dpad left/right: the speed, -/+ {@link Shooter#SPEED_STEP}</li>
 *   <li>a: flywheel on or off at the chosen speed</li>
 *   <li>left bumper toggles the intake; right bumper toggles the transfer</li>
 *   <li>y: put the robot back at the start pose</li>
 *   <li>x: stop the flywheel, the intake and the transfer</li>
 * </ul>
 */
@TeleOp(name = "Speed From Distance Tuner", group = "Tuning")
public class SpeedFromDistanceTuner extends LinearOpMode {

    /** Where this OpMode puts the robot at the start, in inches and degrees. */
    private static final double START_X = 58.0;
    private static final double START_Y = 42.0;
    private static final double START_HEADING_DEG = 90.0;

    /** The hive: the point the distance on the screen is measured from. */
    private static final double HIVE_X = 58.0;
    private static final double HIVE_Y = 51.0;

    /** Close enough to call the flywheel up to speed, in the same units. */
    private static final double AT_SPEED = 50.0;

    private Robot robot;

    private double targetSpeed = Shooter.MIN_SPEED;
    private boolean flywheelOn = true;
    private boolean intakeOn = false;
    private boolean feedOn = false;

    /** Edge detection so one button press is one action, not one per loop. */
    private boolean prevSpeedDown = false;
    private boolean prevSpeedUp = false;
    private boolean prevFlywheel = false;
    private boolean prevIntake = false;
    private boolean prevFeed = false;
    private boolean prevReset = false;
    private boolean prevStop = false;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        robot.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        telemetry.addLine("Speed From Distance Tuner");
        telemetry.addLine("hive at x " + HIVE_X + ", y " + HIVE_Y);
        telemetry.addLine("flywheel " + Shooter.MIN_SPEED + " to " + Shooter.MAX_SPEED
                + ", " + Shooter.SPEED_STEP + " per press");
        telemetry.addLine();
        telemetry.addLine("left stick    drive    right stick  turn");
        telemetry.addLine("dpad L/R      speed -/+ " + Shooter.SPEED_STEP);
        telemetry.addLine("a             flywheel on/off");
        telemetry.addLine("left bumper   toggle intake");
        telemetry.addLine("right bumper  toggle transfer");
        telemetry.addLine("y             back to the start pose");
        telemetry.addLine("x             stop everything");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Pedro manual mode, exactly as MainTeleop drives: the test must
            // drive the same way the match will.
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            robot.drive(forward, lateral, turn);

            if (gamepad1.dpad_left && !prevSpeedDown) {
                targetSpeed = Math.max(Shooter.MIN_SPEED, targetSpeed - Shooter.SPEED_STEP);
            }
            prevSpeedDown = gamepad1.dpad_left;

            if (gamepad1.dpad_right && !prevSpeedUp) {
                targetSpeed = Math.min(Shooter.MAX_SPEED, targetSpeed + Shooter.SPEED_STEP);
            }
            prevSpeedUp = gamepad1.dpad_right;

            if (gamepad1.a && !prevFlywheel) {
                flywheelOn = !flywheelOn;
            }
            prevFlywheel = gamepad1.a;

            if (gamepad1.left_bumper && !prevIntake) {
                intakeOn = !intakeOn;
            }
            prevIntake = gamepad1.left_bumper;

            if (gamepad1.right_bumper && !prevFeed) {
                feedOn = !feedOn;
            }
            prevFeed = gamepad1.right_bumper;

            if (gamepad1.y && !prevReset) {
                robot.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
            }
            prevReset = gamepad1.y;

            if (gamepad1.x && !prevStop) {
                flywheelOn = false;
                intakeOn = false;
                feedOn = false;
            }
            prevStop = gamepad1.x;

            if (flywheelOn) {
                robot.shooter.setSpeed(targetSpeed);
            } else {
                robot.shooter.stop();
            }
            if (intakeOn) {
                robot.intake.run();
            } else {
                robot.intake.stop();
            }
            if (feedOn) {
                robot.feed.run();
            } else {
                robot.feed.stop();
            }

            // Fresh pose first, then the turret points at the hive as well, so
            // the test shoots at the same target the distance is measured to.
            robot.update(HIVE_X, HIVE_Y);

            Pose pose = robot.getPose();
            double distance = Math.hypot(pose.x() - HIVE_X, pose.y() - HIVE_Y);

            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("distance to hive", "%.1f in", distance);
            telemetry.addData("table at this distance", "%.0f (a guess, see TODO)",
                    Shooter.speedForDistance(distance));
            telemetry.addLine();
            telemetry.addData("speed chosen", "%.0f%s", targetSpeed,
                    flywheelOn ? "" : "  (flywheel off)");
            telemetry.addData("flywheel", "%.0f  %s", robot.shooter.getSpeed(),
                    flywheelOn && robot.shooter.atSpeed(AT_SPEED) ? "at speed" : "");
            telemetry.addData("gains", "P %.1f  I %.1f  D %.1f  F %.1f",
                    Shooter.P, Shooter.I, Shooter.D, Shooter.F);
            telemetry.addLine();
            telemetry.addData("intake", intakeOn ? "on" : "off");
            telemetry.addData("transfer", feedOn ? "on" : "off");
            telemetry.addData("turret", "%.1f deg, target %.1f deg",
                    robot.turret.getAngleDeg(), robot.turret.getTargetDeg());
            telemetry.update();
        }

        robot.stopAll();
    }
}
