package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * The blue teleop: the red teleop's field points mirrored across the field. Pedro Pathing drive, the turret, the intake and the transfer.
 * <p>
 * This is where the field is decided: the point the turret aims at and the pose
 * the robot starts on live here, and the subsystems just do what they are told.
 * <p>
 * The flywheel speed follows the measured distance: the robot's pose gives the
 * distance to the goal and {@link Shooter#speedForDistance} turns that into a
 * speed, re-sent every loop as the robot drives. Still gone because no
 * subsystem backs them: the ready-to-shoot check and the
 * {@code FancyButton}/{@code RobotSide} helpers.
 * <p>
 * gamepad1 drives and runs the mechanisms:
 * left stick drives, right stick turns, left bumper toggles the intake,
 * left trigger spits it backwards, right trigger shoots,
 * x toggles the servo between 0 and 0.4.
 * <p>
 * The intake is still a toggle: while it is on it runs at 0.7, easy on the
 * wheels, and holding the right trigger raises it to full power. The transfer
 * idles backwards at 0.7 and runs full power forward while the trigger is held.
 * gamepad2 aims: dpad right picks goal 1, dpad left picks goal 2, dpad up/down
 * trim the turret, y re-zeros its encoder, and x is the failsafe that locks the
 * turret at zero and stops it aiming until it is pressed again.
 */
@TeleOp(name = "Blue Teleop", group = "Teleop")
public class BlueTeleop extends LinearOpMode {

    /**
     * The default goal point, in inches; dpad right on gamepad2 picks it.
     * Red's (58, 52) mirrored across both centre lines: (144 - 58, 144 - 52).
     */
    private static final double GOAL1_X = 86.0;
    private static final double GOAL1_Y = 92.0;

    /**
     * The second goal point, in inches; dpad left on gamepad2 picks it.
     * Red's (58, 90) mirrored across both centre lines: (144 - 58, 144 - 90).
     */
    private static final double GOAL2_X = 86.0;
    private static final double GOAL2_Y = 54.0;

    /**
     * Where this OpMode puts the robot at the start, in inches and degrees;
     * red's (58, 44, 90) mirrored, which also turns the heading 180 degrees.
     */
    private static final double START_X = 86.0;
    private static final double START_Y = 100.0;
    private static final double START_HEADING_DEG = 270.0;

    /** Each bump of gamepad2's dpad up/down trims the turret by this many degrees. */
    private static final double TRIM_DEG = 2.0;

    /** Close enough to call the turret on target, in degrees. */
    private static final double AT_TARGET_DEG = 1.0;

    /** Heading the turret is pinned to while the failsafe is on, in degrees. */
    private static final double TURRET_LOCK_DEG = 0.0;

    /** Intake power while it is toggled on and the trigger is released: 0.7, easy on the wheels. */
    private static final double INTAKE_IDLE_POWER = 0.7;

    /** Transfer power while the right trigger is released: 0.7 backwards. */
    private static final double TRANSFER_IDLE_POWER = -0.7;

    /** Intake and transfer power while the right trigger is held: shoot, faster intake. */
    private static final double SHOOT_POWER = 1.0;

    /** Rounding step for the flywheel speed, so a drifting pose does not rewrite it every loop. */
    private static final double FLYWHEEL_STEP = 5.0;

    /** Where the hard reset puts the robot, in inches and degrees, for relocalizing against a known spot. */
    private static final double RESET_X = 134.5;
    private static final double RESET_Y = 135.5;
    private static final double RESET_HEADING_DEG = 270.0;

    private Robot robot;

    private boolean intakeOn = false;

    /** True when goal 2 is selected; goal 1 is the default. */
    private boolean secondGoal = false;

    /** True while the failsafe holds the turret at zero instead of aiming. */
    private boolean turretLocked = false;

    /** Edge detection so one button press is one action, not one per loop. */
    private boolean prevLeftBumper = false;
    private boolean prevToggleServoButton = false;
    private boolean prevTrimUp = false;
    private boolean prevTrimDown = false;
    private boolean prevGoal1 = false;
    private boolean prevGoal2 = false;
    private boolean prevResetTurret = false;
    private boolean prevResetPose = false;
    private boolean prevTurretLock = false;

    /** Distance from a pose to the active goal, in inches. */
    private static double distanceToGoal(Pose pose, double goalX, double goalY) {
        return Math.hypot(goalX - pose.x(), goalY - pose.y());
    }

    /** Flywheel speed for a distance, in the tuner's units, from the measured table. */
    private static double flywheelSpeedFor(double distanceInches) {
        return Math.round(Shooter.speedForDistance(distanceInches) / FLYWHEEL_STEP) * FLYWHEEL_STEP;
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // If an auto just ran, start from where it finished instead of this
        // OpMode's own start pose. Null means no auto has run since the app
        // started, so the teleop's start pose is used.
        Pose handedOver = OpModeStorage.autonomousEndPose;
        if (handedOver != null) {
            robot.setPose(handedOver);
        } else {
            robot.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        }

        // Nothing moves during init: the flywheel stays stopped until start.

        telemetry.addLine("Blue Teleop: Pedro drive, turret, intake and transfer");
        telemetry.addLine();
        telemetry.addLine("left stick    drive");
        telemetry.addLine("right stick   turn");
        telemetry.addLine("left bumper   toggle intake (runs at 0.7)");
        telemetry.addLine("left trigger  spit intake backwards");
        telemetry.addLine("right trigger shoot: intake + transfer full");
        telemetry.addLine("              else transfer back at 0.7");
        telemetry.addLine("x             toggle servo 0.4 <-> 0");
        telemetry.addLine("dpad R        goal 1 (default)");
        telemetry.addLine("dpad L        goal 2 (86, 54)");
        telemetry.addLine("dpad U/D      trim turret 2 deg");
        telemetry.addLine("gamepad2 x    lock turret at 0 (failsafe, press again to release)");
        telemetry.addLine("gamepad2 y    re-zero turret encoder");
        telemetry.addLine("dpad up       hard reset pose to 134.5, 135.5");
        telemetry.addLine("flywheel      speed follows the goal distance");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Robot-centric drive: the same behavior as last season, expressed through
            // Pedro 3's manual mode instead of hand-mixed motor powers.
            // If strafing is inverted on the real robot, flip the left_stick_x sign.
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;
            robot.drive(forward, lateral, turn);

            if (gamepad1.left_bumper && !prevLeftBumper) {
                intakeOn = !intakeOn;
            }
            prevLeftBumper = gamepad1.left_bumper;

            // One press flips the servo to the other end: 0 to 0.4, or back.
            if (gamepad1.x && !prevToggleServoButton) {
                robot.toggleServo.toggle();
            }
            prevToggleServoButton = gamepad1.x;

            // The right trigger is the shot: it speeds the intake up and runs
            // the transfer full power forward while it is held.
            boolean shooting = gamepad1.right_trigger > 0.1;

            if (gamepad1.left_trigger > 0.1) {
                robot.intake.spit();
            } else if (!intakeOn) {
                robot.intake.stop();
            } else if (shooting) {
                robot.intake.setPower(SHOOT_POWER);
            } else {
                robot.intake.setPower(INTAKE_IDLE_POWER);
            }

            if (shooting) {
                robot.feed.run();
            } else {
                robot.feed.setPower(TRANSFER_IDLE_POWER);
            }

            if (gamepad2.dpad_up && !prevTrimUp) {
                robot.turret.adjustTarget(TRIM_DEG);
            }
            prevTrimUp = gamepad2.dpad_up;

            if (gamepad2.dpad_down && !prevTrimDown) {
                robot.turret.adjustTarget(-TRIM_DEG);
            }
            prevTrimDown = gamepad2.dpad_down;

            // Goal selection: right picks the default goal, left the second one.
            if (gamepad2.dpad_right && !prevGoal1) {
                secondGoal = false;
            }
            prevGoal1 = gamepad2.dpad_right;

            if (gamepad2.dpad_left && !prevGoal2) {
                secondGoal = true;
            }
            prevGoal2 = gamepad2.dpad_left;

            // Failsafe: x pins the turret at zero and stops it aiming. Press it
            // again to hand the turret back to the selected goal.
            if (gamepad2.x && !prevTurretLock) {
                turretLocked = !turretLocked;
            }
            prevTurretLock = gamepad2.x;

            if (gamepad2.y && !prevResetTurret) {
                robot.turret.resetEncoder();
            }
            prevResetTurret = gamepad2.y;

            // Hard reset: put the pose back on a known spot, in case the
            // localizer has drifted over the match.
            if (gamepad1.dpad_up && !prevResetPose) {
                robot.setPose(new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG)));
            }
            prevResetPose = gamepad1.dpad_up;

            // Point the turret at whichever goal is selected, or hold it at zero
            // when the failsafe is on. Only one of these updates the follower,
            // so the pose is ticked exactly once per loop either way.
            double goalX = secondGoal ? GOAL2_X : GOAL1_X;
            double goalY = secondGoal ? GOAL2_Y : GOAL1_Y;
            if (turretLocked) {
                robot.follower.update();
                robot.turret.setTargetAngle(TURRET_LOCK_DEG);
            } else {
                robot.turret.setGoal(goalX, goalY);
                robot.turret.update();
            }

            Pose pose = robot.getPose();

            // The shot gets harder as the robot backs off, so follow the distance.
            double goalDistance = distanceToGoal(pose, goalX, goalY);
            robot.shooter.setSpeed(flywheelSpeedFor(goalDistance));

            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("turret", "%s  angle %.1f deg  target %.1f deg",
                    robot.turret.isAtTarget(AT_TARGET_DEG) ? "on target" : "moving",
                    robot.turret.getCurrentAngle(), robot.turret.getTargetAngle());
            telemetry.addData("turret lock", turretLocked ? "LOCKED at 0 deg (failsafe)" : "off");
            telemetry.addData("turret power", "%.2f  trim %.0f deg  error %.0f ticks",
                    robot.turret.getPower(), robot.turret.getTargetOffset(),
                    robot.turret.getError());
            telemetry.addData("intake", "%s  power %.2f",
                    !intakeOn ? "off" : shooting ? "shooting" : "idle",
                    robot.intake.getPower());
            telemetry.addData("goal", "%.0f, %.0f  (goal %s)",
                    goalX, goalY, secondGoal ? "2" : "1");
            telemetry.addData("goal distance", "%.1f in", goalDistance);
            telemetry.addData("flywheel", "%.0f of %.0f",
                    robot.shooter.getSpeed(), robot.shooter.getTargetSpeed());
            telemetry.addData("transfer", "%s  power %.2f",
                    shooting ? "shooting" : "backwards", robot.feed.getPower());
            telemetry.addData("toggle servo", "target %.2f  position %.2f",
                    robot.toggleServo.getTargetPosition(), robot.toggleServo.getPosition());
            telemetry.update();
        }

        robot.stopAll();
    }
}
