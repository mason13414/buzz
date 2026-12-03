package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * The main teleop: Pedro Pathing drive plus the intake and transfer.
 * <p>
 * What is still gone because no subsystem backs it: the turret and its encoder
 * zeroing and aim trim, the flywheel spin-up and ready-to-shoot check, and the
 * {@code FancyButton}/{@code RobotSide} helpers.
 * <p>
 * Controls are all on gamepad1; gamepad2 is unused:
 * left stick drives, right stick turns, left bumper toggles the intake,
 * left trigger spits it backwards, right bumper toggles the transfer,
 * right trigger feeds while held.
 */
@TeleOp(name = "Main Teleop", group = "Teleop")
public class MainTeleop extends LinearOpMode {

    private Robot robot;

    private boolean intakeOn = false;
    private boolean feedOn = false;

    /** Edge detection so one button press is one toggle, not one per loop. */
    private boolean prevLeftBumper = false;
    private boolean prevRightBumper = false;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        telemetry.addLine("Main Teleop: Pedro drive, intake and transfer");
        telemetry.addLine();
        telemetry.addLine("left stick    drive");
        telemetry.addLine("right stick   turn");
        telemetry.addLine("left bumper   toggle intake");
        telemetry.addLine("left trigger  spit intake backwards");
        telemetry.addLine("right bumper  toggle transfer");
        telemetry.addLine("right trigger feed while held");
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

            if (gamepad1.left_trigger > 0.1) {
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

            if (gamepad1.right_trigger > 0.1 || feedOn) {
                robot.feed.run();
            } else {
                robot.feed.stop();
            }

            robot.update();

            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f deg",
                    robot.getPose().x(), robot.getPose().y(),
                    Math.toDegrees(robot.getPose().heading()));
            telemetry.addData("intake", "%s  power %.2f", intakeOn ? "on" : "off", robot.intake.getPower());
            telemetry.addData("transfer", "%s  power %.2f", feedOn ? "on" : "off", robot.feed.getPower());
            telemetry.update();
        }

        robot.stopAll();
    }
}
