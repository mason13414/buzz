package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Feed;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * The main teleop. It only touches the hardware this year's subsystems actually own:
 * {@link Intake} and {@link Feed}.
 * <p>
 * Everything from last season that has no subsystem behind it is gone: drive/Pedro
 * following, the turret and its encoder zeroing and aim trim, the flywheel spin-up
 * and ready-to-shoot check, the pose and distance telemetry, and the
 * {@code FancyButton}/{@code RobotSide} helpers. There is no drive subsystem in the
 * project, so this OpMode does not move the robot.
 * <p>
 * Controls are all on gamepad1; gamepad2 is unused:
 * left bumper toggles the intake, left trigger spits it backwards,
 * right bumper toggles the transfer, right trigger feeds while held.
 */
@TeleOp(name = "Main Teleop", group = "Teleop")
public class MainTeleop extends LinearOpMode {

    private Intake intake;
    private Feed feed;

    private boolean intakeOn = false;
    private boolean feedOn = false;

    /** Edge detection so one button press is one toggle, not one per loop. */
    private boolean prevLeftBumper = false;
    private boolean prevRightBumper = false;

    @Override
    public void runOpMode() {
        intake = new Intake(hardwareMap);
        feed = new Feed(hardwareMap);

        telemetry.addLine("Main Teleop: intake and transfer only");
        telemetry.addLine();
        telemetry.addLine("left bumper   toggle intake");
        telemetry.addLine("left trigger  spit intake backwards");
        telemetry.addLine("right bumper  toggle transfer");
        telemetry.addLine("right trigger feed while held");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.left_bumper && !prevLeftBumper) {
                intakeOn = !intakeOn;
            }
            prevLeftBumper = gamepad1.left_bumper;

            if (gamepad1.left_trigger > 0.1) {
                intake.spit();
            } else if (intakeOn) {
                intake.run();
            } else {
                intake.stop();
            }

            if (gamepad1.right_bumper && !prevRightBumper) {
                feedOn = !feedOn;
            }
            prevRightBumper = gamepad1.right_bumper;

            if (gamepad1.right_trigger > 0.1 || feedOn) {
                feed.run();
            } else {
                feed.stop();
            }

            telemetry.addData("intake", "%s  power %.2f", intakeOn ? "on" : "off", intake.getPower());
            telemetry.addData("transfer", "%s  power %.2f", feedOn ? "on" : "off", feed.getPower());
            telemetry.update();
        }

        intake.stop();
        feed.stop();
    }
}
