package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Flywheel Test", group = "Test")
public class flywheelTest extends LinearOpMode {

    private DcMotor flywheel1;
    private DcMotor intake;
    private DcMotor transfer;

    private double flywheelPower = 0.1;

    @Override
    public void runOpMode() {

        // Initialize motors
        flywheel1 = hardwareMap.get(DcMotor.class, "flywheel1");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        // Set initial motor powers
        flywheel1.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);

        telemetry.addLine("Flywheel Test Ready");
        telemetry.update();

        waitForStart();

        boolean previousUp = false;
        boolean previousDown = false;

        while (opModeIsActive()) {

            // D-PAD UP: Increase flywheel by 10%
            if (gamepad1.dpad_up && !previousUp) {
                flywheelPower = Math.min(1.0, flywheelPower + 0.1);
            }

            // D-PAD DOWN: Decrease flywheel by 10%
            if (gamepad1.dpad_down && !previousDown) {
                flywheelPower = Math.max(0.1, flywheelPower - 0.1);
            }

            previousUp = gamepad1.dpad_up;
            previousDown = gamepad1.dpad_down;

            // Run motors
            flywheel1.setPower(flywheelPower);
            intake.setPower(1.0);
            transfer.setPower(1.0);

            // Telemetry
            telemetry.addData("Flywheel 1 Power", "%.0f%%", flywheelPower * 100);
            telemetry.addData("Intake Power", "100%%");
            telemetry.addData("Transfer Power", "100%%");
            telemetry.addData("D-PAD UP", "Increase Flywheel");
            telemetry.addData("D-PAD DOWN", "Decrease Flywheel");
            telemetry.update();
        }

        // Stop motors
        flywheel1.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }
}
