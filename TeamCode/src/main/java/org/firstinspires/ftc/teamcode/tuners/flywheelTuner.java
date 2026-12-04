
package org.firstinspires.ftc.teamcode.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Flywheel Tuner")
public class flywheelTuner extends OpMode {

    public DcMotorEx flywheel1;

    public double highVelocity = 1750;
    public double lowVelocity = 1250;

    double curTargetVelocity = highVelocity;

    double F = 0;
    double P = 0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;

    @Override
    public void init() {

        // GET MOTOR FROM HARDWARE CONFIGURATION
        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");

        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel1.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        flywheel1.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        telemetry.addLine("Flywheel Tuner Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        // SWITCH TARGET VELOCITY
        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == highVelocity) {
                curTargetVelocity = lowVelocity;
            } else {
                curTargetVelocity = highVelocity;
            }
        }

        // CHANGE STEP SIZE
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // ADJUST F
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        // ADJUST P
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        // UPDATE PIDF
        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        flywheel1.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        // SET TARGET VELOCITY
        flywheel1.setVelocity(curTargetVelocity);

        // READ VELOCITY
        double curVelocity = flywheel1.getVelocity();

        double error = curTargetVelocity - curVelocity;

        // TELEMETRY
        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", curVelocity);
        telemetry.addData("Error", error);

        telemetry.addData("P", P);
        telemetry.addData("F", F);

        telemetry.addData("Step Size", stepSizes[stepIndex]);

        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel1.setPower(0);
    }
}
