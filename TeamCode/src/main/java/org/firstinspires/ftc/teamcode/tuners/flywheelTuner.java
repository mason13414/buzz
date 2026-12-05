package org.firstinspires.ftc.teamcode.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.subsystems.Feed;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@TeleOp(name = "Flywheel Tuner")
public class flywheelTuner extends OpMode {

    /** Intake power while it is toggled on and the trigger is released. */
    private static final double INTAKE_IDLE_POWER = 0.7;

    /** Intake and transfer power while the right trigger is held: shoot. */
    private static final double SHOOT_POWER = 1.0;

    /** Transfer power while the right trigger is released: 0.7 backwards. */
    private static final double TRANSFER_IDLE_POWER = -0.7;

    public DcMotorEx flywheel1;

    public Intake intake;
    public Feed feed;

    public double highVelocity = 1750;
    public double lowVelocity = 1250;

    double curTargetVelocity = highVelocity;

    double F = 0;
    double P = 0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;

    boolean intakeOn = false;
    boolean prevLeftBumper = false;

    @Override
    public void init() {

        // GET MOTOR FROM HARDWARE CONFIGURATION
        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        intake = new Intake(hardwareMap);
        feed = new Feed(hardwareMap);

        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel1.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        flywheel1.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        telemetry.addLine("Flywheel Tuner Initialized");
        telemetry.addLine("y high/low speed, b step size, dpad P/F");
        telemetry.addLine("left bumper toggle intake (runs at 0.7)");
        telemetry.addLine("left trigger spit intake backwards");
        telemetry.addLine("right trigger shoot: intake + transfer full");
        telemetry.addLine("              else transfer back at 0.7");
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

        // THE SAME INTAKE AND TRANSFER CONTROLS AS MAIN TELEOP
        if (gamepad1.left_bumper && !prevLeftBumper) {
            intakeOn = !intakeOn;
        }
        prevLeftBumper = gamepad1.left_bumper;

        // The right trigger is the shot: it speeds the intake up and runs
        // the transfer full power forward while it is held.
        boolean shooting = gamepad1.right_trigger > 0.1;

        if (gamepad1.left_trigger > 0.1) {
            intake.spit();
        } else if (!intakeOn) {
            intake.stop();
        } else if (shooting) {
            intake.setPower(SHOOT_POWER);
        } else {
            intake.setPower(INTAKE_IDLE_POWER);
        }

        if (shooting) {
            feed.run();
        } else {
            feed.setPower(TRANSFER_IDLE_POWER);
        }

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

        telemetry.addData("intake", "%s  power %.2f",
                !intakeOn ? "off" : shooting ? "shooting" : "idle",
                intake.getPower());
        telemetry.addData("transfer", "%s  power %.2f",
                shooting ? "shooting" : "backwards", feed.getPower());

        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel1.setPower(0);
        intake.stop();
        feed.stop();
    }
}
