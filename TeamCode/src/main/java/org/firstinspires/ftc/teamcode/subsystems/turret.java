package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Turret")
public class Turret extends OpMode {

    // ==============================
    // PEDRO
    // ==============================
    private Follower follower;

    // ==============================
    // TURRET
    // ==============================
    private DcMotorEx turretMotor;

    public static double TURRET_P = 0.005;
    public static double TURRET_I = 0.0;
    public static double TURRET_D = 0.0002;

    public static double TICKS_PER_ROTATION = 1130.882;
    public static double TURRET_ZERO = 0.0;
    public static double TURRET_LIMIT = 175.0;

    public static double GOAL_X = 6;
    public static double GOAL_Y = 138;

    private double turretIntegral = 0;
    private double turretLastError = 0;
    private double turretOffsetDeg = 0;

    private final ElapsedTime turretPIDTimer = new ElapsedTime();

    private boolean xPressed = false;
    private boolean leftPressed = false;
    private boolean rightPressed = false;

    // ==============================
    // INIT
    // ==============================
    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        if (RobotContext.lastPose != null) {
            follower.setStartingPose(RobotContext.lastPose);
        } else {
            follower.setStartingPose(
                    new Pose(137, 8, Math.toRadians(90))
            );
        }

        follower.update();

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turretMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        turretPIDTimer.reset();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    // ==============================
    // LOOP
    // ==============================
    @Override
    public void loop() {

        follower.update();

        Pose robotPose = follower.getPose();

        // ==============================
        // DRIVE
        // ==============================
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.65,
                true
        );

        // ==============================
        // TURRET OFFSET
        // ==============================
        if (gamepad2.dpad_left && !leftPressed) {
            turretOffsetDeg += 2;
            leftPressed = true;
        }

        if (!gamepad2.dpad_left) {
            leftPressed = false;
        }

        if (gamepad2.dpad_right && !rightPressed) {
            turretOffsetDeg -= 2;
            rightPressed = true;
        }

        if (!gamepad2.dpad_right) {
            rightPressed = false;
        }

        // ==============================
        // RESET TURRET ENCODER
        // ==============================
        if (gamepad2.x && !xPressed) {

            turretMotor.setMode(
                    DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );

            turretMotor.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );

            turretIntegral = 0;
            turretLastError = 0;

            xPressed = true;
        }

        if (!gamepad2.x) {
            xPressed = false;
        }

        // ==============================
        // TURRET TRACKING
        // ==============================
        double deltaX = GOAL_X - robotPose.getX();
        double deltaY = GOAL_Y - robotPose.getY();

        double angleToGoal = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        double robotHeadingDeg = Math.toDegrees(
                robotPose.getHeading()
        );

        double headingError = angleToGoal - robotHeadingDeg;

        while (headingError > 180) headingError -= 360;
        while (headingError < -180) headingError += 360;

        if (headingError > 170) headingError -= 180;
        else if (headingError < -170) headingError += 180;

        headingError = Math.max(
                -TURRET_LIMIT,
                Math.min(TURRET_LIMIT, headingError)
        );

        double turretDeg =
                TURRET_ZERO + headingError + turretOffsetDeg;

        double targetTicks =
                (turretDeg / 360.0) * TICKS_PER_ROTATION;

        double currentTicks = turretMotor.getCurrentPosition();

        double error = targetTicks - currentTicks;

        double dt = turretPIDTimer.seconds();
        turretPIDTimer.reset();

        if (dt <= 0) dt = 0.001;
        if (dt > 0.05) dt = 0.05;

        turretIntegral += error * dt;

        double derivative =
                (error - turretLastError) / dt;

        double output =
                (TURRET_P * error)
                        + (TURRET_I * turretIntegral)
                        + (TURRET_D * derivative);

        output = Math.max(-1.0, Math.min(1.0, output));

        turretMotor.setPower(output);

        turretLastError = error;

        // ==============================
        // TELEMETRY
        // ==============================
        telemetry.addData("Robot X", robotPose.getX());
        telemetry.addData("Robot Y", robotPose.getY());
        telemetry.addData("Robot Heading", robotHeadingDeg);

        telemetry.addData("Angle To Goal", angleToGoal);
        telemetry.addData("Turret Target", turretDeg);
        telemetry.addData("Turret Offset", turretOffsetDeg);
        telemetry.addData("Turret Error", error);
        telemetry.addData("Turret Power", output);

        telemetry.update();
    }

    @Override
    public void stop() {
        turretMotor.setPower(0);
    }
}
