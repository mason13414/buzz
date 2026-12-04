package org.firstinspires.ftc.teamcode.subsystems;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The aiming turret, an encoder-count PID on its motor's power.
 * <p>
 * The follower is not created here: {@link Robot} owns the one Pedro 3 follower
 * and hands it in, so the turret and the drive share one localizer instead of
 * two Pinpoint drivers fighting over the same sensor. {@link #update} updates
 * that follower and then aims, which is why it replaces
 * {@code Robot.update(goalX, goalY)}'s job of reading the pose.
 * <p>
 * The goal is field absolute and set by teleop with {@link #setGoal}; the aim
 * trim ({@link #adjustTarget}) and the encoder zero ({@link #resetEncoder})
 * live with the teleop's controls, not here.
 */
public class Turret {

    // =============================================
    // HARDWARE
    // =============================================

    private final DcMotorEx turretMotor;
    private final Follower follower;

    // =============================================
    // PID CONSTANTS
    // =============================================

    public static double TURRET_P = 0.005;
    public static double TURRET_I = 0.0;
    public static double TURRET_D = 0.0002;

    // =============================================
    // TURRET SETTINGS
    // =============================================

    public static double TICKS_PER_ROTATION = 1075.4;

    public static double TURRET_ZERO = 0.0;
    public static double TURRET_LIMIT = 175.0;

    // =============================================
    // PID VARIABLES
    // =============================================

    private double integral = 0;
    private double lastError = 0;

    private final ElapsedTime pidTimer = new ElapsedTime();

    private double targetAngle = 0;
    private double targetTicks = 0;
    private double error = 0;
    private double output = 0;

    private double targetOffsetDeg = 0;

    // =============================================
    // GOAL
    // =============================================

    private Pose goalPosition;

    // =============================================
    // CONSTRUCTOR
    // =============================================

    public Turret(HardwareMap hardwareMap, Follower follower) {

        this.follower = follower;

        // Initialize turret
        turretMotor = hardwareMap.get(
                DcMotorEx.class,
                "turret"
        );

        turretMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        turretMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        turretMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        pidTimer.reset();
    }

    // =============================================
    // MAIN UPDATE
    // =============================================

    public void update() {

        // Update Pedro localization
        follower.update();

        // Nothing to aim at until teleop sets the goal
        if (goalPosition == null) {
            stop();
            return;
        }

        // Get robot position
        Pose robotPose = follower.pose();

        if (robotPose == null) {
            stop();
            return;
        }

        // Calculate angle to goal
        double deltaX = goalPosition.x() - robotPose.x();
        double deltaY = goalPosition.y() - robotPose.y();

        double angleToGoal = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        double robotHeadingDeg = Math.toDegrees(
                robotPose.heading()
        );

        double headingError = angleToGoal - robotHeadingDeg;

        // Normalize heading
        while (headingError > 180) {
            headingError -= 360;
        }

        while (headingError < -180) {
            headingError += 360;
        }

        // Choose the closer shooting direction
        if (headingError > 170) {
            headingError -= 180;
        } else if (headingError < -170) {
            headingError += 180;
        }

        // Apply turret limits
        headingError = Math.max(
                -TURRET_LIMIT,
                Math.min(TURRET_LIMIT, headingError)
        );

        // Calculate final target
        targetAngle = TURRET_ZERO
                + headingError
                + targetOffsetDeg;

        targetAngle = Math.max(
                -TURRET_LIMIT,
                Math.min(TURRET_LIMIT, targetAngle)
        );

        // Run PID
        calculatePID();
    }

    // =============================================
    // PID CONTROLLER
    // =============================================

    private void calculatePID() {

        targetTicks = (targetAngle / 360.0)
                * TICKS_PER_ROTATION;

        double currentTicks = turretMotor.getCurrentPosition();

        error = targetTicks - currentTicks;

        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (dt <= 0) {
            dt = 0.001;
        }

        if (dt > 0.05) {
            dt = 0.05;
        }

        integral += error * dt;

        double derivative = (error - lastError) / dt;

        output =
                (TURRET_P * error)
                        + (TURRET_I * integral)
                        + (TURRET_D * derivative);

        output = Math.max(
                -1.0,
                Math.min(1.0, output)
        );

        turretMotor.setPower(output);

        lastError = error;
    }

    // =============================================
    // GOAL CONFIGURATION
    // =============================================

    public void setGoal(Pose newGoal) {
        goalPosition = newGoal;
    }

    public void setGoal(double x, double y) {
        goalPosition = new Pose(x, y);
    }

    public Pose getGoal() {
        return goalPosition;
    }

    // =============================================
    // AIMING OFFSET
    // =============================================

    public void adjustTarget(double degrees) {
        targetOffsetDeg += degrees;
    }

    public void setTargetOffset(double degrees) {
        targetOffsetDeg = degrees;
    }

    public void resetTargetOffset() {
        targetOffsetDeg = 0;
    }

    public double getTargetOffset() {
        return targetOffsetDeg;
    }

    // =============================================
    // ENCODER
    // =============================================

    public void resetEncoder() {

        turretMotor.setPower(0);

        turretMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        turretMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        integral = 0;
        lastError = 0;

        pidTimer.reset();
    }

    public double getEncoderPosition() {
        return turretMotor.getCurrentPosition();
    }

    // =============================================
    // MANUAL ANGLE
    // =============================================

    public void setTargetAngle(double degrees) {

        targetAngle = Math.max(
                -TURRET_LIMIT,
                Math.min(TURRET_LIMIT, degrees)
        );

        calculatePID();
    }

    // =============================================
    // GETTERS
    // =============================================

    public double getCurrentAngle() {

        return (turretMotor.getCurrentPosition()
                / TICKS_PER_ROTATION) * 360.0;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getTargetTicks() {
        return targetTicks;
    }

    public double getError() {
        return error;
    }

    public double getPower() {
        return output;
    }

    public boolean isAtTarget(double toleranceDegrees) {

        double toleranceTicks =
                (toleranceDegrees / 360.0)
                        * TICKS_PER_ROTATION;

        return Math.abs(error) <= toleranceTicks;
    }

    // =============================================
    // PEDRO FOLLOWER ACCESS
    // =============================================

    public Follower getFollower() {
        return follower;
    }

    public Pose getRobotPose() {
        return follower.pose();
    }

    // =============================================
    // STOP
    // =============================================

    public void stop() {
        turretMotor.setPower(0);
        output = 0;
    }
}
