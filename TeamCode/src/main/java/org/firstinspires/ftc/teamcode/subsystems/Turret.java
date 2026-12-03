package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The aiming turret.
 * <p>
 * Motor: a goBILDA 5203 Series Yellow Jacket 435 rpm (5203-2402-0014, 13.7:1) with
 * its stock 384.5 counts-per-revolution encoder, geared down another 2:1 to the
 * turret. So the turret turns at most 435 / 2 = 217.5 rpm, which is 1305 deg/s,
 * and one turret revolution is 384.5 * 2 = 769 encoder counts.
 * <p>
 * The gains are on degrees rather than ticks, so retuning the encoder or the
 * gearing does not change them. If the turret drives away from the target, the
 * motor is mounted backwards: set the motor direction to REVERSE in the robot
 * configuration, do not flip the gains.
 * <p>
 * Jitter: three things keep this quiet. Inside {@link #TURRET_TOLERANCE} the PID
 * is cut and the brake mode holds the turret, the integral only accumulates near
 * the target and is clamped so it cannot wind up, and the derivative is low-pass
 * filtered because 769 counts per revolution makes a raw derivative very noisy.
 * Tune it with {@code teleop/TurretTuner}.
 * <p>
 * This class does not decide where to shoot: {@link #aimAt} is handed the robot
 * pose and the goal point every loop. The goal and the starting pose live in
 * MainTeleop.
 */
public class Turret {

    /** Motor name in the robot configuration. */
    public static final String MOTOR_NAME = "turret";

    /** 435 rpm at the motor's output shaft, no load, 12 V. */
    public static final double MOTOR_FREE_RPM = 435.0;
    /** Two motor turns per turret turn. */
    public static final double GEAR_RATIO = 2.0;
    /** 435 / 2 = 217.5 rpm at the turret. */
    public static final double TURRET_FREE_RPM = MOTOR_FREE_RPM / GEAR_RATIO;
    /** 217.5 rpm * 6 = 1305 deg per second, no load. */
    public static final double TURRET_FREE_DEG_PER_SEC = TURRET_FREE_RPM * 6.0;

    /** goBILDA 5203-2402-0014: 384.5 counts per revolution of its output shaft. */
    public static final double COUNTS_PER_MOTOR_REV = 384.5;
    /** ... plus the 2:1 stage to the turret: 769 counts per turret revolution. */
    public static final double COUNTS_PER_TURRET_REV = COUNTS_PER_MOTOR_REV * GEAR_RATIO;

    /** Power per degree of error. */
    public static double TURRET_P = 0.02;
    /** Power per degree-second of accumulated error; 0 until it is needed. */
    public static double TURRET_I = 0.0;
    /** Power per degree per second of change. */
    public static double TURRET_D = 0.005;

    /** Fraction of the old derivative kept each loop; 0.8 = heavy smoothing. */
    public static double TURRET_D_FILTER = 0.8;
    /** The integral only runs inside this many degrees of the target. */
    public static double TURRET_I_BAND = 10.0;
    /** Cap on the integral, in degree-seconds, so it cannot wind up. */
    public static double TURRET_I_LIMIT = 100.0;

    /** Turret degrees the encoder zero sits at. */
    public static double TURRET_ZERO = 0.0;
    /** The turret stops at +/-175 deg so it cannot run into its own wiring. */
    public static double TURRET_LIMIT = 175.0;
    /** Close enough to call it on target, and inside this the PID cuts out. */
    public static double TURRET_TOLERANCE = 2.0;

    private final DcMotorEx motor;

    private double integral = 0;
    private double lastError = 0;
    private double derivativeFiltered = 0;
    private double offsetDeg = 0;
    private double targetDeg = 0;
    private double power = 0;

    private final ElapsedTime pidTimer = new ElapsedTime();

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // A turret must hold its aim when the power stops, or it drifts off target.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetEncoder();
    }

    /** Makes wherever the turret points right now the new zero. */
    public void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        integral = 0;
        lastError = 0;
        derivativeFiltered = 0;
        pidTimer.reset();
    }

    /**
     * Points the turret at a field point and drives it there. Call once per loop,
     * after the follower has updated the pose.
     *
     * @param robotPose where the robot is and which way it faces
     * @param goalX     field X of the point to aim at, in inches
     * @param goalY     field Y of the point to aim at, in inches
     */
    public void aimAt(Pose robotPose, double goalX, double goalY) {
        double angleToGoal = Math.toDegrees(
                Math.atan2(goalY - robotPose.y(), goalX - robotPose.x()));
        double robotHeadingDeg = Math.toDegrees(robotPose.heading());

        double headingError = wrap180(angleToGoal - robotHeadingDeg);

        // The turret can also shoot with its back to the goal, so an error near
        // 180 deg is the same shot turned around; take the shorter way.
        if (headingError > 170) {
            headingError -= 180;
        } else if (headingError < -170) {
            headingError += 180;
        }

        double wanted = TURRET_ZERO + headingError + offsetDeg;
        targetDeg = clamp(wanted, -TURRET_LIMIT, TURRET_LIMIT);

        driveToTarget();
    }

    /**
     * Turns the turret to an absolute angle, for the tuner and for tests.
     *
     * @param degrees turret degrees relative to the zero, clamped to the limit
     */
    public void setTargetDeg(double degrees) {
        targetDeg = clamp(degrees, -TURRET_LIMIT, TURRET_LIMIT);
        driveToTarget();
    }

    /**
     * Drives the motor directly, bypassing the PID, for checking direction and
     * the encoder in a tuner. The next {@link #aimAt} or {@link #setTargetDeg}
     * takes over again.
     */
    public void jog(double jogPower) {
        power = clamp(jogPower, -1.0, 1.0);
        motor.setPower(power);

        // Do not let the loop time and error from before the jog spike the PID.
        integral = 0;
        lastError = targetDeg - getAngleDeg();
        derivativeFiltered = 0;
        pidTimer.reset();
    }

    /** The PID: degrees of error in, motor power out, quiet inside the deadband. */
    private void driveToTarget() {
        double error = targetDeg - getAngleDeg();

        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) {
            dt = 0.001;
        }
        if (dt > 0.05) {
            dt = 0.05;
        }

        // Inside the deadband, stop correcting: the brake mode holds the turret and
        // hunting back and forth across the encoder's last count is the jitter.
        if (Math.abs(error) < TURRET_TOLERANCE) {
            integral = 0;
            lastError = error;
            derivativeFiltered = 0;
            power = 0;
            motor.setPower(0);
            return;
        }

        // Only integrate close to the target, and never past the cap, or a long
        // drive to one side winds up and overshoots back and forth.
        if (Math.abs(error) < TURRET_I_BAND) {
            integral = clamp(integral + (error * dt), -TURRET_I_LIMIT, TURRET_I_LIMIT);
        }

        double rawDerivative = (error - lastError) / dt;
        derivativeFiltered += (rawDerivative - derivativeFiltered)
                * (1.0 - TURRET_D_FILTER);

        double output = (TURRET_P * error)
                + (TURRET_I * integral)
                + (TURRET_D * derivativeFiltered);

        power = clamp(output, -1.0, 1.0);
        motor.setPower(power);

        lastError = error;
    }

    /** Bumps the aim trim, in turret degrees; the dpad in teleop moves it by 2. */
    public void nudgeOffset(double degrees) {
        offsetDeg = clamp(offsetDeg + degrees, -TURRET_LIMIT, TURRET_LIMIT);
    }

    /** Turret angle the encoder reads now, in degrees, zeroed by {@link #resetEncoder}. */
    public double getAngleDeg() {
        return TURRET_ZERO + ticksToDegrees(motor.getCurrentPosition());
    }

    /** Turret angle the turret is driving to, in degrees. */
    public double getTargetDeg() {
        return targetDeg;
    }

    /** Target minus measured, in degrees: positive means drive up. */
    public double getErrorDeg() {
        return targetDeg - getAngleDeg();
    }

    /** Motor power applied on the last loop, -1 to 1. */
    public double getPower() {
        return power;
    }

    /** The manual aim trim added by the dpad, in degrees. */
    public double getOffsetDeg() {
        return offsetDeg;
    }

    /** True when the turret is inside {@link #TURRET_TOLERANCE} of its target. */
    public boolean atTarget() {
        return Math.abs(getErrorDeg()) < TURRET_TOLERANCE;
    }

    public void stop() {
        power = 0;
        motor.setPower(0);
    }

    public static double ticksToDegrees(double ticks) {
        return ticks * 360.0 / COUNTS_PER_TURRET_REV;
    }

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
