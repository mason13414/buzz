package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The aiming turret, position controlled by its encoder and tuned without any
 * extra app by the Turret Tuner OpMode.
 * <p>
 * Motor: a goBILDA 5203 Series Yellow Jacket 312 rpm (5203-2402-0005, 19.2:1)
 * with its stock 537.7 counts-per-revolution encoder, geared down another 2:1 to
 * the turret. So the turret turns at most 312 / 2 = 156 rpm, 936 deg/s, and one
 * turret revolution is 537.7 * 2 = 1075.4 encoder counts, about 0.33 deg per
 * count. If the turret is not really 2:1, turn it one full turn by hand, read
 * the ticks and put that number in {@link #COUNTS_PER_TURRET_REV}; everything
 * else is in ticks or degrees and follows.
 * <p>
 * The PID is on degrees, so retuning the encoder or the gearing never changes
 * the gains. It drives a target speed in degrees per second through the motor's
 * built-in velocity PID ({@code RUN_USING_ENCODER}), never a raw power: the
 * speed is capped at {@link #MAX_TURRET_RPM} and ramped by {@link #ACCEL} so the
 * turret cannot slam into its own wiring. If the turret drives away from the
 * target, the motor is mounted backwards: set its direction to REVERSE in the
 * robot configuration, do not flip the gains.
 * <p>
      * Tuning: the Turret Tuner edits the public static fields below from
     * gamepad1 and its y button calls {@link #saveTuning} for you. Every new
     * Turret then loads the saved numbers, so Main Teleop uses them without any
     * code change. {@link #LIMIT} is a safety limit and is not saved: it always
     * starts at its default.
 * <p>
 * Jitter: inside {@link #TOLERANCE} the loop cuts out and the brake mode holds
 * the turret, the integral only runs near the target and is clamped so it cannot
 * wind up, and the derivative is low-pass filtered because 1075 counts per
 * revolution makes a raw derivative noisy.
 * <p>
 * This class does not decide where to shoot: {@link #aimAt} is handed the robot
 * pose and the goal point every loop. The goal and the starting pose live in
 * MainTeleop.
 */
public class Turret {

    /** Motor name in the robot configuration. */
    public static final String MOTOR_NAME = "turret";

    // ---- Hardware facts. Change these, not the PID, when the robot changes. ----

    /** 312 rpm at the motor's output shaft, no load, 12 V. */
    public static final double MOTOR_FREE_RPM = 312.0;
    /** Two motor turns per turret turn. */
    public static final double GEAR_RATIO = 2.0;
    /** 312 / 2 = 156 rpm at the turret. */
    public static final double TURRET_FREE_RPM = MOTOR_FREE_RPM / GEAR_RATIO;
    /** 156 rpm * 6 = 936 deg per second, no load. */
    public static final double TURRET_FREE_DEG_PER_SEC = TURRET_FREE_RPM * 6.0;

    /** goBILDA 5203-2402-0005: 537.7 counts per revolution of its output shaft. */
    public static final double COUNTS_PER_MOTOR_REV = 537.7;
    /** ... plus the 2:1 stage to the turret: 1075.4 counts per turret revolution. */
    public static final double COUNTS_PER_TURRET_REV = COUNTS_PER_MOTOR_REV * GEAR_RATIO;

    // ---- Defaults. The Tuner loads saved values over these at every start. ----

    public static final double DEFAULT_P = 0.02;
    public static final double DEFAULT_I = 0.0;
    public static final double DEFAULT_D = 0.002;
    public static final double DEFAULT_D_FILTER = 0.8;
    public static final double DEFAULT_MAX_TURRET_RPM = 60.0;
    public static final double DEFAULT_ACCEL = 600.0;
    public static final double DEFAULT_TOLERANCE = 1.0;
    public static final double DEFAULT_LIMIT = 175.0;

    // ---- Live values: the Turret Tuner changes these, and y saves them. ----

    /** Speed in degrees per second per degree of error. */
    public static double P = DEFAULT_P;
    /** Speed in degrees per second per degree-second of accumulated error; usually 0. */
    public static double I = DEFAULT_I;
    /** Speed in degrees per second per degree per second of change. */
    public static double D = DEFAULT_D;

    /** Fraction of the old derivative kept each loop; 0.8 = heavy smoothing. */
    public static double D_FILTER = DEFAULT_D_FILTER;
    /** Fastest the turret may turn, in rpm at the turret. */
    public static double MAX_TURRET_RPM = DEFAULT_MAX_TURRET_RPM;
    /** How fast the target speed may change, in degrees per second, per second. */
    public static double ACCEL = DEFAULT_ACCEL;
    /** Close enough to call it on target; inside this the PID cuts out. */
    public static double TOLERANCE = DEFAULT_TOLERANCE;
    /** The turret stops at +/- this many degrees so it cannot hit its own wiring. */
    public static double LIMIT = DEFAULT_LIMIT;

    /** The integral only runs inside this many degrees of the target. */
    private static final double I_BAND = 10.0;
    /** Cap on the integral, in degree-seconds, so it cannot wind up. */
    private static final double I_LIMIT = 100.0;

    // ---- Saved tuned values, so the Tuner and Main Teleop agree. ----

    private static final String PREFS_NAME = "TurretTuning";
    private static final String KEY_P = "P";
    private static final String KEY_I = "I";
    private static final String KEY_D = "D";
    private static final String KEY_D_FILTER = "D_FILTER";
    private static final String KEY_MAX_TURRET_RPM = "MAX_TURRET_RPM";
    private static final String KEY_ACCEL = "ACCEL";
    private static final String KEY_TOLERANCE = "TOLERANCE";

    private final DcMotorEx motor;
    private final SharedPreferences prefs;
    private final ElapsedTime timer = new ElapsedTime();

    private double integral = 0;
    private double lastError = 0;
    private double derivativeFiltered = 0;
    private double offsetDeg = 0;
    private double targetDeg = 0;
    private double commandedDegPerSec = 0;
    private double power = 0;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // A turret must hold its aim when the power stops, or it drifts off target.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        prefs = hardwareMap.appContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        loadTuning();

        resetEncoder();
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

        targetDeg = clamp(headingError + offsetDeg, -LIMIT, LIMIT);

        driveToTarget();
    }

    /**
     * Turns the turret to an absolute angle, for the tuner and for tests.
     *
     * @param degrees turret degrees relative to the zero, clamped to {@link #LIMIT}
     */
    public void setTargetDeg(double degrees) {
        targetDeg = clamp(degrees, -LIMIT, LIMIT);
        driveToTarget();
    }

    /**
     * The position loop: degrees of error in, a capped and ramped target speed
     * in degrees per second out, through the motor's velocity PID.
     */
    private void driveToTarget() {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0) {
            dt = 0.001;
        }
        if (dt > 0.05) {
            dt = 0.05;
        }

        double error = targetDeg - getAngleDeg();

        // Inside the deadband, stop correcting: the brake mode holds the turret and
        // hunting back and forth across the encoder's last count is the jitter.
        if (Math.abs(error) < TOLERANCE) {
            integral = 0;
            lastError = error;
            derivativeFiltered = 0;
            commandedDegPerSec = 0;
            power = 0;
            motor.setVelocity(0);
            return;
        }

        // Only integrate close to the target, and never past the cap, or a long
        // drive to one side winds up and overshoots back and forth.
        if (Math.abs(error) < I_BAND) {
            integral = clamp(integral + error * dt, -I_LIMIT, I_LIMIT);
        }

        double rawDerivative = (error - lastError) / dt;
        derivativeFiltered += (rawDerivative - derivativeFiltered) * (1.0 - D_FILTER);

        double wanted = (P * error) + (I * integral) + (D * derivativeFiltered);

        // Cap the speed, then ramp it: the turret never snaps to full speed.
        double maxDegPerSec = MAX_TURRET_RPM * 6.0;
        wanted = clamp(wanted, -maxDegPerSec, maxDegPerSec);

        double maxStep = ACCEL * dt;
        commandedDegPerSec = clamp(wanted,
                commandedDegPerSec - maxStep,
                commandedDegPerSec + maxStep);
        commandedDegPerSec = clamp(commandedDegPerSec, -maxDegPerSec, maxDegPerSec);

        power = commandedDegPerSec / TURRET_FREE_DEG_PER_SEC;
        motor.setVelocity(degreesToTicks(commandedDegPerSec));

        lastError = error;
    }

    /** Bumps the aim trim, in turret degrees; MainTeleop's dpad moves it by 2. */
    public void nudgeOffset(double degrees) {
        offsetDeg = clamp(offsetDeg + degrees, -LIMIT, LIMIT);
    }

    /** Makes wherever the turret points right now the new zero. */
    public void resetEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        integral = 0;
        lastError = 0;
        derivativeFiltered = 0;
        commandedDegPerSec = 0;
        timer.reset();
    }

    /** Turret angle the encoder reads now, in degrees, zeroed by {@link #resetEncoder}. */
    public double getAngleDeg() {
        return ticksToDegrees(motor.getCurrentPosition());
    }

    /** Turret angle the turret is driving to, in degrees. */
    public double getTargetDeg() {
        return targetDeg;
    }

    /** Target minus measured, in degrees: positive means drive up. */
    public double getErrorDeg() {
        return targetDeg - getAngleDeg();
    }

    /**
     * Motor speed right now, in rpm at the turret (negative when it turns the
     * other way).
     */
    public double getRpm() {
        return motor.getVelocity() * 60.0 / COUNTS_PER_TURRET_REV;
    }

    /** Last commanded speed as a fraction of full speed, -1 to 1. */
    public double getPower() {
        return power;
    }

    /** The manual aim trim added by the dpad, in degrees. */
    public double getOffsetDeg() {
        return offsetDeg;
    }

    /** True when the turret is inside {@link #TOLERANCE} of its target. */
    public boolean atTarget() {
        return Math.abs(getErrorDeg()) < TOLERANCE;
    }

    public void stop() {
        power = 0;
        commandedDegPerSec = 0;
        motor.setPower(0);
    }

    // ---- Saving across matches, so the Tuner's numbers reach Main Teleop. ----

    /** Copies the saved tunables over the defaults; anything unsaved stays. */
    private void loadTuning() {
        P = prefs.getFloat(KEY_P, (float) DEFAULT_P);
        I = prefs.getFloat(KEY_I, (float) DEFAULT_I);
        D = prefs.getFloat(KEY_D, (float) DEFAULT_D);
        D_FILTER = prefs.getFloat(KEY_D_FILTER, (float) DEFAULT_D_FILTER);
        MAX_TURRET_RPM = prefs.getFloat(KEY_MAX_TURRET_RPM, (float) DEFAULT_MAX_TURRET_RPM);
        ACCEL = prefs.getFloat(KEY_ACCEL, (float) DEFAULT_ACCEL);
        TOLERANCE = prefs.getFloat(KEY_TOLERANCE, (float) DEFAULT_TOLERANCE);
    }

    /**
     * Saves the tunables on the robot controller for every match after this one;
     * the Tuner's y button calls it once the numbers are right.
     */
    public void saveTuning() {
        prefs.edit()
                .putFloat(KEY_P, (float) P)
                .putFloat(KEY_I, (float) I)
                .putFloat(KEY_D, (float) D)
                .putFloat(KEY_D_FILTER, (float) D_FILTER)
                .putFloat(KEY_MAX_TURRET_RPM, (float) MAX_TURRET_RPM)
                .putFloat(KEY_ACCEL, (float) ACCEL)
                .putFloat(KEY_TOLERANCE, (float) TOLERANCE)
                .apply();
    }

    public static double ticksToDegrees(double ticks) {
        return ticks * 360.0 / COUNTS_PER_TURRET_REV;
    }

    public static double degreesToTicks(double degrees) {
        return degrees * COUNTS_PER_TURRET_REV / 360.0;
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
