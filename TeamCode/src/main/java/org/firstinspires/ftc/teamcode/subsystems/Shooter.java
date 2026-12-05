package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * The shooter: one flywheel motor and its final gains.
 * <p>
 * This is {@code tuners/flywheelTuner}'s logic, with the numbers it found
 * kept instead of dragged: the same motor name, the same way round, the same
 * {@code setPIDFCoefficients} call, and {@code setVelocity} given the same
 * number the tuner showed. Nothing here converts units and nothing here is a
 * loop of ours, so a speed read off the tuner means exactly the same thing
 * here.
 * <p>
 * A flywheel is never run on a hand-mixed power. Nothing spins by itself
 * either: {@link #setSpeed} is what spins it, and the OpModes decide when.
 * <p>
 * The speed comes from a quartic regression measured on the robot: the
 * distance to the goal in inches goes in, the flywheel speed in the tuner's
 * units comes out ({@link #flywheelSpeed}). {@link #setSpeed} is still what
 * spins the flywheel, so nothing spins by itself.
 */
public class Shooter {

    /** Config name in the Driver Station. */
    public static final String MOTOR_NAME = "flywheel1";

    /** The same way round the tuner ran it, so the flywheel turns the same way. */
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---- The final gains, from the flywheel tuner. ----

    /** Prop gain, in the tuner's units. */
    public static final double P = 25.0;
    /** Integral gain: a flywheel does not need it, and it winds up. */
    public static final double I = 0.0;
    /** Derivative gain: a flywheel does not need it either. */
    public static final double D = 0.0;
    /** Feedforward gain, the one that actually holds the speed. */
    public static final double F = 12.0;

    // ---- Distance to speed, from the measured shots. ----

    /**
     * Trim added to every flywheel speed, in the tuner's units. Positive spins
     * it a little faster everywhere; the result is still clamped between
     * {@link #MIN_SPEED} and {@link #MAX_SPEED}.
     */
    public static double flywheelOffset = 0.0;

    /** Slowest speed the regression may ask for. */
    public static final double MIN_SPEED = 0.0;

    /** Fastest speed the regression may ask for, so a bad distance cannot over-spin it. */
    public static final double MAX_SPEED = 2500.0;

    /**
     * Flywheel speed for a distance to the goal, in the tuner's units.
     *
     * @param x distance from the robot to the goal, in inches
     */
    public static double flywheelSpeed(double x) {
        double base =
                -0.00000300481 * Math.pow(x, 4)
                        + 0.0011651 * Math.pow(x, 3)
                        - 0.176416 * Math.pow(x, 2)
                        + 18.89828 * x
                        + 777.77778;

        double rpm = base + flywheelOffset;

        return clamp(rpm, MIN_SPEED, MAX_SPEED);
    }

    // ---- The Desmos quadratic fit, kept next to the quartic. ----

    /** Quadratic term of the Desmos fit. */
    public static final double QUADRATIC_A = 0.315496;

    /** Linear term of the Desmos fit. */
    public static final double QUADRATIC_B = -4.01349;

    /** Constant term of the Desmos fit. */
    public static final double QUADRATIC_C = 1298.0456;

    /**
     * The Desmos quadratic fit, y = A x^2 + B x + C, with the same offset and
     * clamp as {@link #flywheelSpeed}.
     *
     * @param x distance from the robot to the goal, in inches
     */
    public static double quadraticSpeed(double x) {
        double base = QUADRATIC_A * x * x + QUADRATIC_B * x + QUADRATIC_C;
        double rpm = base + flywheelOffset;

        return clamp(rpm, MIN_SPEED, MAX_SPEED);
    }

    /**
     * The old name for {@link #flywheelSpeed}, kept so a caller written before
     * the quartic still compiles; new code should call {@link #flywheelSpeed}.
     */
    public static double speedForDistance(double inches) {
        return flywheelSpeed(inches);
    }

    /** Keeps a number between {@code min} and {@code max}. */
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private final DcMotorEx motor;

    /** 0 until {@link #setSpeed} is called: nothing spins on its own. */
    private double targetSpeed = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyGains();
        motor.setVelocity(0);
    }

    /** Spins at a speed in the tuner's units; 0 lets it coast down. */
    public void setSpeed(double speed) {
        double wanted = Math.max(0, speed);
        if (wanted == targetSpeed) {
            return; // Repeated per-loop calls with the same speed write nothing.
        }
        targetSpeed = wanted;
        applyGains();
        motor.setVelocity(targetSpeed);
    }

    /** Lets the flywheel coast down. */
    public void stop() {
        setSpeed(0);
    }

    /** Flywheel speed right now, in the tuner's units (negative while coasting back). */
    public double getSpeed() {
        return motor.getVelocity();
    }

    /** The speed the flywheel has been told to hold, in the tuner's units. */
    public double getTargetSpeed() {
        return targetSpeed;
    }

    /** True when the flywheel is within {@code tolerance} of its target. */
    public boolean atSpeed(double tolerance) {
        return Math.abs(getSpeed() - targetSpeed) < tolerance;
    }

    /** The tuner's own call, so P and F mean what they meant there. */
    private void applyGains() {
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F));
    }
}
