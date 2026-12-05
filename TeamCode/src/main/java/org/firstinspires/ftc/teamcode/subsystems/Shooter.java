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
 * The speed comes from a table measured on the robot: the distance to the
 * goal in inches goes in, the flywheel speed in the tuner's units comes out
 * ({@link #flywheelSpeed}). The measured points are joined with straight
 * lines, so every distance the robot was tested at gets exactly the speed it
 * was tested with, and nothing ever leaves {@code 1300}..{@code 1750}.
 * {@link #setSpeed} is still what spins the flywheel, so nothing spins by
 * itself.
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

    // ---- Offset and limits. ----

    /**
     * Trim added to every flywheel speed, in the tuner's units. Positive spins
     * it a little faster everywhere; the result is still clamped between
     * {@link #MIN_SPEED} and {@link #MAX_SPEED}.
     */
    public static double flywheelOffset = 0.0;

    /** Slowest speed it may ask for: never under this. */
    public static final double MIN_SPEED = 1300.0;

    /** Fastest speed it may ask for: never over this, so a bad distance cannot over-spin it. */
    public static final double MAX_SPEED = 1750.0;

    // ---- Distance to speed, from the measured shots. ----

    /** Distances the flywheel was measured at, in inches, nearest first. */
    public static final double[] TABLE_DISTANCES = {15, 20, 25, 30, 35, 40, 45};

    /** Speeds measured at those distances, in the tuner's units. */
    public static final double[] TABLE_SPEEDS = {1300, 1350, 1400, 1450, 1550, 1650, 1750};

    /**
     * Flywheel speed for a distance to the goal, in the tuner's units.
     * <p>
     * Straight lines through the measured points: 15 in is 1300, 20 in is 1350,
     * 25 in is 1400, 30 in is 1450, 35 in is 1550, 40 in is 1650 and 45 in
     * is 1750. Closer than 15 in holds 1300 and farther than 45 in holds
     * 1750, so it never goes under 1300 or over 1750.
     *
     * @param x distance from the robot to the goal, in inches
     */
    public static double flywheelSpeed(double x) {
        double base;
        if (x <= TABLE_DISTANCES[0]) {
            base = TABLE_SPEEDS[0];
        } else if (x >= TABLE_DISTANCES[TABLE_DISTANCES.length - 1]) {
            base = TABLE_SPEEDS[TABLE_SPEEDS.length - 1];
        } else {
            int i = 0;
            while (x > TABLE_DISTANCES[i + 1]) {
                i++;
            }
            double t = (x - TABLE_DISTANCES[i])
                    / (TABLE_DISTANCES[i + 1] - TABLE_DISTANCES[i]);
            base = TABLE_SPEEDS[i] + t * (TABLE_SPEEDS[i + 1] - TABLE_SPEEDS[i]);
        }

        return clamp(base + flywheelOffset, MIN_SPEED, MAX_SPEED);
    }

    // ---- The old regressions, kept next to the measured table. ----

    /** Quadratic term of the Desmos fit. */
    public static final double QUADRATIC_A = 0.315496;

    /** Linear term of the Desmos fit. */
    public static final double QUADRATIC_B = -4.01349;

    /** Constant term of the Desmos fit. */
    public static final double QUADRATIC_C = 1298.0456;

    /**
     * The Desmos quadratic fit, y = A x^2 + B x + C, with the same offset and
     * clamp as {@link #flywheelSpeed}. Not what Main Teleop drives; kept for
     * comparison with the measured table.
     *
     * @param x distance from the robot to the goal, in inches
     */
    public static double quadraticSpeed(double x) {
        double base = QUADRATIC_A * x * x + QUADRATIC_B * x + QUADRATIC_C;
        double rpm = base + flywheelOffset;

        return clamp(rpm, MIN_SPEED, MAX_SPEED);
    }

    /**
     * The old name for {@link #flywheelSpeed}, kept so older callers still
     * compile; new code should call {@link #flywheelSpeed}.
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
