package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * The shooter: one flywheel motor, its final gains, and the speed a distance
 * from the hive needs.
 * <p>
 * The gains are the ones found with {@code tuners/flywheelTuner}: P = {@link
 * #P} and F = {@link #F}, with I and D at 0. A flywheel needs no I and no D.
 * They are applied with the same call the tuner made, so P and F mean exactly
 * what they meant there.
 * <p>
 * The speeds are in the tuner's own units too: the number it shows and hands
 * to {@code setVelocity}, not rpm at the wheel. Keep it that way, or a number
 * read off the tuner would not mean the same thing here.
 * <p>
 * A flywheel is never run on a hand-mixed power: {@link #setSpeed} sets a
 * velocity and the motor's loop holds it. Nothing spins by itself, the OpModes
 * decide.
 * <p>
 * The distance-to-speed logic lives here, in {@link #speedForDistance}: a
 * table of distances from the hive in inches, each with the speed that
 * distance needs, read as a straight line between the points and held flat
 * past either end. The table below is a guess, marked TODO; the
 * speed-from-distance tuner is what fills it in.
 */
public class Shooter {

    /** Config name in the Driver Station. */
    public static final String MOTOR_NAME = "flywheel1";

    /** The same way round the tuner ran it, so the flywheel turns the same way. */
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---- The final gains, from the flywheel tuner. ----

    /** Prop gain, in the tuner's units. */
    public static final double P = 15.0;
    /** Integral gain: a flywheel does not need it, and it winds up. */
    public static final double I = 0.0;
    /** Derivative gain: a flywheel does not need it either. */
    public static final double D = 0.0;
    /** Feedforward gain, the one that actually holds the speed. */
    public static final double F = 11.0;

    // ---- The speeds, in the tuner's units. ----

    /** Slowest speed the table uses. */
    public static final double MIN_SPEED = 1000.0;
    /** Fastest speed the table uses. */
    public static final double MAX_SPEED = 1750.0;
    /** How far one press of the tuner's dpad moves the speed. */
    public static final double SPEED_STEP = 50.0;

    // ---- The table: distance from the hive in inches, and the speed there. ----

    /**
     * Distances from the hive, in inches, smallest first.
     * TODO: replace with the distances measured with the speed tuner.
     */
    private static final double[] DISTANCE_IN = {24.0, 120.0};

    /** The speed each distance in {@link #DISTANCE_IN} needs. */
    private static final double[] SPEED = {MIN_SPEED, MAX_SPEED};

    private final DcMotorEx motor;

    /** 0 until {@link #setSpeed} is called: nothing spins on its own. */
    private double targetSpeed = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        // A flywheel coasts: braking would stop it between shots.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F));
        motor.setVelocity(0);
    }

    /** Spins at a speed in the tuner's units; 0 lets it coast, above MAX is capped. */
    public void setSpeed(double speed) {
        double wanted = clamp(speed, 0, MAX_SPEED);
        if (wanted == targetSpeed) {
            return; // Repeated per-loop calls with the same speed write nothing.
        }
        targetSpeed = wanted;
        motor.setVelocity(targetSpeed);
    }

    /** Spins at the speed the table gives for a distance from the hive. */
    public void spinUpForDistance(double inches) {
        setSpeed(speedForDistance(inches));
    }

    /** Lets the flywheel coast down. */
    public void stop() {
        setSpeed(0);
    }

    /**
     * The speed the table gives for a distance from the hive. Straight between
     * the measured points, and the nearest point past either end.
     */
    public static double speedForDistance(double inches) {
        if (inches <= DISTANCE_IN[0]) {
            return SPEED[0];
        }
        for (int i = 1; i < DISTANCE_IN.length; i++) {
            if (inches <= DISTANCE_IN[i]) {
                double span = DISTANCE_IN[i] - DISTANCE_IN[i - 1];
                double t = span <= 0 ? 1.0 : (inches - DISTANCE_IN[i - 1]) / span;
                return SPEED[i - 1] + t * (SPEED[i] - SPEED[i - 1]);
            }
        }
        return SPEED[SPEED.length - 1];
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

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
