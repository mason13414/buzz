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
 * There is no distance-to-speed table here yet: that is being measured, and
 * {@link #setSpeed} is what the tuner and the teleop will both call once it
 * exists.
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
