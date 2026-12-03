package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The transfer: the motor that pushes a game element from the intake into the flywheel.
 * <p>
 * This is a motor this year, not a servo, so there is no position to set and nothing to
 * hold — it either spins at a fixed power or it does not. The motor does have an encoder,
 * but nothing reads it: feeding is timed by the command that calls it, not measured.
 * <p>
 * Config name in the Driver Station is "transfer", the same name last season's code used.
 * <p>
 * The three things that can be wrong on the field are covered explicitly:
 * <ul>
 *   <li>Direction: {@link #DIRECTION} flips the motor without touching the wiring.</li>
 *   <li>Power: {@link #FEED_POWER} and {@link #SPIT_POWER}.</li>
 *   <li>Brake vs coast: {@link #ZERO_POWER_BEHAVIOR}.</li>
 * </ul>
 */
public class Feed {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "transfer";

    /** TODO: confirm on the robot. Flip to REVERSE if the transfer pulls the wrong way. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    /**
     * BRAKE keeps the element from rolling back into the intake when the feed stops.
     * Change to FLOAT if the element needs to settle on its own.
     */
    private static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    /** Power used while pushing an element toward the flywheel. Tune on the robot. */
    private static final double FEED_POWER = 1.0;

    /** Power used by {@link #spit()} to run backwards and clear a jam. */
    private static final double SPIT_POWER = -1.0;

    private final DcMotor motor;

    /** Last power we asked for, so repeated per-loop calls do not hammer the controller. */
    private double commandedPower;

    public Feed(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(ZERO_POWER_BEHAVIOR);
        motor.setPower(0);
    }

    /** Pushes a game element toward the flywheel. */
    public void run() {
        setPower(FEED_POWER);
    }

    /** Runs backwards to clear a jam. */
    public void spit() {
        setPower(SPIT_POWER);
    }

    /** Any power from -1 to 1, for a slower feed when a caller wants one. */
    public void setPower(double power) {
        commandedPower = power;
        if (motor.getPower() != power) {
            motor.setPower(power);
        }
    }

    public void stop() {
        setPower(0);
    }

    /** True when the motor has been asked to spin. Handy for telemetry. */
    public boolean isRunning() {
        return commandedPower != 0;
    }

    public double getPower() {
        return commandedPower;
    }
}
