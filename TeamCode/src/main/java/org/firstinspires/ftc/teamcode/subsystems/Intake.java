package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The intake: one motor, no sensors.
 * <p>
 * Last season's intake also had a CR servo and a beam-break sensor; both are gone, so
 * there is nothing here to read and nothing to wait for. The motor just runs at a fixed
 * power when it is on.
 * <p>
 * The three things that can be wrong on the field are covered explicitly:
 * <ul>
 *   <li>Direction: {@link #DIRECTION} flips the motor without touching the wiring.</li>
 *   <li>Power: {@link #INTAKE_POWER} and {@link #SPIT_POWER}.</li>
 *   <li>Brake vs coast: {@link #ZERO_POWER_BEHAVIOR}.</li>
 * </ul>
 */
public class Intake {

    /** Config name in the Driver Station. */
    private static final String MOTOR_NAME = "intake";

    /** TODO: confirm on the robot. If the intake spits instead of pulling in, flip this. */
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    /**
     * BRAKE stops the rollers from free-spinning when the intake is switched off.
     * Change to FLOAT if the game elements need to pass through after a stop.
     */
    private static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    /** Power used while pulling game elements in. Tune on the robot. */
    private static final double INTAKE_POWER = 1.0;

    /** Power used by {@link #spit()} to run the rollers backwards. */
    private static final double SPIT_POWER = -1.0;

    private final DcMotor motor;

    /** Last power we asked for, so repeated per-loop calls do not hammer the controller. */
    private double commandedPower;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(ZERO_POWER_BEHAVIOR);
        motor.setPower(0);
    }

    /** Pulls game elements in. */
    public void run() {
        setPower(INTAKE_POWER);
    }

    /** Runs the rollers backwards to clear a jam. */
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
