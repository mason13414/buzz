package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The toggle servo: one servo that flips between two positions.
 * <p>
 * Each call to {@link #toggle()} moves it to the other end of its travel, so one
 * button press is one half-turn of the mechanism. The two positions are
 * {@link #POSITION_A} and {@link #POSITION_B}, both in the Servo's 0 to 1 range.
 * <p>
 * It starts at {@link #POSITION_B} (0.3), so the first press of the button takes
 * it to 0 and the next brings it back to 0.3.
 * <p>
 * The servo holds its position when nothing is asked of it, so this class has
 * nothing to stop and {@link Robot#stopAll()} leaves it alone.
 */
public class ToggleServo {

    /** Config name in the Driver Station. */
    private static final String SERVO_NAME = "toggleServo";

    /** TODO: confirm on the robot. If the mechanism is reversed, flip the direction. */
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

    /** The two positions the servo toggles between: 0 and 0.3. */
    private static final double POSITION_A = 0.0;
    private static final double POSITION_B = 0.3;

    private final Servo servo;

    /** True when the servo is at {@link #POSITION_B}: it starts there. */
    private boolean atPositionB = true;

    public ToggleServo(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
        servo.setPosition(POSITION_B);
    }

    /** Moves the servo to the other position: 0 to 0.3, or 0.3 to 0. */
    public void toggle() {
        atPositionB = !atPositionB;
        servo.setPosition(getTargetPosition());
    }

    /** Sets a specific position from 0 to 1, for a caller that wants one. */
    public void setPosition(double position) {
        atPositionB = position > (POSITION_A + POSITION_B) / 2.0;
        servo.setPosition(position);
    }

    /** Sends the servo back to where it starts, {@link #POSITION_B}. */
    public void reset() {
        atPositionB = true;
        servo.setPosition(POSITION_B);
    }

    /** The position the servo has been told to go to: 0 or 0.3. */
    public double getTargetPosition() {
        return atPositionB ? POSITION_B : POSITION_A;
    }

    /** The position the servo reports right now, which lags the target while it moves. */
    public double getPosition() {
        return servo.getPosition();
    }

    /** True when the servo is toggled to {@link #POSITION_B}. Handy for telemetry. */
    public boolean isAtPositionB() {
        return atPositionB;
    }
}
