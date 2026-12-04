package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Tunes the flywheel's own velocity PIDF loop. Nothing but P, I, D and F is
 * adjustable, and one button jumps between the two speeds that matter so the
 * same gains can be checked hot and cold.
 * <p>
 * This drives the motor written as "flywheel1" in the robot configuration, the
 * same name {@code flywheelTest} uses. It needs no subsystem and no dashboard:
 * everything is on the Driver Station screen.
 * <p>
 * The gains go to the motor's built-in velocity PID, not a loop of ours, so
 * whatever works here works in teleop when the flywheel is set up the same way
 * ({@code RUN_USING_ENCODER}, a target velocity in ticks per second and
 * {@code setVelocityPIDFCoefficients}).
 * <p>
 * Everything starts at 0: P, I, D, F and the target speed. The flywheel is
 * still until {@code a} or {@code b} is pressed, and even then it does not
 * move until F or P is added, because a velocity PID with all-zero gains
 * outputs nothing. Build it up from there.
 * <p>
 * F is the feedforward. The hub's output is 32767 = full power, so
 * {@code F = 32767 / (the fastest ticks per second you ask for)}: about 1.2 at
 * 3000 rpm at the shaft and 3.7 at 1000 rpm. REV's rule is then P = 0.1 * F,
 * I = 0.1 * P and D = 0. The screen hints at that F, but nothing is applied:
 * only the bumpers and {@code y} change a gain.
 * <p>
 * Controls, all on gamepad1:
 * <ul>
 *   <li>dpad up/down: choose which of P, I, D, F to edit</li>
 *   <li>bumpers: move it down/up by one step; hold right trigger for ten</li>
 *   <li>y: put the chosen gain back to 0</li>
 *   <li>a: aim at {@link #LOW_RPM}; b: aim at {@link #HIGH_RPM}</li>
 *   <li>x: cut the target and let the flywheel coast down</li>
 * </ul>
 * Gains apply the moment they change, so the flywheel keeps spinning while
 * you edit. If it never reaches the target, F is too low; if it overshoots and
 * rings, add P, then D. Do not add I for a flywheel: it winds up when the
 * motor cannot reach the target.
 * <p>
 * Free speed is not known to this OpMode, so if the target is above what the
 * motor can do it will sit at full power and fall short: that is the motor,
 * not the gains.
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends LinearOpMode {

    /** Config name in the Driver Station, the same as {@code flywheelTest}. */
    private static final String MOTOR_NAME = "flywheel1";

    /** The two speeds to jump between, in rpm at the flywheel. */
    private static final double LOW_RPM = 1000.0;
    private static final double HIGH_RPM = 3000.0;

    /** A fresh start aims at nothing: the flywheel waits at 0 rpm. */
    private static final double START_RPM = 0.0;

    /** The gains, in the order the screen shows them. */
    private static final String[] NAMES = {"P", "I", "D", "F"};

    /** How far one bumper bump moves each gain. */
    private static final double[] STEPS = {0.1, 0.01, 0.01, 0.1};

    /** Right trigger makes one bump this many steps. */
    private static final double COARSE_MULTIPLIER = 10.0;

    /** Used when the motor type in the configuration says nothing useful. */
    private static final double FALLBACK_TICKS_PER_REV = 537.7;

    private DcMotorEx motor;
    private double ticksPerRev;

    /** P, I, D, F, all 0 until they are edited, copied to the motor on change. */
    private final double[] gains = new double[NAMES.length];

    private int selected = 0;
    private double targetRpm = START_RPM;
    /** Set when something changed, so the motor is only written when needed. */
    private boolean pushGains = false;
    private boolean pushTarget = false;

    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevBumperLeft = false;
    private boolean prevBumperRight = false;
    private boolean prevB = false;
    private boolean prevA = false;
    private boolean prevX = false;
    private boolean prevY = false;

    @Override
    public void runOpMode() {
        motor = (DcMotorEx) hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        // A flywheel should coast: braking would stop it between shots.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ticksPerRev = motor.getMotorType().getTicksPerRev();
        if (ticksPerRev <= 0) {
            ticksPerRev = FALLBACK_TICKS_PER_REV;
        }

        // Everything starts at zero, gains and target alike, so nothing spins
        // and nothing is assumed: every value on the screen is one you set.
        applyGains();
        motor.setVelocity(0);

        telemetry.addLine("Flywheel Tuner: velocity PIDF on " + MOTOR_NAME);
        telemetry.addLine("encoder: " + ticksPerRev + " counts per rev");
        telemetry.addLine("everything starts at 0: gains and target rpm");
        telemetry.addLine();
        telemetry.addLine("dpad up/down  choose P, I, D or F");
        telemetry.addLine("bumpers L/R   change it  (hold right trigger = x10)");
        telemetry.addLine("y             reset it to 0");
        telemetry.addLine("a             1000 rpm");
        telemetry.addLine("b             3000 rpm");
        telemetry.addLine("x             stop, coast down");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !prevUp) {
                selected = (selected + NAMES.length - 1) % NAMES.length;
            }
            if (gamepad1.dpad_down && !prevDown) {
                selected = (selected + 1) % NAMES.length;
            }
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            double step = STEPS[selected];
            if (gamepad1.right_trigger > 0.5) {
                step *= COARSE_MULTIPLIER;
            }
            if (gamepad1.left_bumper && !prevBumperLeft) {
                gains[selected] = Math.max(0, gains[selected] - step);
                pushGains = true;
            }
            if (gamepad1.right_bumper && !prevBumperRight) {
                gains[selected] += step;
                pushGains = true;
            }
            prevBumperLeft = gamepad1.left_bumper;
            prevBumperRight = gamepad1.right_bumper;

            if (gamepad1.y && !prevY) {
                gains[selected] = 0;
                pushGains = true;
            }
            prevY = gamepad1.y;

            if (gamepad1.a && !prevA) {
                targetRpm = LOW_RPM;
                pushTarget = true;
            }
            prevA = gamepad1.a;

            if (gamepad1.b && !prevB) {
                targetRpm = HIGH_RPM;
                pushTarget = true;
            }
            prevB = gamepad1.b;

            if (gamepad1.x && !prevX) {
                targetRpm = 0;
                pushTarget = true;
            }
            prevX = gamepad1.x;

            if (pushGains) {
                applyGains();
                pushGains = false;
                // The target survives a gain change, but setting it again is
                // free and makes the new coefficients take effect now.
                pushTarget = true;
            }
            if (pushTarget) {
                motor.setVelocity(rpmToTicks(targetRpm));
                pushTarget = false;
            }

            double actualRpm = motor.getVelocity() * 60.0 / ticksPerRev;
            double speedLimitRpm = motor.getMotorType().getAchieveableMaxTicksPerSecond()
                    * 60.0 / ticksPerRev;

            telemetry.addData("editing", "%s = %.3f   (step %.3f)",
                    NAMES[selected], gains[selected], STEPS[selected]);
            telemetry.addData("target/actual", "%.0f / %.0f rpm",
                    targetRpm, actualRpm);
            telemetry.addData("error", "%.0f rpm%s", targetRpm - actualRpm,
                    targetRpm == 0 ? "  (coasting down)" : "");
            telemetry.addData("power", "%.2f of full", motor.getPower());
            telemetry.addData("motor type", "%.0f counts/rev, %.0f rpm max",
                    ticksPerRev, speedLimitRpm);
            telemetry.addLine();
            for (int i = 0; i < NAMES.length; i++) {
                telemetry.addData(marker(i) + NAMES[i], "%.3f", gains[i]);
            }
            telemetry.addLine();
            if (targetRpm > 0) {
                // Only a hint, nothing is applied: this is the F for this speed.
                double suggestedF = 32767.0 / Math.max(1.0, rpmToTicks(targetRpm));
                telemetry.addData("hint", "F about %.2f here (P = 0.1F)", suggestedF);
            } else {
                telemetry.addData("hint", "press a or b to spin the flywheel");
            }
            telemetry.addData("a/b/x", "1000 rpm / 3000 rpm / stop");
            telemetry.update();
        }

        motor.setPower(0);
    }

    /** Sends the four gains to the motor's own velocity loop. */
    private void applyGains() {
        motor.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
    }

    /** Marks the row being edited so it is easy to follow on the screen. */
    private String marker(int index) {
        return index == selected ? "> " : "";
    }

    private double rpmToTicks(double rpm) {
        return rpm / 60.0 * ticksPerRev;
    }
}
