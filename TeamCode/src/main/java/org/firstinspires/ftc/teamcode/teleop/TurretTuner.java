package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Tunes the turret PID by gamepad1 only, with no field, no follower and no
 * extra app: just an angle, the encoder and the Driver Station screen.
 * <p>
 * dpad up/down choose which value to edit, shown at the top with its name and
 * the step one bump moves it. left/right bumper move the value down/up, ten
 * times further while the right trigger is held. b puts the chosen value back
 * to its default.
 * <p>
 * The point is to kill the jitter. Raise P until the turret reaches the target
 * quickly, add D only if it overshoots and rings, then widen TOLERANCE and
 * D_FILTER until the buzzing stops. If it buzzes at rest, the deadband or the
 * filter is the fix, not more D.
 * <p>
 * dpad left/right move the target 5 deg, or hold the left stick sideways to
 * swing it smoothly, which is how you watch slow moves for jitter. x re-zeros
 * the encoder and the target.
 * <p>
 * When the numbers are right, press y: the values are saved on the robot
 * controller and every new Turret, including Main Teleop's, loads them again.
 * Nothing else to copy. LIMIT is a safety limit and is not saved.
 * <p>
 * Free speed is 156 rpm at the turret (312 rpm motor through 2:1), so a 90 deg
 * step takes about 0.09 s at full speed, and less under the 60 rpm cap.
 */
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends LinearOpMode {

    /** One dpad press on the target. */
    private static final double STEP_DEG = 5.0;
    /** Full stick swings the target this fast, in degrees per second. */
    private static final double JOG_DEG_PER_SEC = 90.0;
    /** Right trigger makes each gain bump this many steps. */
    private static final double COARSE_MULTIPLIER = 10.0;
    /** How long the "saved" note stays on the screen. */
    private static final double SAVED_SECONDS = 2.0;

    private Turret turret;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetDeg = 0;
    private int selected = 0;
    private double savedForSeconds = 0;

    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevLeft = false;
    private boolean prevRight = false;
    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevB = false;
    private boolean prevBumperLeft = false;
    private boolean prevBumperRight = false;

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap);

        telemetry.addLine("Turret Tuner: no Dashboard, everything is on this screen");
        telemetry.addLine("motor 312 rpm, 2:1 -> 156 rpm, 1075.4 counts per turret rev");
        telemetry.addLine();
        telemetry.addLine("dpad up/down  choose a value");
        telemetry.addLine("bumpers L/R   change it  (hold right trigger = x10)");
        telemetry.addLine("b            reset it to default");
        telemetry.addLine("dpad left/right  target -/+ 5 deg");
        telemetry.addLine("left stick x  swing the target slowly");
        telemetry.addLine("x             re-zero encoder and target");
        telemetry.addLine("y             save the tuned values");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double dt = timer.seconds();
            timer.reset();
            if (dt <= 0) {
                dt = 0.001;
            }
            if (dt > 0.05) {
                dt = 0.05;
            }

            int count = Turret.GAIN_NAMES.length;

            if (gamepad1.dpad_up && !prevUp) {
                selected = (selected + count - 1) % count;
            }
            if (gamepad1.dpad_down && !prevDown) {
                selected = (selected + 1) % count;
            }
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            double step = Turret.getGainStep(selected);
            if (gamepad1.right_trigger > 0.5) {
                step *= COARSE_MULTIPLIER;
            }
            if (gamepad1.left_bumper && !prevBumperLeft) {
                Turret.setGain(selected, Turret.getGain(selected) - step);
            }
            if (gamepad1.right_bumper && !prevBumperRight) {
                Turret.setGain(selected, Turret.getGain(selected) + step);
            }
            prevBumperLeft = gamepad1.left_bumper;
            prevBumperRight = gamepad1.right_bumper;

            if (gamepad1.b && !prevB) {
                Turret.setGain(selected, Turret.getGainDefault(selected));
            }
            prevB = gamepad1.b;

            if (gamepad1.dpad_right && !prevRight) {
                targetDeg += STEP_DEG;
            }
            if (gamepad1.dpad_left && !prevLeft) {
                targetDeg -= STEP_DEG;
            }
            prevRight = gamepad1.dpad_right;
            prevLeft = gamepad1.dpad_left;

            targetDeg += -gamepad1.left_stick_x * JOG_DEG_PER_SEC * dt;
            targetDeg = Math.max(-Turret.LIMIT, Math.min(Turret.LIMIT, targetDeg));

            if (gamepad1.x && !prevX) {
                turret.resetEncoder();
                targetDeg = 0;
            }
            prevX = gamepad1.x;

            if (gamepad1.y && !prevY) {
                turret.saveTuning();
                savedForSeconds = SAVED_SECONDS;
            }
            prevY = gamepad1.y;
            savedForSeconds -= dt;

            turret.setTargetDeg(targetDeg);

            telemetry.addData("editing", "%s = %.4f   (step %.4f)",
                    Turret.GAIN_NAMES[selected], Turret.getGain(selected),
                    Turret.getGainStep(selected));
            telemetry.addData("saved", savedForSeconds > 0 ? "yes, on the robot controller" : "no");
            telemetry.addData("target", "%.1f deg", targetDeg);
            telemetry.addData("actual/error", "%.1f / %.1f deg",
                    turret.getAngleDeg(), turret.getErrorDeg());
            telemetry.addData("rpm/power", "%.1f rpm / %.2f of full",
                    turret.getRpm(), turret.getPower());
            telemetry.addData("on target", "%s  (deadband %.1f deg)",
                    turret.atTarget() ? "yes" : "no", Turret.TOLERANCE);
            telemetry.addLine();

            for (int i = 0; i < count; i += 2) {
                telemetry.addData(marker(i) + Turret.GAIN_NAMES[i],
                        "%.4f   %s%.4f",
                        Turret.getGain(i),
                        marker(i + 1) + Turret.GAIN_NAMES[i + 1],
                        Turret.getGain(i + 1));
            }
            telemetry.addData("limits", "max %.0f rpm  %.0f deg/s^2  +/-%.0f deg",
                    Turret.MAX_TURRET_RPM, Turret.ACCEL, Turret.LIMIT);
            telemetry.update();
        }

        turret.stop();
    }

    /** Marks the row being edited so it is easy to follow on the screen. */
    private String marker(int index) {
        return index == selected ? "> " : "";
    }
}
