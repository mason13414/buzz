package org.firstinspires.ftc.teamcode.teleop;

import android.content.Context;
import android.content.SharedPreferences;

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
 * This class only touches the public static gain fields of Turret, so it keeps
 * working whatever else Turret gets: the table below mirrors Turret's defaults
 * for the b button, and the save uses Turret's own saved names.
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

    /** The values in the order the screen shows them. */
    private static final String[] NAMES = {
            "P", "I", "D", "D_FILTER", "MAX_TURRET_RPM", "ACCEL", "TOLERANCE", "LIMIT"
    };

    /** Turret's defaults, only for the b button. Keep them in sync with Turret. */
    private static final double[] DEFAULTS = {
            0.02, 0.0, 0.002, 0.8, 60.0, 600.0, 1.0, 175.0
    };

    /** How far one bump moves each value. */
    private static final double[] STEPS = {
            0.001, 0.0001, 0.0002, 0.02, 5.0, 50.0, 0.2, 5.0
    };

    /** 312 rpm motor through 2:1: the turret's top speed is never above this. */
    private static final double MAX_TURRET_RPM_CAP = 156.0;

    /** Turret's saved tuning: the same file, so Main Teleop loads it too. */
    private static final String PREFS_NAME = "TurretTuning";

    private Turret turret;
    private SharedPreferences prefs;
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
        prefs = hardwareMap.appContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);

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
                setValue(selected, value(selected) - step);
            }
            if (gamepad1.right_bumper && !prevBumperRight) {
                setValue(selected, value(selected) + step);
            }
            prevBumperLeft = gamepad1.left_bumper;
            prevBumperRight = gamepad1.right_bumper;

            if (gamepad1.b && !prevB) {
                setValue(selected, DEFAULTS[selected]);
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
                save();
                savedForSeconds = SAVED_SECONDS;
            }
            prevY = gamepad1.y;
            savedForSeconds -= dt;

            turret.setTargetDeg(targetDeg);

            telemetry.addData("editing", "%s = %.4f   (step %.4f)",
                    NAMES[selected], value(selected), STEPS[selected]);
            telemetry.addData("saved", savedForSeconds > 0 ? "yes, on the robot controller" : "no");
            telemetry.addData("target", "%.1f deg", targetDeg);
            telemetry.addData("actual/error", "%.1f / %.1f deg",
                    turret.getAngleDeg(), turret.getErrorDeg());
            telemetry.addData("rpm/power", "%.1f rpm / %.2f of full",
                    turret.getRpm(), turret.getPower());
            telemetry.addData("on target", "%s  (deadband %.1f deg)",
                    turret.atTarget() ? "yes" : "no", Turret.TOLERANCE);
            telemetry.addLine();

            for (int i = 0; i < NAMES.length; i += 2) {
                telemetry.addData(marker(i) + NAMES[i], "%.4f   %s%.4f",
                        value(i), marker(i + 1) + NAMES[i + 1], value(i + 1));
            }
            telemetry.addData("limits", "max %.0f rpm  %.0f deg/s^2  +/-%.0f deg",
                    Turret.MAX_TURRET_RPM, Turret.ACCEL, Turret.LIMIT);
            telemetry.update();
        }

        turret.stop();
    }

    /** The current value of one tunable, numbered like {@link #NAMES}. */
    private static double value(int index) {
        switch (index) {
            case 0:
                return Turret.P;
            case 1:
                return Turret.I;
            case 2:
                return Turret.D;
            case 3:
                return Turret.D_FILTER;
            case 4:
                return Turret.MAX_TURRET_RPM;
            case 5:
                return Turret.ACCEL;
            case 6:
                return Turret.TOLERANCE;
            case 7:
                return Turret.LIMIT;
            default:
                return 0;
        }
    }

    /** Writes one tunable, clamped to a value the robot can survive. */
    private static void setValue(int index, double value) {
        switch (index) {
            case 0:
                Turret.P = Math.max(0, value);
                break;
            case 1:
                Turret.I = Math.max(0, value);
                break;
            case 2:
                Turret.D = Math.max(0, value);
                break;
            case 3:
                Turret.D_FILTER = clamp(value, 0, 0.99);
                break;
            case 4:
                Turret.MAX_TURRET_RPM = clamp(value, 1, MAX_TURRET_RPM_CAP);
                break;
            case 5:
                Turret.ACCEL = Math.max(50, value);
                break;
            case 6:
                Turret.TOLERANCE = Math.max(0.1, value);
                break;
            case 7:
                Turret.LIMIT = clamp(value, 5, 175);
                break;
            default:
                break;
        }
    }

    /** Saves under Turret's own names, so Main Teleop loads the tuned values. */
    private void save() {
        prefs.edit()
                .putFloat("P", (float) Turret.P)
                .putFloat("I", (float) Turret.I)
                .putFloat("D", (float) Turret.D)
                .putFloat("D_FILTER", (float) Turret.D_FILTER)
                .putFloat("MAX_TURRET_RPM", (float) Turret.MAX_TURRET_RPM)
                .putFloat("ACCEL", (float) Turret.ACCEL)
                .putFloat("TOLERANCE", (float) Turret.TOLERANCE)
                .apply();
    }

    /** Marks the row being edited so it is easy to follow on the screen. */
    private String marker(int index) {
        return index == selected ? "> " : "";
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
