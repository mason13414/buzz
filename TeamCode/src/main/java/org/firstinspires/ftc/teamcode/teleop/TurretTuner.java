package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Tunes the turret PID without a field: no follower, no goal, just an angle.
 * <p>
 * The point is to kill the jitter. Raise {@code P} until the turret reaches the
 * target quickly, then add {@code D} only if it overshoots, then widen
 * {@link Turret#TURRET_TOLERANCE} and {@link Turret#TURRET_D_FILTER} until the
 * buzzing stops. If it buzzes at rest, the deadband or the filter is the fix, not
 * more {@code D}.
 * <p>
 * Controls:
 * left stick y  jog the motor directly, bypassing the PID (check direction)
 * dpad up/down  move the target 5 deg
 * dpad L/R      move the target 1 deg
 * right bumper  pick the gain to adjust: P, I, then D
 * a / b         selected gain times 1.2 / 0.8
 * y             target back to 0 deg
 * x             re-zero the encoder
 * left bumper   put P, I and D back to the values in the Turret class
 * <p>
 * The gains live in {@link Turret} as static fields, so nothing is saved: when
 * the numbers are right, copy the telemetry values into the Turret class.
 * Free speed is 217.5 rpm at the turret, so a 90 deg step takes about 0.07 s.
 */
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends LinearOpMode {

    /** The values in Turret.java when this OpMode starts, for the reset button. */
    private static final double START_P = Turret.TURRET_P;
    private static final double START_I = Turret.TURRET_I;
    private static final double START_D = Turret.TURRET_D;

    private static final double TARGET_STEP = 5.0;
    private static final double TARGET_STEP_FINE = 1.0;
    private static final double GAIN_STEP = 1.2;

    private static final String[] GAIN_NAMES = {"P", "I", "D"};

    private Turret turret;

    private double targetDeg = 0;
    private int selected = 0;

    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevLeft = false;
    private boolean prevRight = false;
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevRightBumper = false;
    private boolean prevLeftBumper = false;

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap);

        telemetry.addLine("Turret Tuner: P, I, D on degrees");
        telemetry.addLine();
        telemetry.addLine("left stick y  jog the motor directly");
        telemetry.addLine("dpad up/down  target +/-5 deg");
        telemetry.addLine("dpad L/R      target +/-1 deg");
        telemetry.addLine("right bumper  pick P, I or D");
        telemetry.addLine("a / b         gain x1.2 / x0.8");
        telemetry.addLine("y             target 0 deg");
        telemetry.addLine("x             re-zero encoder");
        telemetry.addLine("left bumper   reset the gains");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double jog = -gamepad1.left_stick_y;

            if (Math.abs(jog) > 0.1) {
                turret.jog(jog);
            } else {
                turret.setTargetDeg(targetDeg);
            }

            if (gamepad1.dpad_up && !prevUp) {
                targetDeg += TARGET_STEP;
            }
            prevUp = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !prevDown) {
                targetDeg -= TARGET_STEP;
            }
            prevDown = gamepad1.dpad_down;

            if (gamepad1.dpad_right && !prevRight) {
                targetDeg += TARGET_STEP_FINE;
            }
            prevRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !prevLeft) {
                targetDeg -= TARGET_STEP_FINE;
            }
            prevLeft = gamepad1.dpad_left;

            if (gamepad1.right_bumper && !prevRightBumper) {
                selected = (selected + 1) % GAIN_NAMES.length;
            }
            prevRightBumper = gamepad1.right_bumper;

            if (gamepad1.a && !prevA) {
                scaleGain(GAIN_STEP);
            }
            prevA = gamepad1.a;

            if (gamepad1.b && !prevB) {
                scaleGain(1.0 / GAIN_STEP);
            }
            prevB = gamepad1.b;

            if (gamepad1.y && !prevY) {
                targetDeg = 0;
            }
            prevY = gamepad1.y;

            if (gamepad1.x && !prevX) {
                turret.resetEncoder();
                targetDeg = 0;
            }
            prevX = gamepad1.x;

            if (gamepad1.left_bumper && !prevLeftBumper) {
                Turret.TURRET_P = START_P;
                Turret.TURRET_I = START_I;
                Turret.TURRET_D = START_D;
            }
            prevLeftBumper = gamepad1.left_bumper;

            telemetry.addData("motor", "%.0f rpm  2:1  ->  %.1f rpm  %.0f deg/s",
                    Turret.MOTOR_FREE_RPM, Turret.TURRET_FREE_RPM,
                    Turret.TURRET_FREE_DEG_PER_SEC);
            telemetry.addData("encoder", "%.1f counts per turret rev", Turret.COUNTS_PER_TURRET_REV);
            telemetry.addLine();

            telemetry.addData("target", "%.1f deg", turret.getTargetDeg());
            telemetry.addData("angle", "%.1f deg", turret.getAngleDeg());
            telemetry.addData("error", "%.1f deg", turret.getErrorDeg());
            telemetry.addData("power", "%.2f", turret.getPower());
            telemetry.addData("on target", "%s  (deadband %.1f deg)",
                    turret.atTarget() ? "yes" : "no", Turret.TURRET_TOLERANCE);
            telemetry.addLine();

            telemetry.addData("editing", GAIN_NAMES[selected]);
            telemetry.addData("P", "%.5f", Turret.TURRET_P);
            telemetry.addData("I", "%.5f", Turret.TURRET_I);
            telemetry.addData("D", "%.5f", Turret.TURRET_D);
            telemetry.addData("filter", "%.2f  integral band %.1f deg",
                    Turret.TURRET_D_FILTER, Turret.TURRET_I_BAND);
            telemetry.update();
        }

        turret.stop();
    }

    private void scaleGain(double factor) {
        if (selected == 0) {
            Turret.TURRET_P *= factor;
        } else if (selected == 1) {
            Turret.TURRET_I *= factor;
        } else {
            Turret.TURRET_D *= factor;
        }
    }
}
