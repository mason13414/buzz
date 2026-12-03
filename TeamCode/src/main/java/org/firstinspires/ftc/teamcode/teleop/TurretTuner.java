package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Tunes the turret PID live from the FTC Dashboard, with no field and no
 * follower: just an angle and the encoder.
 * <p>
 * Open the Dashboard (http://192.168.43.1:8080/dash on the phone's Wi-Fi, or the
 * robot controller's IP) and edit {@code P}, {@code I}, {@code D},
 * {@code MAX_TURRET_RPM} and {@code ACCEL} in its tunables list: every change
 * takes effect on the next loop, no restart. Nothing is saved, so when the
 * numbers are right, copy them into the Turret class.
 * <p>
 * The point is to kill the jitter. Raise {@code P} until the turret reaches the
 * target quickly, add {@code D} only if it overshoots and rings, then widen
 * {@code TOLERANCE} and {@code D_FILTER} until the buzzing stops. If it buzzes
 * at rest, the deadband or the filter is the fix, not more {@code D}.
 * <p>
 * Controls on gamepad1: dpad left/right move the target 5 deg, x re-zeros the
 * encoder and the target. The starting target is 0 deg, which is wherever the
 * turret pointed when the OpMode started.
 * <p>
 * Free speed is 156 rpm at the turret (312 rpm motor through 2:1), so a 90 deg
 * step takes about 0.09 s at full speed, and less under the 60 rpm cap.
 */
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends LinearOpMode {

    private static final double STEP_DEG = 5.0;

    private Turret turret;

    private double targetDeg = 0;

    private boolean prevLeft = false;
    private boolean prevRight = false;
    private boolean prevX = false;

    @Override
    public void runOpMode() {
        // Start the Dashboard before the Turret class loads, so the Dashboard sees
        // its tunable fields and lists them for live editing.
        FtcDashboard.getInstance();

        turret = new Turret(hardwareMap);

        telemetry.addLine("Turret Tuner: tune P, I, D, MAX_TURRET_RPM, ACCEL in the Dashboard");
        telemetry.addLine("motor 312 rpm, 2:1 -> 156 rpm, 1075.4 counts per turret rev");
        telemetry.addLine();
        telemetry.addLine("dpad left/right  target -/+ 5 deg");
        telemetry.addLine("x                re-zero encoder and target");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_right && !prevRight) {
                targetDeg += STEP_DEG;
            }
            prevRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !prevLeft) {
                targetDeg -= STEP_DEG;
            }
            prevLeft = gamepad1.dpad_left;

            if (gamepad1.x && !prevX) {
                turret.resetEncoder();
                targetDeg = 0;
            }
            prevX = gamepad1.x;

            turret.setTargetDeg(targetDeg);

            telemetry.addData("target", "%.1f deg", turret.getTargetDeg());
            telemetry.addData("actual", "%.1f deg", turret.getAngleDeg());
            telemetry.addData("error", "%.1f deg", turret.getErrorDeg());
            telemetry.addData("rpm", "%.1f rpm", turret.getRpm());
            telemetry.addData("power", "%.2f of full speed", turret.getPower());
            telemetry.addData("on target", "%s  (deadband %.1f deg)",
                    turret.atTarget() ? "yes" : "no", Turret.TOLERANCE);
            telemetry.addLine();

            telemetry.addData("P", "%.5f", Turret.P);
            telemetry.addData("I", "%.5f", Turret.I);
            telemetry.addData("D", "%.5f", Turret.D);
            telemetry.addData("filter", "%.2f", Turret.D_FILTER);
            telemetry.addData("limits", "%.0f rpm  %.0f deg/s^2  +/-%.0f deg",
                    Turret.MAX_TURRET_RPM, Turret.ACCEL, Turret.LIMIT);
            telemetry.update();
        }

        turret.stop();
    }
}
