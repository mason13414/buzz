package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The shooter: one flywheel motor, its final gains, and the speed a distance
 * from the hive needs.
 * <p>
 * The gains are final, found with the flywheel tuner: P = {@link #P} and F =
 * {@link #F}, with I and D at 0. A flywheel needs no I and no D. They go to
 * the motor's own velocity loop, the same one the tuner edited, so they are in
 * the hub's units. If the motor type in the robot configuration changes, the
 * counts per revolution change with it and the gains have to be found again:
 * nothing here converts them.
 * <p>
 * A velocity PID with all-zero gains outputs nothing, but these are not zero,
 * so the flywheel spins as soon as {@link #setRpm} is called — no hand-mixed
 * power anywhere, ever. Nothing starts it by itself: the OpModes decide.
 * <p>
 * The distance-to-speed logic lives here, in {@link #rpmForDistance}: a table
 * of distances from the hive in inches, each with the speed it needs, read as
 * a straight line between the points and held flat past either end. The table
 * below is a guess, marked TODO; the speed-from-distance tuner is what fills
 * it in with measured numbers.
 */
public class Shooter {

    /** Config name in the Driver Station. */
    public static final String MOTOR_NAME = "flywheel1";

    // ---- The final gains. Change these, never the units. ----

    /** Prop gain, in the hub's units. */
    public static final double P = 15.0;
    /** Integral gain: a flywheel does not need it, and it winds up. */
    public static final double I = 0.0;
    /** Derivative gain: a flywheel does not need it either. */
    public static final double D = 0.0;
    /** Feedforward gain, the one that actually holds the speed. */
    public static final double F = 11.0;

    // ---- The speeds, in rpm at the flywheel. ----

    /** Slowest speed the table uses. */
    public static final double MIN_RPM = 1000.0;
    /** Fastest speed the table uses. */
    public static final double MAX_RPM = 1750.0;
    /** How far one press of the tuner's dpad moves the speed. */
    public static final double RPM_STEP = 50.0;

    // ---- The table: distance from the hive in inches, and the speed there. ----

    /**
     * Distances from the hive, in inches, smallest first.
     * TODO: replace with the distances measured with the speed tuner.
     */
    private static final double[] DISTANCE_IN = {24.0, 120.0};

    /** The speed each distance in {@link #DISTANCE_IN} needs, in rpm. */
    private static final double[] RPM = {MIN_RPM, MAX_RPM};

    /** Used when the motor type in the configuration says nothing useful. */
    private static final double FALLBACK_TICKS_PER_REV = 537.7;

    private final DcMotorEx motor;
    private final double ticksPerRev;

    /** 0 until {@link #setRpm} is called: nothing spins on its own. */
    private double targetRpm = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        // A flywheel coasts: braking would stop it between shots.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ticksPerRev = motor.getMotorType().getTicksPerRev() > 0
                ? motor.getMotorType().getTicksPerRev()
                : FALLBACK_TICKS_PER_REV;

        motor.setVelocityPIDFCoefficients(P, I, D, F);
        motor.setVelocity(0);
    }

    /** Spins at a speed, in rpm; 0 lets it coast down and above MAX_RPM is capped. */
    public void setRpm(double rpm) {
        double wanted = clamp(rpm, 0, MAX_RPM);
        if (wanted == targetRpm) {
            return; // Repeated per-loop calls with the same speed write nothing.
        }
        targetRpm = wanted;
        motor.setVelocity(targetRpm / 60.0 * ticksPerRev);
    }

    /** Spins at the speed the table gives for a distance from the hive. */
    public void spinUpForDistance(double inches) {
        setRpm(rpmForDistance(inches));
    }

    /** Lets the flywheel coast down. */
    public void stop() {
        setRpm(0);
    }

    /**
     * The speed the table gives for a distance from the hive, in rpm. Straight
     * between the measured points, and the nearest point past either end.
     */
    public static double rpmForDistance(double inches) {
        if (inches <= DISTANCE_IN[0]) {
            return RPM[0];
        }
        for (int i = 1; i < DISTANCE_IN.length; i++) {
            if (inches <= DISTANCE_IN[i]) {
                double span = DISTANCE_IN[i] - DISTANCE_IN[i - 1];
                double t = span <= 0 ? 1.0 : (inches - DISTANCE_IN[i - 1]) / span;
                return RPM[i - 1] + t * (RPM[i] - RPM[i - 1]);
            }
        }
        return RPM[RPM.length - 1];
    }

    /** Flywheel speed right now, in rpm (negative if it is still coasting back). */
    public double getRpm() {
        return motor.getVelocity() * 60.0 / ticksPerRev;
    }

    /** The speed the flywheel has been told to hold, in rpm. */
    public double getTargetRpm() {
        return targetRpm;
    }

    /** True when the flywheel is within {@code toleranceRpm} of its target. */
    public boolean atSpeed(double toleranceRpm) {
        return Math.abs(getRpm() - targetRpm) < toleranceRpm;
    }

    /** How fast full power is for this motor, in rpm: a speed cap, not a target. */
    public double getFreeRpm() {
        return motor.getMotorType().getAchieveableMaxTicksPerSecond()
                * 60.0 / ticksPerRev;
    }

    /** Counts per revolution this motor reports, for the tuner's screen. */
    public double getTicksPerRev() {
        return ticksPerRev;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
