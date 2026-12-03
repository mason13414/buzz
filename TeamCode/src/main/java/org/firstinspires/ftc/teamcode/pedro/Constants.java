package org.firstinspires.ftc.teamcode.pedro;


import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 configuration.
 * <p>
 * This file is deliberately small: in Pedro 3 the drivetrain only needs motor names
 * and directions, the localizer only needs the sensor name plus pod offsets, and the
 * Foresight algorithm is tuned on the robot with AutoTune instead of by hand.
 * <p>
 * Everything labelled TODO is a placeholder. Run the Mecanum, Pinpoint and Foresight
 * procedures in AutoTune (http://192.168.43.1:10158) and paste the generated config
 * blocks over these.
 */
public class Constants {

    /** Motor names are unchanged from last season. */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

        // Holds the wheels when the sticks are released in teleop.
        c.manualBrakeMode.set(true);
    });

    /** Pinpoint is still the localizer; its mounting on the new robot is unknown. */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.595803028016579);
        c.yPodOffset.set(-0.22575688174390418);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /**
     * Foresight = the path-following algorithm that replaces Pedro 2's predictive braking.
     * The controllers below are generic starting points; AutoTune replaces every number.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2893423220787986);
                Controller secondaryTranslationalForward = Controller.proportional(0.10690425663887948);
                Controller primaryTranslationalLateral = Controller.proportional(0.36748052103728346);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13577423326291022);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011289723375512161));
                c.brake.set(Controller.proportionalFeedforward(0.009596264869185337));

                c.headingFeedback.set(Controller.proportional(3.743588689429696));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05386277772930734, 0.004116964651890528));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08308397318274537, 0.049690853293226006));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015687966850042028, 0.001793802132561773));

                c.maxAchievableForwardVelocity.set(71.21392626941146);
                c.maxAchievableStrafeVelocity.set(60.05704329691184);
                c.naturalForwardDeceleration.set(32.090686838311775);
                c.naturalStrafeDeceleration.set(68.40387458493657);
            }
    );

    /** The one object the whole robot talks to for pose and path following. */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig));
    }

    /** Used by the AutoTune procedures, which need the drivetrain on its own. */
    public static Mecanum drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    /** Used by the AutoTune procedures, which need the localizer on its own. */
    public static PinpointLocalizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }
}
