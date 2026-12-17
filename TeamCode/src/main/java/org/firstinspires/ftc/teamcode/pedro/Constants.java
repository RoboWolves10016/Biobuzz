package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.FusionLocalizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

        c.manualBrakeMode.set(true);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-64 / 25.4);
        c.yPodOffset.set(-141.325 / 25.4);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.2605077427560874);
//                Controller secondaryTranslationalForward = Controller.proportional(0.0962506500532872);
//                Controller primaryTranslationalLateral = Controller.proportional(0.3718985657670391);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.13740658273822554);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.016960121013997943));
//                c.brake.set(Controller.proportionalFeedforward(0.01441610286189825));
//
//                c.headingFeedback.set(Controller.proportional(5.039041100804522));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03777735444857529, 0.007490942697974316));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.0658940804125789, 0.045542338125887025));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001273330955467476, 0.0016376365397046892));
//
//                c.maxAchievableForwardVelocity.set(63.07768261795754);
//                c.maxAchievableStrafeVelocity.set(50.1385458752296);
//                c.naturalForwardDeceleration.set(29.996704795650253);
//                c.naturalStrafeDeceleration.set(66.79610029977103);
//            }
//    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25713417879200345);
                Controller secondaryTranslationalForward = Controller.proportional(0.0950042083118475);
                Controller primaryTranslationalLateral = Controller.proportional(0.3470604434788868);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1282295602396041);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011784283967613728));
                c.brake.set(Controller.proportionalFeedforward(0.01001664137247167));

                c.headingFeedback.set(Controller.proportional(5.50329199888075));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05739820625466913, 0.006623654453085722));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11191907229710218, 0.07137970664129933));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014092700528455654, 0.0020899665224541363));

                c.maxAchievableForwardVelocity.set(89.27667811162902);
                c.maxAchievableStrafeVelocity.set(71.07565778099523);
                c.naturalForwardDeceleration.set(35.283471615529315);
                c.naturalStrafeDeceleration.set(79.26060731585564);
            }
    );    /**
     * Caps path speed at a fraction of the robot's top speed, from the next loop on. Call it just
     * before {@code follow()} to slow that path, and {@code setSpeed(1)} to go back to full speed.
     * Every follower starts at full speed.
     *
     * @param fraction 0.5 for half speed; 1 or more for no cap
     */
    public static void setSpeed(double fraction) {
        if (!(fraction > 0)) throw new IllegalArgumentException("Speed must be above 0, not " + fraction);
        foresightConfig.maxPathSpeed.set(fraction >= 1 ? ForesightConfig.Constraint.NONE : fraction);
    }

    public static Follower create(HardwareMap h) {
        // The config is shared by every OpMode, so a cap set by one must not carry into the next.
        setSpeed(1);
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    // Kalman filter over the Pinpoint, for fusing vision positions. Variances are in in² and rad².
    // How sure the filter is of the starting pose: 3 in, 2 degrees.
    public static Pose fusionInitialVariance = new Pose(9, 9, Math.toRadians(2) * Math.toRadians(2));
    // Variance the Pinpoint gains per inch or radian driven: about 1 in of drift per 100 in.
    public static Pose fusionProcessVariance = new Pose(0.01, 0.01, 1e-4);
    // Used only for measurements added without their own variance; Apiary always gives its own.
    public static Pose fusionMeasurementVariance = new Pose(4, 4, 1);
    // Loops of history kept, so that a camera frame can be applied at the time it was captured.
    public static int fusionHistoryLength = 200;

    /** The Pinpoint wrapped in a Kalman filter that vision positions can be added to. */
    public static FusionLocalizer createFusionLocalizer(HardwareMap h) {
        return new FusionLocalizer(
                new PinpointLocalizer(h, localizerConfig),
                fusionInitialVariance,
                fusionProcessVariance,
                fusionMeasurementVariance,
                fusionHistoryLength);
    }

    /**
     * A follower that steers on the fused pose. Add vision positions to its filter, which is
     * {@code (FusionLocalizer) follower.localizer}.
     */
    public static Follower createFused(HardwareMap h) {
        setSpeed(1);
        return new Follower(
                createFusionLocalizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}