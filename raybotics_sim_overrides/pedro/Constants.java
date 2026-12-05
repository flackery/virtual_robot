package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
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

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));
    }


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftDrive");
        c.frontRightName.set("frontRightDrive");
        c.backLeftName.set("backLeftDrive");
        c.backRightName.set("backRightDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true); // SIMULATOR ONLY, matches virtual_robot tuning
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinPoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.8298982635257754);
        c.yPodOffset.set(-1.0140786959430363);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
    });

    // SIMULATOR ONLY (virtual_robot): Foresight tuning measured on virtual_robot's MecDynamic Bot.
    // The team's real-robot tuning is in their repo's pedro/Constants.java and is NOT used here,
    // because it was measured on the real robot and makes the simulated robot oscillate.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.29);
                Controller secondaryTranslationalForward = Controller.proportional(0.11);
                Controller primaryTranslationalLateral = Controller.proportional(0.29);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11);
//                c.forwardTranslational.set(secondaryTranslationalForward);
//                c.strafeTranslational.set(secondaryTranslationalLateral);
                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
                c.coast.set(Controller.proportionalFeedforward(0.02));
                c.brake.set(Controller.proportionalFeedforward(0.017));
                c.headingFeedback.set(Controller.proportional(3.14));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.045, 0.0022));
                c.linearBrakeCoefficients.set(Matrix.diag(0.11, 0.14));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017, 1.6e-4));
                c.maxAchievableForwardVelocity.set(49.9);
                c.maxAchievableStrafeVelocity.set(49.9);
                c.naturalForwardDeceleration.set(24.4);
                c.naturalStrafeDeceleration.set(24.4);
            }
    );

}