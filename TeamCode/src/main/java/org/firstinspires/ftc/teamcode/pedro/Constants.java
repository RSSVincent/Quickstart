package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("left_drive_f");
        c.frontRightName.set("right_drive_f");
        c.backLeftName.set("left_drive_b");
        c.backRightName.set("right_drive_b");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24170903401287527);
                Controller secondaryTranslationalForward = Controller.proportional(0.08930502948341913);
                Controller primaryTranslationalLateral = Controller.proportional(0.25059447063766116);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09258796089303821);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.024100155768876776));
                c.brake.set(Controller.proportionalFeedforward(0.02048513240354526));

                c.headingFeedback.set(Controller.proportional(3.5555491109654342));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.036274183136754255, 0.008936219978353407));

                c.linearBrakeCoefficients.set(Matrix.diag(0.04268188383129437, 0.055972474771193326));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020892099722754427, 0.0013816139022121414));

                c.maxAchievableForwardVelocity.set(46.10016169636462);
                c.maxAchievableStrafeVelocity.set(36.75629574883979);
                c.naturalForwardDeceleration.set(34.39321588915387);
                c.naturalStrafeDeceleration.set(56.68406317241265);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.969418142724225);
        c.yPodOffset.set(-0.40362095269631215);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }


}