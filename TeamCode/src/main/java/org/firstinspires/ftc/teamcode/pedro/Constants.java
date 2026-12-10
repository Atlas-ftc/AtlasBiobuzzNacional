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

public class Constants {

    // CONFIGURAÇÃO DOS MOTORES
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("superiorEsquerdo");
        c.frontRightName.set("superiorDireito");
        c.backLeftName.set("inferiorEsquerdo");
        c.backRightName.set("inferiorDireito");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.8561091535673367);
        c.yPodOffset.set(-5.337325569212906);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.8120463268112896);
                Controller secondaryTranslationalForward = Controller.proportional(0.18918743562693174);
                Controller primaryTranslationalLateral = Controller.proportional(4.400454378577894);
                Controller secondaryTranslationalLateral = Controller.proportional(0.738691525495331);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012572005312747136));
                c.brake.set(Controller.proportionalFeedforward(0.010686204515835065));

                c.headingFeedback.set(Controller.proportional(2.799828895775246));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0949876845263432, 0.008582953552137817));

                c.linearBrakeCoefficients.set(Matrix.diag(0.14994703228910658, 0.030095300175120396));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002122522006986774, 0.0037879961979008594));

                c.maxAchievableForwardVelocity.set(53.910515842543724);
                c.maxAchievableStrafeVelocity.set(38.55297450062585);
                c.naturalForwardDeceleration.set(28.11847801254415);
                c.naturalStrafeDeceleration.set(74.70602918486529);
            }
    );
    // CRIAÇÃO DO FOLLOWER
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}