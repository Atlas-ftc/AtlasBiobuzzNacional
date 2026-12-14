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
                Controller primaryTranslationalForward = Controller.proportional(0.5253365989293912);
                Controller secondaryTranslationalForward = Controller.proportional(0.19409783605195888);
                Controller primaryTranslationalLateral = Controller.proportional(0.0208059716935541);
                Controller secondaryTranslationalLateral = Controller.proportional(0.0341350972606902);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012741660576991045));
                c.brake.set(Controller.proportionalFeedforward(0.010830411490442388));

                c.headingFeedback.set(Controller.proportional(1.2488816110912));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.09674038215625766, 0.009079803032071097));

                c.linearBrakeCoefficients.set(Matrix.diag(0.17516195204229232, 0.08596966692920902));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020248101074040706, 0.002277076146390206));

                c.maxAchievableForwardVelocity.set(77.8205802877228);
                c.maxAchievableStrafeVelocity.set(53.86637648535496);
                c.naturalForwardDeceleration.set(39.97654352886978);
                c.naturalStrafeDeceleration.set(179.9825176532921);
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