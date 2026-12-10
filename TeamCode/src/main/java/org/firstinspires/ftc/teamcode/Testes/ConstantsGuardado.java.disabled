package org.firstinspires.ftc.teamcode.Testes;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class ConstantsGuardado { /**
    package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

    public class Constants {

        public static PathConstraints pathConstraints = new PathConstraints(
                0.99,
                100,
                1.4,
                1);

        public static Follower createFollower(HardwareMap hardwareMap) {
            return new FollowerBuilder(followerConstants, hardwareMap)
                    .pinpointLocalizer(localizerConstants)
                    .pathConstraints(pathConstraints)
                    .mecanumDrivetrain(driveConstants)
                    //.twoWheelLocalizer(twoWheelConstants)
                    .build();
        }

        public static FollowerConstants followerConstants = new FollowerConstants()
                .mass(10.75)
                .forwardZeroPowerAcceleration(-38.836420524242314)
                .lateralZeroPowerAcceleration(-66.55203324172197)
                .headingPIDFCoefficients(new PIDFCoefficients(0.6, 0, 0.04, 0.06))
                .translationalPIDFCoefficients(new PIDFCoefficients(0.08, 0.0, 0.0008, 0.07))
                .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.008, 0.0, 0.001, 0.6, 0.02));

        public static TwoWheelConstants twoWheelConstants = new TwoWheelConstants()
                .forwardTicksToInches(282995.0374971)
                .strafeTicksToInches(-10478.38878820);

        public static MecanumConstants driveConstants = new MecanumConstants()
                .xVelocity(75.17362867941068)
                .yVelocity(59.32947402113066)
                .maxPower(0.4)
                .rightFrontMotorName("superiorDireito")
                .rightRearMotorName("inferiorDireito")
                .leftRearMotorName("inferiorEsquerdo")
                .leftFrontMotorName("superiorEsquerdo")
                .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
                .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
                .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
                .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD);

        public static PinpointConstants localizerConstants = new PinpointConstants()
                .forwardPodY(-7.5)
                .strafePodX(-7.5)
                .distanceUnit(DistanceUnit.INCH)
                .hardwareMapName("pinpoint")
                .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
                .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
                .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    }
**/
}
