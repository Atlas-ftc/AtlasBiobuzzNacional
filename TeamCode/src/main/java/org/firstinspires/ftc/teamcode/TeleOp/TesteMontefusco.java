package org.firstinspires.ftc.teamcode.TeleOp;


// ====== VISÃO ======
import android.util.Size;

import org.firstinspires.ftc.robotcore.internal.camera.delegating.DelegatingCaptureSequence;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

// ====== DASHBOARD ======
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name="testesMotor")

public class TesteMontefusco extends LinearOpMode {

    DcMotorEx fl;
    DcMotorEx fr;
    DcMotorEx bl;
    DcMotorEx br;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        // Freio.
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x ;
            double rx = gamepad1.right_stick_x;

            fl.setPower((y + x + rx));
            bl.setPower((y - x + rx));
            fr.setPower((y - x - rx));
            br.setPower((y + x - rx));}
    }
    public void funcaotestemotor(){
        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        // Freio.
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x ;
            double rx = gamepad1.right_stick_x;

            fl.setPower((y + x + rx));
            bl.setPower((y - x + rx));
            fr.setPower((y - x - rx));
            br.setPower((y + x - rx));
    }
}}