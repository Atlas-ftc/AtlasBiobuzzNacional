
package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
@TeleOp(name = "TesteMotor123", group = "TeleOp")
public class TesteMotor123 extends LinearOpMode {

    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx shooter, intake, transfer;

    // Configurações pelo FTC Dashboard
    public static double SHOOTER_VELOCITY = 1500;

    // Coeficientes PIDF iniciais
    public static double P = 10.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 12.0;

    private PIDFCoefficients pidf;

    @Override
    public void runOpMode() {

        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");
        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        // Dashboard
        FtcDashboard dashboard = FtcDashboard.getInstance();

        telemetry = new MultipleTelemetry(
                telemetry,
                dashboard.getTelemetry()
        );

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.b) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }
                if (gamepad1.x) {
                    intake.setPower(1);
                    transfer.setPower(1);
                } else {
                    transfer.setPower(0);
                    intake.setPower(0);
                }
                if (gamepad1.y) {
                    intake.setPower(0.90);
                    transfer.setPower(-1);
                } else {
                    transfer.setPower(0);
                    intake.setPower(0);
                }
             }
        }
    }

