
package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;

@Config
@TeleOp(name = "TesteMotor", group = "TeleOp")
public class TesteMotor extends LinearOpMode {

    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx shooter, intake, transfer;

    // Configurações pelo FTC Dashboard
    public static double SHOOTER_VELOCITY = 1210;
    public static double INTAKE_VELOCITY = 0.4;
    public static double TRANSFER_VELOCITY = 0.5;
    // Coeficientes PIDF iniciais
    public static double P = 121.0;
    public static double I = 0.1;
    public static double D = 123.0;
    public static double F = 15;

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
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Dashboard
        FtcDashboard dashboard = FtcDashboard.getInstance();

        telemetry = new MultipleTelemetry(
                telemetry,
                dashboard.getTelemetry()
        );

        waitForStart();

        while (opModeIsActive()) {
            intake();
        }

        shooter.setVelocity(0);


    }
    public void intake() {
        // Atualiza o PIDF configurado no Dashboard
        pidf = new PIDFCoefficients(P, I, D, F);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        if (gamepad1.y) {
            intake.setPower(0.90);
            transfer.setPower(-1);

        } else if (gamepad1.x) {
            intake.setPower(INTAKE_VELOCITY);
            transfer.setPower(TRANSFER_VELOCITY);
        }
        else {
            intake.setPower(0);
            transfer.setPower(0);
        }


        if (gamepad1.right_bumper) {
            shooter.setVelocity(SHOOTER_VELOCITY);
        } else {
            shooter.setVelocity(0);
        }

        double velocidadeAtual = shooter.getVelocity();
        double erro = SHOOTER_VELOCITY - velocidadeAtual;

        telemetry.addData("Shooter ligado", gamepad1.a);
        telemetry.addData("Velocidade desejada (ticks/s)", SHOOTER_VELOCITY);
        telemetry.addData("Velocidade atual (ticks/s)", velocidadeAtual);
        telemetry.addData("Erro (ticks/s)", erro);

        telemetry.addLine("--- PIDF ---");
        telemetry.addData("P", P);
        telemetry.addData("I", I);
        telemetry.addData("D", D);
        telemetry.addData("F", F);

        telemetry.update();
    }
}

