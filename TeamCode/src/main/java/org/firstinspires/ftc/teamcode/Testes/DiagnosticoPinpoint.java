package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * DIAGNOSTICO DO PINPOINT
 *
 * Como usar:
 *  1. Robo parado e no chao. Dar INIT e esperar o status ficar READY.
 *  2. TESTE 1: dar START e EMPURRAR O ROBO COM A MAO (sem mexer nos sticks).
 *  3. TESTE 2: dirigir devagar pelos sticks (30% de potencia), como no autonomo.
 *     Se o TESTE 1 funciona e o TESTE 2 nao: pod perde contato com o chao
 *     quando o robo acelera, ou ruido eletrico dos motores nos cabos dos pods.
 *  4. Observar:
 *     - "Encoder X/Y (ticks)" mudam?  -> se NAO, o problema e fisico
 *       (pod, cabo, porta ou roda sem contato com o chao).
 *     - Encoders mudam mas "Pos X/Y" nao? -> problema de configuracao.
 *     - "Status" mostra FAULT_...?      -> o proprio Pinpoint esta acusando o erro.
 *
 * Botoes:
 *  A  = resetPosAndIMU (robo PARADO!)
 *  B  = offsets em ZERO (teste: inclinar a placa nao deve mais mexer X/Y)
 *  X  = offsets do Constants do Pedro (-7.5 / -7.5 in)
 */
@TeleOp(name = "DiagnosticoPinpoint", group = "Testes")
public class DiagnosticoPinpoint extends LinearOpMode {

    // Mesmos valores do pedroPathing/Constants.java
    private static final double X_POD_OFFSET_IN = -7.5;  // forwardPodY
    private static final double Y_POD_OFFSET_IN = -7.5;  // strafePodX

    // Potencia baixa para o teste dirigindo
    private static final double DRIVE_POWER = 0.3;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Motores com os mesmos nomes e direcoes do Constants do Pedro
        DcMotor lf = hardwareMap.get(DcMotor.class, "superiorEsquerdo");
        DcMotor lr = hardwareMap.get(DcMotor.class, "inferiorEsquerdo");
        DcMotor rf = hardwareMap.get(DcMotor.class, "superiorDireito");
        DcMotor rr = hardwareMap.get(DcMotor.class, "inferiorDireito");
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lr.setDirection(DcMotorSimple.Direction.FORWARD);
        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rr.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{lf, lr, rf, rr}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Configuracao completa (o TeleOpAzul NAO faz isso hoje)
        pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,  // X (frente)
                GoBildaPinpointDriver.EncoderDirection.FORWARD);  // Y (lateral)
        pinpoint.resetPosAndIMU();

        int encXInicial = 0;
        int encYInicial = 0;
        boolean prevA = false;
        String offsetsAtuais = "Pedro (-7.5 / -7.5 in)";

        while (opModeInInit()) {
            pinpoint.update();
            encXInicial = pinpoint.getEncoderX();
            encYInicial = pinpoint.getEncoderY();
            telemetry.addLine("Robo PARADO. Aguarde status READY e de START.");
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.addData("Versao firmware", pinpoint.getDeviceVersion());
            telemetry.update();
        }

        while (opModeIsActive()) {
            pinpoint.update();

            if (gamepad1.a && !prevA) {
                pinpoint.resetPosAndIMU();
                encXInicial = pinpoint.getEncoderX();
                encYInicial = pinpoint.getEncoderY();
            }
            prevA = gamepad1.a;

            if (gamepad1.b) {
                pinpoint.setOffsets(0, 0, DistanceUnit.INCH);
                offsetsAtuais = "ZERO (teste)";
            }
            if (gamepad1.x) {
                pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
                offsetsAtuais = "Pedro (-7.5 / -7.5 in)";
            }

            // Dirigir devagar com os motores (mesma situacao do autonomo).
            // Mixagem padrao de mecanum, igual a do Pedro.
            double f = -gamepad1.left_stick_y;
            double s = gamepad1.left_stick_x;
            double t = gamepad1.right_stick_x;
            lf.setPower((f + s + t) * DRIVE_POWER);
            lr.setPower((f - s + t) * DRIVE_POWER);
            rf.setPower((f - s - t) * DRIVE_POWER);
            rr.setPower((f + s - t) * DRIVE_POWER);

            Pose2D pose = pinpoint.getPosition();
            int encX = pinpoint.getEncoderX();
            int encY = pinpoint.getEncoderY();

            telemetry.addLine("=== ESTADO DO PINPOINT ===");
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.addData("Versao firmware", pinpoint.getDeviceVersion());
            telemetry.addData("Loop interno (us)", pinpoint.getLoopTime());
            telemetry.addData("Frequencia (Hz)", "%.0f", pinpoint.getFrequency());
            telemetry.addData("Offsets", offsetsAtuais);

            telemetry.addLine("=== ENCODERS BRUTOS ===");
            telemetry.addData("Encoder X (ticks)", encX);
            telemetry.addData("Encoder Y (ticks)", encY);
            telemetry.addData("Variacao X desde START", encX - encXInicial);
            telemetry.addData("Variacao Y desde START", encY - encYInicial);

            telemetry.addLine("=== POSICAO CALCULADA ===");
            telemetry.addData("Pos X (in)", "%.2f", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Pos Y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.2f", pose.getHeading(AngleUnit.DEGREES));

            telemetry.addData("Y em MM", pinpoint.getPosY(DistanceUnit.MM));

            telemetry.addLine("");
            telemetry.addLine("Sticks = dirigir (30%)");
            telemetry.addLine("A = reset | B = offsets zero | X = offsets Pedro");
            telemetry.update();
        }
    }
}
