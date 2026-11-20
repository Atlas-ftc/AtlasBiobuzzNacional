package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
@TeleOp(name = "disgrama", group = "Testes")
public class disgrama extends LinearOpMode {

    public static double TORQUE_POWER = 1;

    // Tempo máximo de segurança para o movimento
    public static double TIMEOUT_SECONDS = 3;

    private DcMotorEx torre;
    private FtcDashboard dashboard;

    @Override
    public void runOpMode() {

        torre = hardwareMap.get(DcMotorEx.class, "torre");

        dashboard = FtcDashboard.getInstance();

        torre.setDirection(DcMotorSimple.Direction.FORWARD);
        torre.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        torre.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        int ticksIniciais = 0;
        int ticksFinais = 0;
        int diferencaTicks = 0;

        telemetry.addLine("CALIBRACAO DA TORRE - 360 GRAUS");
        telemetry.addLine("Confira se existe espaco livre para uma volta completa.");
        telemetry.addLine("Aperte A para iniciar o teste.");
        telemetry.addData("Encoder inicial", torre.getCurrentPosition());
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Aguarda o botão A para iniciar
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Pressione A para iniciar");
            telemetry.addData("Ticks atuais", torre.getCurrentPosition());
            telemetry.update();
            sleep(20);
        }

        if (!opModeIsActive()) return;

        // Captura posição inicial
        ticksIniciais = torre.getCurrentPosition();

        long inicio = System.currentTimeMillis();

        // Gira a torre
        torre.setPower(TORQUE_POWER);

        while (opModeIsActive() &&
                (System.currentTimeMillis() - inicio) / 1000.0 < TIMEOUT_SECONDS) {

            ticksFinais = torre.getCurrentPosition();
            diferencaTicks = ticksFinais - ticksIniciais;

            telemetry.addLine("TORRE EM MOVIMENTO");
            telemetry.addData("Ticks iniciais", ticksIniciais);
            telemetry.addData("Ticks atuais", ticksFinais);
            telemetry.addData("Diferenca", diferencaTicks);
            telemetry.addData("Potencia", TORQUE_POWER);

            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Ticks iniciais", ticksIniciais);
            packet.put("Ticks atuais", ticksFinais);
            packet.put("Diferenca ticks", diferencaTicks);

            dashboard.sendTelemetryPacket(packet);

            sleep(20);
        }

        // Para o motor
        torre.setPower(0);

        ticksFinais = torre.getCurrentPosition();
        diferencaTicks = ticksFinais - ticksIniciais;

        telemetry.addLine("TESTE FINALIZADO");
        telemetry.addData("Ticks iniciais", ticksIniciais);
        telemetry.addData("Ticks finais", ticksFinais);
        telemetry.addData("DIFERENCA DE TICKS", diferencaTicks);
        telemetry.addData("Valor absoluto", Math.abs(diferencaTicks));
        telemetry.addLine("Confira se a torre completou exatamente 360 graus.");
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Ticks iniciais", ticksIniciais);
        packet.put("Ticks finais", ticksFinais);
        packet.put("DIFERENCA DE TICKS", diferencaTicks);
        packet.put("Valor absoluto", Math.abs(diferencaTicks));
        dashboard.sendTelemetryPacket(packet);

        while (opModeIsActive()) {
            telemetry.addData("TICKS POR VOLTA", Math.abs(diferencaTicks));
            telemetry.addLine("Anote esse valor para configurar TICKS_PER_TURRET_REV.");
            telemetry.update();
            sleep(100);
        }
    }
}