
package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Teste Flower", group = "Testes")
public class TesteFlower extends LinearOpMode {
private Servo flower;
private Servo flower1;

    @Override
    public void runOpMode() {

        // Inicializa somente o servo Flower
        flower = hardwareMap.get(Servo.class, "Flower");
        flower1 = hardwareMap.get(Servo.class, "Flower1");

        telemetry.addLine("Teste Flower pronto!");
        telemetry.addLine("A = Abaixar");
        telemetry.addLine("B = Levantar");
        telemetry.addLine("Y = Meio");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                flower.setPosition(1.0);
                flower1.setPosition(1.0);
            }

            if (gamepad1.b) {
                flower.setPosition(0.0);
                flower1.setPosition(0.0);
            }

            if (gamepad1.y) {
                flower.setPosition(0.45);
                flower1.setPosition(0.45);
            }

            telemetry.addData("Posicao atual", flower.getPosition());
            telemetry.addData("Posicao atual Flower1", flower1.getPosition());
            telemetry.update();
        }
    }
}
