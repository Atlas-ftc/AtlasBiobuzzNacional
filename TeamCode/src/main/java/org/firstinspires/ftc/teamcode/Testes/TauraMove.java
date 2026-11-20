package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="Taura Move", group="Linear OpMode")
public class TauraMove extends LinearOpMode {
    Servo servo = hardwareMap.get(Servo.class, "servo");
    Servo servo2 = hardwareMap.get(Servo.class, "servo2");

    Servo tauraServo = servo;
    Servo tauraServo2 = servo2;

    @Override
    public void runOpMode() throws InterruptedException {
        tauraServo.setPosition(0.0);
        tauraServo2.setPosition(0.0);
        waitForStart();
        if (isStopRequested()) return;

        while(opModeIsActive()) {

            if(gamepad1.a) {
                tauraServo.setDirection(Servo.Direction.REVERSE);
                // else if(gamepad1.b)
                // tauraServo.setPosition(Servo.Direction.FORWARD);
            } else
                tauraServo.setPosition(0.0);
            telemetry.update();
        }
    }
    public void funcaotauramove(){
        if(gamepad1.a) {
            tauraServo.setDirection(Servo.Direction.REVERSE);
            // else if(gamepad1.b)
            // tauraServo.setPosition(Servo.Direction.FORWARD);
        } else
            tauraServo.setPosition(0.0);
        telemetry.update();
    }

    }