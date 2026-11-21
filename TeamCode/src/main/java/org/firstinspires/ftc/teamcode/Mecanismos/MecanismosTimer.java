
package org.firstinspires.ftc.teamcode.Mecanismos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class MecanismosTimer {


    public static double INTAKE_POWER = 0.9;
    public static double TRANSFER_POWER = 1.0;

    public static double SHOOTER_VELOCITY = 1210;

    public static double P = 121.0;
    public static double I = 0.1;
    public static double D = 123.0;
    public static double F = 15.0;


    private final DcMotorEx intake;
    private final DcMotorEx transfer;
    private final DcMotorEx shooter;

    private final ElapsedTime intakeTimer = new ElapsedTime();
    private final ElapsedTime shooterTimer = new ElapsedTime();

    private double intakeDuration;
    private double shooterDuration;

    private boolean intakeAtivo = false;
    private boolean shooterAtivo = false;

    private boolean intakeFinalizado = true;
    private boolean shooterFinalizado = true;

    public MecanismosTimer(
            DcMotorEx intake,
            DcMotorEx transfer,
            DcMotorEx shooter) {

        this.intake = intake;
        this.transfer = transfer;
        this.shooter = shooter;

        // Configuração dos motores
        shooter.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.REVERSE);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        aplicarPIDF();
    }

    public void aplicarPIDF() {

        PIDFCoefficients pidf = new PIDFCoefficients(
                P, I, D, F
        );

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidf
        );
    }

    public void intake(double segundos) {

        if (intakeAtivo || segundos <= 0) return;

        intakeDuration = segundos;
        intakeTimer.reset();

        intakeAtivo = true;
        intakeFinalizado = false;

        // Os dois motores trabalham juntos
        intake.setPower(INTAKE_POWER);
        transfer.setPower(TRANSFER_POWER);
    }

    // Reversão conjunta
    public void intakeReverso(double segundos) {

        if (intakeAtivo || segundos <= 0) return;

        intakeDuration = segundos;
        intakeTimer.reset();

        intakeAtivo = true;
        intakeFinalizado = false;

        intake.setPower(-INTAKE_POWER);
        transfer.setPower(-TRANSFER_POWER);
    }

    // ==============================
    // SHOOTER
    // ==============================

    public void shooter(double segundos) {
        shooter(segundos, SHOOTER_VELOCITY);
    }

    public void shooter(double segundos, double velocidade) {

        if (shooterAtivo || segundos <= 0) return;

        shooterDuration = segundos;
        shooterTimer.reset();

        shooterAtivo = true;
        shooterFinalizado = false;

        shooter.setVelocity(velocidade);
        intake.setPower(0.7);
        transfer.setPower(1);
    }


    public void update() {

        // Controle do intake + transfer
        if (intakeAtivo && intakeTimer.seconds() >= intakeDuration) {

            intake.setPower(0);
            transfer.setPower(0);

            intakeAtivo = false;
            intakeFinalizado = true;
        }

        // Controle do shooter
        if (shooterAtivo && shooterTimer.seconds() >= shooterDuration) {

            shooter.setVelocity(0);

            shooterAtivo = false;
            shooterFinalizado = true;
        }
    }

    public boolean intakeFinalizado() {
        return intakeFinalizado;
    }

    public boolean shooterFinalizado() {
        return shooterFinalizado;
    }

    public void pararTudo() {

        intake.setPower(0);
        transfer.setPower(0);
        shooter.setVelocity(0);

        intakeAtivo = false;
        shooterAtivo = false;

        intakeFinalizado = true;
        shooterFinalizado = true;
    }
}
