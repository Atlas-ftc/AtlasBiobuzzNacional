package org.firstinspires.ftc.teamcode.Mecanismos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class MecanismosTimer {

    // ==============================
    // CONFIGURAÇÕES
    // ==============================

    public static double INTAKE_POWER = 0.7;
    public static double TRANSFER_POWER = 1.0;

    public static double SHOOTER_VELOCITY = 1180.0;
    public static double SHOOTER_TOLERANCE = 30.0;

    public static double P = 123.0;
    public static double I = 0.1;
    public static double D = 123.0;
    public static double F = 13.0;

    // Posições dos servos das flores
    public static double FLOWER_ABAIXADA = -0.1;
    public static double FLOWER_LEVANTADA = 0.45;

    // Configurações da torre
    public static double TORRE_POWER_RETORNO = 0.35;
    public static int TORRE_TOLERANCIA = 10;

    // Limites de tempo (timeouts) em segundos.
    // Se o mecanismo não chegar no estado esperado dentro desse tempo,
    // o código segue em frente em vez de esperar para sempre.
    public static double TIMEOUT_VELOCIDADE_LANCAMENTO = 1.5;
    public static double TIMEOUT_TORRE = 2.0;

    // ==============================
    // MOTORES E SERVOS
    // ==============================

    private final DcMotorEx intake;
    private final DcMotorEx transfer;
    private final DcMotorEx shooter;
    private final DcMotorEx torre;

    private final Servo Flower;
    private final Servo Flower1;

    // ==============================
    // TEMPORIZADORES
    // ==============================

    private final ElapsedTime intakeTimer = new ElapsedTime();
    private final ElapsedTime shooterTimer = new ElapsedTime();
    private final ElapsedTime lancamentoTimer = new ElapsedTime();
    private final ElapsedTime esperaVelocidadeTimer = new ElapsedTime();
    private final ElapsedTime torreTimer = new ElapsedTime();

    private double lancamentoDuration;
    private double intakeDuration;
    private double shooterDuration;

    private double shooterTargetVelocity = SHOOTER_VELOCITY;

    // ==============================
    // ESTADOS
    // ==============================

    private boolean intakeAtivo = false;
    private boolean shooterAtivo = false;
    private boolean lancamentoAtivo = false;

    private boolean intakeFinalizado = true;
    private boolean shooterFinalizado = true;
    private boolean lancamentoFinalizado = true;

    private boolean torreRetornando = false;
    private boolean aguardandoVelocidadeParaLancamento = false;

    // Guarda qual foi o último timeout que disparou (para a telemetria)
    private String ultimoTimeout = "nenhum";

    // ==============================
    // CONSTRUTORES
    // ==============================

    // Mantém compatibilidade com códigos antigos
    public MecanismosTimer(
            DcMotorEx intake,
            DcMotorEx transfer,
            DcMotorEx shooter,
            Servo flower,
            Servo flowerUm) {

        this(intake, transfer, shooter, flower, flowerUm, null);
    }

    // Construtor com a torre
    public MecanismosTimer(
            DcMotorEx intake,
            DcMotorEx transfer,
            DcMotorEx shooter,
            Servo flower,
            Servo flowerUm,
            DcMotorEx torre) {

        this.intake = intake;
        this.transfer = transfer;
        this.shooter = shooter;
        this.Flower = flower;
        this.Flower1 = flowerUm;
        this.torre = torre;

        // Configuração dos motores
        shooter.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.REVERSE);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        aplicarPIDF();

        // Configuração da torre
        if (torre != null) {

            torre.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            // Define a posição atual como zero do encoder
            torre.setMode(
                    DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );

            torre.setTargetPosition(0);

            torre.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );

            torre.setPower(0);
        }

    }

    // ==============================
    // PIDF DO SHOOTER
    // ==============================

    public void aplicarPIDF() {

        PIDFCoefficients pidf = new PIDFCoefficients(
                P, I, D, F
        );

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidf
        );
    }

    // ==============================
    // VERIFICA VELOCIDADE DO SHOOTER
    // ==============================

    public boolean shooterNaVelocidade() {

        double velocidadeAtual = Math.abs(shooter.getVelocity());
        double velocidadeAlvo = Math.abs(shooterTargetVelocity);

        return Math.abs(
                velocidadeAtual - velocidadeAlvo
        ) <= SHOOTER_TOLERANCE;
    }

    // ==============================
    // INTAKE + TRANSFER TEMPORIZADOS
    // ==============================

    public void intake(double segundos) {

        if (intakeAtivo || segundos <= 0) return;

        intakeDuration = segundos;
        intakeTimer.reset();

        intakeAtivo = true;
        intakeFinalizado = false;

        intake.setPower(INTAKE_POWER);
        transfer.setPower(-TRANSFER_POWER);
    }

    // ==============================
    // INTAKE + TRANSFER REVERSOS
    // ==============================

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
    // SHOOTER TEMPORIZADO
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

        shooterTargetVelocity = velocidade;

        shooter.setVelocity(shooterTargetVelocity);
    }

    // ==============================
    // LANÇAMENTO
    // ==============================

    public void lancamento(double segundos) {

        if (lancamentoAtivo || intakeAtivo || segundos <= 0) {
            return;
        }

        lancamentoDuration = segundos;

        lancamentoAtivo = true;
        lancamentoFinalizado = false;

        // Aguarda o shooter atingir a velocidade
        // (no máximo TIMEOUT_VELOCIDADE_LANCAMENTO segundos)
        aguardandoVelocidadeParaLancamento = true;
        esperaVelocidadeTimer.reset();
    }

    // ==============================
    // SHOOTER CONTÍNUO
    // ==============================

    public void shooterLigar() {

        shooterAtivo = false;
        shooterFinalizado = false;

        shooterTargetVelocity = SHOOTER_VELOCITY;

        shooter.setVelocity(shooterTargetVelocity);
    }

    public void shooterDesligar() {

        shooter.setVelocity(0);

        shooterAtivo = false;
        shooterFinalizado = true;
    }

    // ==============================
    // INTAKE + TRANSFER CONTÍNUOS
    // ==============================

    public void intakeContinuo() {

        if (lancamentoAtivo) return;

        intakeAtivo = false;
        intakeFinalizado = false;

        intake.setPower(INTAKE_POWER);
        transfer.setPower(-TRANSFER_POWER);
    }

    public void pararIntake() {

        intake.setPower(0);
        transfer.setPower(0);

        intakeAtivo = false;
        intakeFinalizado = true;
    }

    // ==============================
    // MECANISMO DAS FLORES
    // ==============================

    public void setFlowerDirection(int direction) {

        if (direction == 1) {

            // Abaixa as flores
            Flower.setPosition(FLOWER_ABAIXADA);
            Flower1.setPosition(FLOWER_ABAIXADA);

        } else if (direction == 0) {

            // Levanta as flores
            Flower.setPosition(FLOWER_LEVANTADA);
            Flower1.setPosition(FLOWER_LEVANTADA);
        }
    }

    public void abaixarFlor() {
        setFlowerDirection(1);
    }

    public void levantarFlor() {
        setFlowerDirection(0);
    }

    // ==============================
    // RETORNO DA TORRE AO ZERO
    // ==============================

    public void torreVoltarZero() {

        if (torre == null || torreRetornando) return;

        torre.setTargetPosition(0);

        torre.setMode(
                DcMotor.RunMode.RUN_TO_POSITION
        );

        torre.setPower(TORRE_POWER_RETORNO);

        torreRetornando = true;
        torreTimer.reset();
    }

    // Retorna true quando o retorno da torre terminou,
    // seja porque chegou no zero ou porque estourou o TIMEOUT_TORRE.
    // Use este método nos autônomos para não travar esperando a torre.
    public boolean torreFinalizada() {
        return !torreRetornando;
    }

    public boolean torreNoZero() {

        if (torre == null) return true;

        return !torreRetornando &&
                Math.abs(torre.getCurrentPosition())
                        <= TORRE_TOLERANCIA;
    }

    private void atualizarTorre() {

        if (!torreRetornando || torre == null) return;

        boolean chegouNoZero = !torre.isBusy() ||
                Math.abs(torre.getCurrentPosition())
                        <= TORRE_TOLERANCIA;

        // Timeout: a torre demorou demais (ex.: presa em um cabo)
        boolean estourouTempo = torreTimer.seconds() >= TIMEOUT_TORRE;

        if (chegouNoZero || estourouTempo) {

            if (!chegouNoZero) {
                ultimoTimeout = "torre";
            }

            torre.setPower(0);

            torre.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );

            torreRetornando = false;
        }
    }

    // ==============================
    // ATUALIZAÇÃO DOS TEMPORIZADORES
    // ==============================

    public void update() {

        // Intake + transfer temporizados
        if (intakeAtivo &&
                intakeTimer.seconds() >= intakeDuration) {

            intake.setPower(0);
            transfer.setPower(0);

            intakeAtivo = false;
            intakeFinalizado = true;
        }

        // Shooter temporizado
        if (shooterAtivo &&
                shooterTimer.seconds() >= shooterDuration) {

            shooter.setVelocity(0);

            shooterAtivo = false;
            shooterFinalizado = true;
        }

        // Lançamento temporizado
        // Aguarda o shooter atingir a velocidade antes de iniciar o lançamento.
        // Se passar de TIMEOUT_VELOCIDADE_LANCAMENTO, lança mesmo assim:
        // um lançamento um pouco abaixo da velocidade ainda pode pontuar,
        // ficar parado esperando nunca pontua.
        if (lancamentoAtivo && aguardandoVelocidadeParaLancamento) {

            boolean naVelocidade = shooterNaVelocidade();
            boolean estourouTempo = esperaVelocidadeTimer.seconds()
                    >= TIMEOUT_VELOCIDADE_LANCAMENTO;

            if (naVelocidade || estourouTempo) {

                if (!naVelocidade) {
                    ultimoTimeout = "shooter";
                }

                aguardandoVelocidadeParaLancamento = false;

                intake.setPower(0.5);
                transfer.setPower(0.3);

                lancamentoTimer.reset();
            }
        }

// Finaliza o lançamento depois do tempo configurado
        if (lancamentoAtivo &&
                !aguardandoVelocidadeParaLancamento &&
                lancamentoTimer.seconds() >= lancamentoDuration) {

            intake.setPower(0);
            transfer.setPower(0);

            lancamentoAtivo = false;
            lancamentoFinalizado = true;
        }

        // Atualiza o retorno da torre
        atualizarTorre();
    }

    // ==============================
    // ESTADOS DOS MECANISMOS
    // ==============================

    public boolean intakeFinalizado() {
        return intakeFinalizado;
    }

    public boolean lancamentoFinalizado() {
        return lancamentoFinalizado;
    }

    public boolean shooterFinalizado() {
        return shooterFinalizado;
    }

    // ==============================
    // TIMEOUTS (TELEMETRIA)
    // ==============================

    // Nome do último timeout que disparou ("nenhum" se nenhum disparou)
    public String ultimoTimeout() {
        return ultimoTimeout;
    }

    // Permite que os autônomos registrem timeouts de paths e esperas
    public void registrarTimeout(String nome) {
        ultimoTimeout = nome;
    }

    // ==============================
    // PARAR TODOS OS MECANISMOS
    // ==============================

    public void pararTudo() {

        intake.setPower(0);
        transfer.setPower(0);
        shooter.setVelocity(0);

        intakeAtivo = false;
        shooterAtivo = false;
        lancamentoAtivo = false;

        intakeFinalizado = true;
        shooterFinalizado = true;
        lancamentoFinalizado = true;

        if (torre != null) {
            torre.setPower(0);
            torreRetornando = false;
        }
    }
}
