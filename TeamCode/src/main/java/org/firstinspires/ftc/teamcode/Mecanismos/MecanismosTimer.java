package org.firstinspires.ftc.teamcode.Mecanismos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Subsistemas.ShooterControlado;

@Config
public class MecanismosTimer {

    // ==============================
    // CONFIGURAÇÕES
    // ==============================

    public static double INTAKE_POWER = 0.7;
    public static double TRANSFER_POWER = 1.0;

    // 1150 em todos os lançamentos (antes 1180); posições do autônomo ainda sem dados
    public static double SHOOTER_VELOCITY = 1150.0;
    public static double SHOOTER_TOLERANCE = 30.0;

    public static double P = 123.0;
    public static double I = 0.1;
    public static double D = 123.0;
    public static double F = 13.0;

    // Proteção contra falha do encoder do shooter.
    // Modelo medido com o IdentificacaoShooter (08-09/12/2026),
    // potência equivalente a 12 V:  potência = kS + kV * velocidade
    public static double SHOOTER_KS = 0.115;
    public static double SHOOTER_KV = 0.0004156;
    // Constante de tempo da roda (s): em 3 * tau ela chega a ~95% da velocidade
    public static double SHOOTER_TAU = 0.786;
    // Se o shooter está ligado há ENCODER_TEMPO_DETECCAO segundos e o encoder
    // ainda lê menos que ENCODER_VELOCIDADE_MINIMA, concluímos que o encoder falhou.
    // (Com a roda funcionando, em 0,5 s ela já passa de ~500 ticks/s.)
    public static double ENCODER_TEMPO_DETECCAO = 0.5;
    public static double ENCODER_VELOCIDADE_MINIMA = 40.0;

    // Controle novo do shooter (FF + LQR + integral lenta + bateria).
    // DESLIGADO até ser testado no robô (TesteShooterControle, modo 3).
    // Mude no Dashboard ANTES de dar INIT no autônomo: a escolha é feita no init.
    // Os ganhos ficam no Dashboard em "ShooterControlado".
    public static boolean USAR_SHOOTER_CONTROLADO = false;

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

    // Proteção contra falha do encoder do shooter
    private VoltageSensor sensorTensao = null;
    private final ElapsedTime shooterLigadoTimer = new ElapsedTime();
    private boolean shooterLigado = false;
    private boolean encoderShooterFalhou = false;
    private double potenciaSemEncoder = 0;
    private int ciclosDesdeLeituraTensao = 0;

    // Controle novo (null = usando o PIDF do hub)
    private ShooterControlado controlado = null;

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
    // PROTEÇÃO CONTRA FALHA DO ENCODER DO SHOOTER
    // ==============================
    //
    // POR QUE ISSO EXISTE:
    // O setVelocity() usa o encoder para medir a roda. Se o encoder falhar
    // (cabo solto, por exemplo), a leitura fica em 0. O controle do hub acha
    // que a roda está parada e aplica potência MÁXIMA (~2130 ticks/s), muito
    // acima da faixa boa de acerto. E o shooterNaVelocidade() nunca fica true.
    //
    // O QUE FAZEMOS:
    // Se o shooter está ligado há 0,5 s e o encoder ainda lê ~0, o encoder
    // falhou. Aí trocamos para potência direta, calculada pelo modelo medido:
    //     potência = (kS + kV * velocidade) * 12 V / tensão da bateria
    // É menos preciso que com encoder (o modelo muda ~12% de um dia para o
    // outro), mas fica perto da faixa boa em vez de ir para a potência máxima.

    // Passe o sensor de tensão para compensar a bateria no modo sem encoder.
    // Sem ele, o cálculo usa 12 V.
    public void setSensorTensao(VoltageSensor sensor) {
        this.sensorTensao = sensor;

        // O ShooterControlado precisa do sensor de tensão, por isso nasce aqui
        if (USAR_SHOOTER_CONTROLADO && controlado == null) {
            controlado = new ShooterControlado(shooter, sensor);
        }
    }

    // true se o shooter está usando o ShooterControlado
    public boolean usandoShooterControlado() {
        return controlado != null;
    }

    // true se o encoder do shooter falhou e estamos usando potência direta
    public boolean encoderShooterFalhou() {
        if (controlado != null) return controlado.encoderFalhou();
        return encoderShooterFalhou;
    }

    // Único lugar que manda velocidade para o shooter.
    // Escolhe entre setVelocity (encoder ok) e potência direta (encoder falhou).
    private void comandarShooter(double velocidade) {

        shooterTargetVelocity = velocidade;

        // Controle novo: ele cuida de tudo (inclusive da falha do encoder)
        if (controlado != null) {
            controlado.setAlvo(velocidade);

            // Desligar vale na hora (o pararTudo() roda depois do loop,
            // quando o update() não é mais chamado)
            if (velocidade == 0) controlado.update();
            return;
        }

        boolean ligar = velocidade != 0;

        // Começou a acelerar agora: zera o cronômetro
        if (ligar && !shooterLigado) {
            shooterLigadoTimer.reset();
        }

        shooterLigado = ligar;

        if (encoderShooterFalhou) {
            aplicarPotenciaSemEncoder(true);
        } else {
            shooter.setVelocity(velocidade);
        }
    }

    private double lerTensao() {

        if (sensorTensao == null) return 12.0;

        double tensao = sensorTensao.getVoltage();

        // Leitura inválida: usa o valor nominal
        return tensao > 6.0 ? tensao : 12.0;
    }

    // "forcar" = envia o comando mesmo que a potência quase não tenha mudado.
    // Assim não mandamos comandos repetidos ao hub a cada ciclo.
    private void aplicarPotenciaSemEncoder(boolean forcar) {

        double potencia = 0;

        if (shooterLigado) {
            double velocidade = Math.abs(shooterTargetVelocity);

            potencia = (SHOOTER_KS + SHOOTER_KV * velocidade)
                    * 12.0 / lerTensao();

            potencia = Math.min(potencia, 1.0)
                    * Math.signum(shooterTargetVelocity);
        }

        if (forcar || Math.abs(potencia - potenciaSemEncoder) > 0.01) {
            shooter.setPower(potencia);
            potenciaSemEncoder = potencia;
        }
    }

    // Chamado a cada ciclo pelo update()
    private void atualizarShooterSemEncoder() {

        if (!encoderShooterFalhou) {

            // Detecta a falha: ligado há tempo suficiente e leitura ~0
            if (shooterLigado &&
                    shooterLigadoTimer.seconds() >= ENCODER_TEMPO_DETECCAO &&
                    Math.abs(shooter.getVelocity()) < ENCODER_VELOCIDADE_MINIMA) {

                encoderShooterFalhou = true;

                // Sem encoder: potência direta, sem o controle de velocidade do hub
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                // Recomeça a contar o tempo de aceleração no modo novo
                shooterLigadoTimer.reset();
                ciclosDesdeLeituraTensao = 0;

                aplicarPotenciaSemEncoder(true);
            }
            return;
        }

        // Já sem encoder: corrige pela bateria a cada ~10 ciclos
        if (shooterLigado && ++ciclosDesdeLeituraTensao >= 10) {
            ciclosDesdeLeituraTensao = 0;
            aplicarPotenciaSemEncoder(false);
        }
    }

    // ==============================
    // VERIFICA VELOCIDADE DO SHOOTER
    // ==============================

    public boolean shooterNaVelocidade() {

        if (controlado != null) {
            return controlado.pronto();
        }

        // Sem encoder não dá para medir a roda: consideramos que ela está
        // pronta depois de 3 constantes de tempo (~95% da velocidade)
        if (encoderShooterFalhou) {
            return shooterLigado &&
                    shooterLigadoTimer.seconds() >= 3 * SHOOTER_TAU;
        }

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

        comandarShooter(velocidade);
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

        comandarShooter(SHOOTER_VELOCITY);
    }

    public void shooterDesligar() {

        comandarShooter(0);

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

        // Detecta falha do encoder do shooter / corrige pela bateria
        if (controlado != null) {
            controlado.update();
        } else {
            atualizarShooterSemEncoder();
        }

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

            comandarShooter(0);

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
        comandarShooter(0);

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
