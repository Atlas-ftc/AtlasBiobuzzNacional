package org.firstinspires.ftc.teamcode.Subsistemas;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * CONTROLE DO SHOOTER: feedforward + LQR + integral lenta + compensação de bateria.
 *
 * potência = (feedforward + LQR + integral) * 12 V / tensão da bateria
 *
 *  - FEEDFORWARD (kS + kV * alvo): a potência que o MODELO diz ser necessária
 *    para manter a roda no alvo. Faz quase todo o trabalho.
 *  - LQR (K * erro): corrige rápido quando uma bola tira velocidade da roda.
 *    O ganho K é calculado pela regra de Bryson a partir do modelo
 *    (mesmo cálculo do modo 2 do TesteShooterControle).
 *  - INTEGRAL LENTA: o modelo muda de um dia para o outro (em 09/12 a roda
 *    precisou ~12% menos potência). Sem integral isso vira um erro fixo de
 *    ~15 ticks/s. A integral aprende essa diferença devagar (~3 s) e só
 *    quando o erro é pequeno, para não "aprender" a queda de cada bola.
 *  - BATERIA: o modelo foi medido a 12 V; com 13 V a mesma potência gira mais.
 *
 * Também detecta falha do encoder: se a leitura fica em ~0 com o shooter
 * ligado, usa só o feedforward (sem LQR), em vez de ir para a potência máxima.
 *
 * Uso:
 *   ShooterControlado sc = new ShooterControlado(shooterMotor, bateria);
 *   sc.setAlvo(1150);    // ticks/s (0 = desligado)
 *   sc.update();         // em TODO ciclo do loop
 *   if (sc.pronto()) ... // dentro da tolerância por um tempinho
 *
 * O motor já deve estar com a direção configurada (REVERSE) antes.
 */
@Config
public class ShooterControlado {

    // ---------- modelo medido (IdentificacaoShooter, 08-09/12/2026) ----------
    public static double KS = 0.115;
    public static double KV = 0.0004156;
    public static double TAU = 0.786;

    // ---------- LQR (regra de Bryson) ----------
    public static double LQR_TOL_ERRO = 60;   // ticks/s tolerados
    public static double LQR_TOL_POT = 0.3;   // potência de correção aceitável
    public static double LQR_DT = 0.011;      // tempo do loop usado no cálculo (s)

    // ---------- integral lenta ----------
    // Constante de tempo da integral ≈ (KV + K) / KI ≈ 0,00465 / 0,0015 ≈ 3 s
    public static double KI = 0.0015;
    public static double INTEGRAL_MAX = 0.15;    // limite (potência)
    public static double INTEGRAL_FAIXA = 50;    // só integra com |erro| < 50 ticks/s

    // ---------- "pronto para disparar" ----------
    public static double PRONTO_TOL = 40;        // ticks/s (resolução do encoder = 20)
    public static double PRONTO_TEMPO = 0.10;    // s seguidos dentro da tolerância

    // ---------- bateria ----------
    public static int CICLOS_TENSAO = 10;        // lê a tensão a cada N ciclos

    // ---------- falha do encoder ----------
    public static double ENCODER_TEMPO_DETECCAO = 0.5;
    public static double ENCODER_VELOCIDADE_MINIMA = 40;

    private final DcMotorEx motor;
    private final VoltageSensor bateria;

    private final ElapsedTime relogio = new ElapsedTime();
    private final ElapsedTime ligadoTimer = new ElapsedTime();
    private final ElapsedTime dentroTimer = new ElapsedTime();

    private double alvo = 0;
    private boolean ligado = false;

    private double velocidade = 0;
    private double erro = 0;
    private double integral = 0;
    private double potencia = 0;
    private double potenciaEnviada = Double.NaN;

    private double tensao = 12.0;
    private int ciclosTensao = 0;

    private boolean encoderFalhou = false;

    // Ganho do LQR e os parâmetros com que foi calculado
    private double K = 0;
    private double calcTol = -1, calcPot = -1, calcDt = -1, calcTau = -1, calcKv = -1;

    public ShooterControlado(DcMotorEx motor, VoltageSensor bateria) {
        this.motor = motor;
        this.bateria = bateria;

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Nós controlamos a potência; o encoder continua sendo lido normalmente.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lerTensao();
    }

    /** Velocidade desejada em ticks/s. 0 (ou negativo) desliga. */
    public void setAlvo(double ticksPorSegundo) {

        double novo = Math.max(0, ticksPorSegundo);
        boolean ligar = novo > 0;

        if (ligar && !ligado) {
            ligadoTimer.reset();
            dentroTimer.reset();
        }

        alvo = novo;
        ligado = ligar;
    }

    /** Chame em todo ciclo do loop. */
    public void update() {

        double dt = Range.clip(relogio.seconds(), 0.001, 0.1);
        relogio.reset();

        if (++ciclosTensao >= CICLOS_TENSAO) {
            ciclosTensao = 0;
            lerTensao();
        }

        velocidade = motor.getVelocity();
        erro = alvo - velocidade;

        if (!ligado) {
            // Solta a roda (FLOAT). A integral é mantida: ela representa
            // a correção do modelo e continua valendo quando ligar de novo.
            enviar(0);
            dentroTimer.reset();
            return;
        }

        detectarFalhaEncoder();

        double ff = KS + KV * alvo;
        double fb = 0;

        if (!encoderFalhou) {

            atualizarGanhoLqr();
            fb = K * erro;

            if (Math.abs(erro) < INTEGRAL_FAIXA) {
                integral = Range.clip(integral + KI * erro * dt,
                        -INTEGRAL_MAX, INTEGRAL_MAX);
            }
        }

        potencia = Range.clip((ff + fb + integral) * 12.0 / tensao, 0, 1);
        enviar(potencia);

        if (encoderFalhou || Math.abs(erro) > PRONTO_TOL) {
            dentroTimer.reset();
        }
    }

    /** true quando a roda está no alvo (ou, sem encoder, depois de 3 * tau). */
    public boolean pronto() {

        if (!ligado) return false;

        if (encoderFalhou) {
            return ligadoTimer.seconds() >= 3 * TAU;
        }

        return dentroTimer.seconds() >= PRONTO_TEMPO;
    }

    public double getAlvo() { return alvo; }
    public double getVelocidade() { return velocidade; }
    public double getErro() { return erro; }
    public double getIntegral() { return integral; }
    public double getPotencia() { return potencia; }
    public double getTensao() { return tensao; }
    public double getK() { return K; }
    public boolean encoderFalhou() { return encoderFalhou; }

    // ------------------------------------------------------------------

    private void detectarFalhaEncoder() {

        if (encoderFalhou) return;

        if (ligadoTimer.seconds() >= ENCODER_TEMPO_DETECCAO
                && Math.abs(velocidade) < ENCODER_VELOCIDADE_MINIMA) {

            encoderFalhou = true;

            // Recomeça a contar o tempo de aceleração para o pronto()
            ligadoTimer.reset();
        }
    }

    private void lerTensao() {
        double v = bateria != null ? bateria.getVoltage() : 12.0;
        tensao = v > 6.0 ? v : 12.0;   // leitura inválida: usa 12 V
    }

    /** Não reenvia a mesma potência ao hub. */
    private void enviar(double p) {
        if (Double.isNaN(potenciaEnviada) || Math.abs(p - potenciaEnviada) > 0.001) {
            motor.setPower(p);
            potenciaEnviada = p;
        }
    }

    /** Recalcula o K do LQR só quando algum parâmetro mudou no Dashboard. */
    private void atualizarGanhoLqr() {

        if (LQR_TOL_ERRO == calcTol && LQR_TOL_POT == calcPot && LQR_DT == calcDt
                && TAU == calcTau && KV == calcKv) return;

        double a = Math.exp(-LQR_DT / TAU);
        double b = (1 - a) / KV;
        double q = 1.0 / (LQR_TOL_ERRO * LQR_TOL_ERRO);
        double r = 1.0 / (LQR_TOL_POT * LQR_TOL_POT);

        double P = q;
        for (int i = 0; i < 2000; i++) {
            P = q + a * a * P - (a * b * P) * (a * b * P) / (r + b * b * P);
        }

        K = a * b * P / (r + b * b * P);

        calcTol = LQR_TOL_ERRO; calcPot = LQR_TOL_POT; calcDt = LQR_DT;
        calcTau = TAU; calcKv = KV;
    }
}
