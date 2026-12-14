package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Subsistemas.ShooterControlado;

import java.io.File;
import java.io.FileWriter;
import java.util.List;
import java.util.Locale;

/*
 * TESTE DE CONTROLE DO SHOOTER - compara 3 controladores com bolas reais
 *
 *   Modo 0: PIDF do hub (o que o TeleOp usa hoje: setVelocity)
 *   Modo 1: Feedforward + P manual
 *   Modo 2: Feedforward + LQR (ganho K calculado a partir do modelo)
 *   Modo 3: ShooterControlado (FF + LQR + integral lenta + bateria + falha do encoder)
 *           - a classe que vai para o codigo de competicao. Parametros no
 *           Dashboard em "ShooterControlado".
 *
 * Os modos 1 e 2 usam compensacao de bateria. Os parametros vem do
 * IdentificacaoShooter (08/12/2026): kS = 0.115, kV = 0.0004156, tau = 0.786 s.
 *
 * CONTROLES (gamepad1):
 *   A (segurar)      = shooter ligado
 *   DPAD esq/dir     = troca o modo (0, 1, 2, 3)
 *   DPAD cima/baixo  = alvo +50 / -50 ticks/s
 *   X                = intake + transfer (alimentar, sempre)
 *   RB (segurar)     = alimentar SO quando o shooter estiver PRONTO
 *   B                = intake + transfer ao contrario (desengasgar)
 *   Y                = zerar as estatisticas
 *
 *   gamepad2 A       = marcar ACERTO do ultimo disparo
 *   gamepad2 B       = marcar ERRO do ultimo disparo
 *
 * COMO TESTAR:
 *   - Abra o FTC Dashboard (192.168.43.1:8080/dash) e faca um grafico com
 *     "alvo" e "velocidade". Todos os parametros @Config podem ser mudados ao vivo.
 *   - Em cada modo, dispare pelo menos 10 bolas. A tela mostra, por modo,
 *     a queda media de velocidade por disparo e o tempo medio de recuperacao.
 *   - Log completo: /sdcard/FIRST/teste_shooter_AAAAMMDD_HHMMSS.csv (um arquivo por execucao).
 */
@Config
@TeleOp(name = "TesteShooterControle", group = "Testes")
public class TesteShooterControle extends LinearOpMode {

    // ---------- modelo medido (IdentificacaoShooter) ----------
    public static double KS = 0.115;
    public static double KV = 0.0004156;
    public static double TAU = 0.786;

    // ---------- alvo ----------
    public static double ALVO = 1150;

    // ---------- modo 0: PIDF do hub (valores atuais do TeleOp) ----------
    public static double HUB_P = 121, HUB_I = 0.1, HUB_D = 123, HUB_F = 15;

    // ---------- modo 1: FF + P manual ----------
    public static double KP_MANUAL = 0.003;

    // ---------- modo 2: FF + LQR (regra de Bryson) ----------
    public static double LQR_TOL_ERRO = 60;     // ticks/s tolerados (ruido do encoder ~20)
    public static double LQR_TOL_POT = 0.3;     // potencia de correcao aceitavel
    public static double LQR_DT = 0.011;        // tempo do loop usado no calculo (s)

    // ---------- filtro da velocidade (1.0 = sem filtro) ----------
    public static double FILTRO_ALFA = 1.0;

    // ---------- "pronto para disparar" ----------
    public static double PRONTO_TOL = 40;       // ticks/s
    public static double PRONTO_TEMPO = 0.10;   // s seguidos dentro da tolerancia
    public static double DISPARO_QUEDA = 0.05;  // queda de 5% = bola disparada (as quedas reais foram de 60-100 ticks/s)

    public static double INTAKE_POT = 0.7;

    private static final String[] NOMES = {"0 PIDF hub", "1 FF + P", "2 FF + LQR", "3 ShooterControlado"};
    private static final int N_MODOS = NOMES.length;

    private DcMotorEx shooter, intake, transfer;
    private VoltageSensor bateria;
    private ShooterControlado controlado;   // modo 3
    private FileWriter csv;

    private int modo = 2;
    private double K = 0;
    private double tolCalc = -1, potCalc = -1, dtCalc = -1, tauCalc = -1, kvCalc = -1;
    private double hubCalcP = -1, hubCalcI = -1, hubCalcD = -1, hubCalcF = -1;

    // estatisticas por modo
    private final int[] nDisparos = new int[N_MODOS];
    private final double[] somaQueda = new double[N_MODOS];
    private final double[] somaRecup = new double[N_MODOS];
    private final int[] nRecup = new int[N_MODOS];
    private final int[] acertos = new int[N_MODOS];
    private final int[] erros = new int[N_MODOS];

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bateria = hardwareMap.voltageSensor.iterator().next();

        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeInInit()) {
            telemetry.addLine("TESTE DE CONTROLE DO SHOOTER");
            telemetry.addLine("A = ligar | DPAD esq/dir = modo | X/RB = alimentar");
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());
            telemetry.update();
        }
        if (isStopRequested()) return;

        abrirCsv();
        aplicarModoNoMotor();

        ElapsedTime relogio = new ElapsedTime();
        ElapsedTime crono = new ElapsedTime();
        ElapsedTime tempoDentro = new ElapsedTime();

        boolean prevEsq = false, prevDir = false, prevCima = false, prevBaixo = false;
        boolean prevAcerto = false, prevErro = false;
        int marcacao = 0;   // 1 = acerto, -1 = erro (so no ciclo em que foi marcado)
        double vFilt = 0;
        boolean pronto = false;
        boolean emRecuperacao = false;
        double tDisparo = 0, vMin = 0, tUltimoPronto = -10;
        double ultQueda = 0, ultRecup = 0;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double dt = crono.seconds();
            crono.reset();
            double agora = relogio.seconds();

            // ---------------- botoes ----------------
            if (gamepad1.dpad_right && !prevDir) { modo = (modo + 1) % N_MODOS; aplicarModoNoMotor(); }
            if (gamepad1.dpad_left && !prevEsq) { modo = (modo + N_MODOS - 1) % N_MODOS; aplicarModoNoMotor(); }
            if (gamepad1.dpad_up && !prevCima) ALVO += 50;
            if (gamepad1.dpad_down && !prevBaixo) ALVO = Math.max(0, ALVO - 50);
            prevDir = gamepad1.dpad_right; prevEsq = gamepad1.dpad_left;
            prevCima = gamepad1.dpad_up; prevBaixo = gamepad1.dpad_down;
            if (gamepad1.y) {
                for (int i = 0; i < N_MODOS; i++) {
                    nDisparos[i] = 0; somaQueda[i] = 0; somaRecup[i] = 0; nRecup[i] = 0;
                    acertos[i] = 0; erros[i] = 0;
                }
            }
            marcacao = 0;
            if (gamepad2.a && !prevAcerto) { acertos[modo]++; marcacao = 1; }
            if (gamepad2.b && !prevErro) { erros[modo]++; marcacao = -1; }
            prevAcerto = gamepad2.a; prevErro = gamepad2.b;

            // ---------------- medidas ----------------
            double vBat = bateria.getVoltage();
            double v = shooter.getVelocity();
            vFilt = FILTRO_ALFA * v + (1 - FILTRO_ALFA) * vFilt;

            boolean ligado = gamepad1.a;
            double alvo = ligado ? ALVO : 0;
            double erro = alvo - vFilt;

            // ---------------- controle ----------------
            double ff = 0, fb = 0, potencia = Double.NaN;
            if (modo == 0) {
                atualizarPidfHub();
                shooter.setVelocity(alvo);
            } else if (modo == 3) {
                controlado.setAlvo(alvo);
                controlado.update();
                potencia = controlado.getPotencia();
                if (ligado) {
                    ff = ShooterControlado.KS + ShooterControlado.KV * alvo;
                    fb = potencia * controlado.getTensao() / 12.0 - ff;   // LQR + integral
                }
            } else {
                if (ligado) {
                    ff = KS + KV * alvo;
                    if (modo == 1) {
                        fb = KP_MANUAL * erro;
                    } else {
                        atualizarGanhoLqr();
                        fb = K * erro;
                    }
                    potencia = Range.clip((ff + fb) * 12.0 / vBat, 0, 1);
                } else {
                    potencia = 0;   // solta a roda (FLOAT), sem frear o flywheel
                }
                shooter.setPower(potencia);
            }

            // ---------------- pronto para disparar ----------------
            if (!ligado || Math.abs(erro) > PRONTO_TOL) tempoDentro.reset();
            pronto = ligado && tempoDentro.seconds() >= PRONTO_TEMPO;
            if (pronto) tUltimoPronto = agora;

            // ---------------- deteccao de disparo e recuperacao ----------------
            // Disparo = estava PRONTO ha pouco (0,3 s) e a velocidade caiu mais que DISPARO_QUEDA.
            if (ligado && !emRecuperacao && v < ALVO * (1 - DISPARO_QUEDA) && agora - tUltimoPronto < 0.3) {
                emRecuperacao = true;
                tDisparo = agora;
                vMin = v;
                nDisparos[modo]++;
            }
            if (emRecuperacao) {
                vMin = Math.min(vMin, v);
                if (Math.abs(ALVO - v) <= PRONTO_TOL) {
                    emRecuperacao = false;
                    ultQueda = ALVO - vMin;
                    ultRecup = agora - tDisparo;
                    somaQueda[modo] += ultQueda;
                    somaRecup[modo] += ultRecup;
                    nRecup[modo]++;
                } else if (!ligado || agora - tDisparo > 3.0) {
                    emRecuperacao = false;   // nao recuperou em 3 s: descarta
                }
            }

            // ---------------- alimentacao ----------------
            if (gamepad1.b) {
                intake.setPower(0.9);
                transfer.setPower(-1);
            } else if (gamepad1.x || (gamepad1.right_bumper && pronto)) {
                intake.setPower(INTAKE_POT);
                transfer.setPower(1);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }

            // ---------------- registro ----------------
            if (csv != null) {
                try {
                    csv.write(String.format(Locale.US, "%.4f,%d,%.0f,%.1f,%.1f,%.4f,%.4f,%.4f,%.3f,%d,%d,%d\n",
                            agora, modo, alvo, v, vFilt, ff, fb, potencia, vBat, pronto ? 1 : 0,
                            (gamepad1.x || gamepad1.right_bumper) ? 1 : 0, marcacao));
                } catch (Exception ignored) { }
            }

            TelemetryPacket p = new TelemetryPacket();
            p.put("alvo", alvo);
            p.put("velocidade", v);
            p.put("velocidade filtrada", vFilt);
            p.put("erro", erro);
            p.put("potencia", Double.isNaN(potencia) ? 0 : potencia);
            p.put("feedforward", ff);
            p.put("feedback", fb);
            p.put("pronto", pronto ? 1 : 0);
            p.put("bateria", vBat);
            p.put("modo", modo);
            dashboard.sendTelemetryPacket(p);

            telemetry.addData("MODO", NOMES[modo]);
            telemetry.addData("Alvo / velocidade", "%.0f / %.0f ticks/s", alvo, v);
            telemetry.addData("PRONTO", pronto ? "SIM" : "nao");
            if (modo != 0) {
                telemetry.addData("FF / FB / potencia", "%.3f / %.3f / %.3f", ff, fb, potencia);
            }
            if (modo == 2) telemetry.addData("K do LQR", "%.5f (tol %.0f)", K, LQR_TOL_ERRO);
            if (modo == 3) {
                telemetry.addData("Integral lenta", "%.4f", controlado.getIntegral());
                telemetry.addData("Encoder falhou", controlado.encoderFalhou());
            }
            telemetry.addData("Ultimo disparo", "queda %.0f ticks/s, recuperou em %.2f s", ultQueda, ultRecup);
            telemetry.addData("ALVO (igual em todos os modos!)", "%.0f ticks/s", ALVO);
            telemetry.addLine("--- por modo: queda | recuperacao | disparos | acertos ---");
            for (int i = 0; i < N_MODOS; i++) {
                telemetry.addData(NOMES[i], "%s | %s | %d | %d/%d",
                        nRecup[i] > 0 ? String.format(Locale.US, "%.0f", somaQueda[i] / nRecup[i]) : "-",
                        nRecup[i] > 0 ? String.format(Locale.US, "%.2f s", somaRecup[i] / nRecup[i]) : "-",
                        nDisparos[i], acertos[i], acertos[i] + erros[i]);
            }
            telemetry.addData("Loop (ms) / bateria (V)", "%.1f / %.2f", dt * 1000, vBat);
            telemetry.update();
        }

        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        try { if (csv != null) csv.close(); } catch (Exception ignored) { }
    }

    /** Modo 0 usa o PID do hub; modos 1 e 2 controlam a potencia diretamente. */
    private void aplicarModoNoMotor() {
        if (modo == 0) {
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            hubCalcP = -1;   // forca reenviar o PIDF
            atualizarPidfHub();
        } else if (modo == 3) {
            // Novo a cada entrada no modo 3 (o construtor configura o motor)
            controlado = new ShooterControlado(shooter, bateria);
        } else {
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Envia o PIDF ao hub so quando os valores mudam (nao a cada ciclo). */
    private void atualizarPidfHub() {
        if (HUB_P == hubCalcP && HUB_I == hubCalcI && HUB_D == hubCalcD && HUB_F == hubCalcF) return;
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(HUB_P, HUB_I, HUB_D, HUB_F));
        hubCalcP = HUB_P; hubCalcI = HUB_I; hubCalcD = HUB_D; hubCalcF = HUB_F;
    }

    /** Recalcula o K do LQR so quando algum parametro mudou no Dashboard. */
    private void atualizarGanhoLqr() {
        if (LQR_TOL_ERRO == tolCalc && LQR_TOL_POT == potCalc && LQR_DT == dtCalc
                && TAU == tauCalc && KV == kvCalc) return;
        double a = Math.exp(-LQR_DT / TAU);
        double b = (1 - a) / KV;
        double q = 1.0 / (LQR_TOL_ERRO * LQR_TOL_ERRO);
        double r = 1.0 / (LQR_TOL_POT * LQR_TOL_POT);
        double P = q;
        for (int i = 0; i < 2000; i++) {
            P = q + a * a * P - (a * b * P) * (a * b * P) / (r + b * b * P);
        }
        K = a * b * P / (r + b * b * P);
        tolCalc = LQR_TOL_ERRO; potCalc = LQR_TOL_POT; dtCalc = LQR_DT; tauCalc = TAU; kvCalc = KV;
    }

    private void abrirCsv() {
        try {
            // Um arquivo NOVO por execucao (antes, cada execucao apagava a anterior).
            String nome = "teste_shooter_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US)
                    .format(new java.util.Date()) + ".csv";
            csv = new FileWriter(new File(AppUtil.ROOT_FOLDER, nome), false);
            csv.write("t_s,modo,alvo,velocidade,vel_filtrada,ff,fb,potencia,tensao_V,pronto,alimentando,marcacao\n");
        } catch (Exception e) {
            csv = null;
        }
    }
}
