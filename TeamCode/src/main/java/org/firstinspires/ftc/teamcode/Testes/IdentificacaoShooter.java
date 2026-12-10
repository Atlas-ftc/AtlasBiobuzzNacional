package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * IDENTIFICACAO DO SHOOTER (System Identification)
 *
 * Mede automaticamente o modelo do shooter:
 *     potencia(12 V) = kS + kV * velocidade + kA * aceleracao
 * e calcula o ganho K do LQR a partir dele.
 *
 * ANTES DE RODAR:
 *  - Bateria CARREGADA (> 12,8 V).
 *  - Shooter SEM BOLAS e livre para girar. Ninguem com a mao perto da roda.
 *  - Robo parado (pode estar sobre um suporte).
 *
 * COMO USAR:
 *  1. INIT -> START. O teste comeca sozinho e leva ~45 s.
 *  2. B = ABORTAR a qualquer momento (o motor desliga).
 *  3. No fim, os resultados aparecem na tela. Tire FOTO da tela.
 *  4. Os dados completos ficam no Control Hub:
 *       /sdcard/FIRST/identificacao_shooter.csv        (todas as amostras)
 *       /sdcard/FIRST/identificacao_shooter_resultado.txt
 *     Mande esses arquivos para o Claude conferir o ajuste.
 *
 * AS 3 FASES:
 *  Fase 1 - RAMPA:   sobe a potencia devagar ate a roda comecar a girar -> kS (atrito estatico)
 *  Fase 2 - DEGRAUS: potencias fixas 0,2 ... 0,9; mede a velocidade estavel
 *                    -> regressao linear: inclinacao = kV, intercepto = kS
 *  Fase 3 - PARTIDA: degrau de 0 -> 0,6 a partir do repouso; tempo ate 63% = tau -> kA = tau * kV
 *
 * Toda potencia e convertida para "potencia equivalente a 12 V" (potencia * tensao / 12),
 * para o resultado nao depender da carga da bateria no dia do teste.
 */
@TeleOp(name = "IdentificacaoShooter", group = "Testes")
public class IdentificacaoShooter extends LinearOpMode {

    // ---------------- configuracao do teste ----------------
    private static final double[] DEGRAUS = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
    private static final double TEMPO_DEGRAU_S = 2.5;     // tempo em cada degrau
    private static final double TEMPO_MEDIA_S = 1.0;      // media feita no final do degrau
    private static final double RAMPA_TAXA = 0.05;        // potencia por segundo na rampa
    private static final double LIMIAR_MOVIMENTO = 30;    // ticks/s que contam como "comecou a girar"
    private static final double POT_TAU = 0.6;
    private static final double TEMPO_TAU_S = 3.0;
    private static final int REPETICOES_RAMPA = 3;
    private static final int REPETICOES_TAU = 2;

    // ---------------- tolerancias do LQR (regra de Bryson) ----------------
    private static final double TOL_ERRO_TICKS = 30;      // erro de velocidade tolerado
    private static final double TOL_POTENCIA = 0.3;       // potencia de correcao aceitavel

    private DcMotorEx shooter;
    private VoltageSensor bateria;
    private List<LynxModule> hubs;
    private FileWriter csv;
    private final ElapsedTime relogio = new ElapsedTime();
    private final ElapsedTime cronoCiclo = new ElapsedTime();

    private String fase = "-";
    private double vBat = 12.0;
    private double somaDt = 0;
    private int nCiclos = 0;
    private boolean abortado = false;
    private boolean encoderMorto = false;

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // Mesma configuracao do TeleOpAzul
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Sem o PID do hub: NOS mandamos a potencia; o encoder continua sendo lido.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        bateria = hardwareMap.voltageSensor.iterator().next();

        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            telemetry.addLine("IDENTIFICACAO DO SHOOTER");
            telemetry.addLine("1) GIRE A RODA DO SHOOTER COM A MAO: a posicao tem que mudar!");
            telemetry.addData("   Encoder posicao (ticks)", shooter.getCurrentPosition());
            telemetry.addData("   Encoder velocidade (ticks/s)", "%.0f", shooter.getVelocity());
            telemetry.addData("   Porta do motor 'shooter'", shooter.getPortNumber());
            telemetry.addLine("2) Depois: shooter SEM BOLAS e livre. Maos longe da roda.");
            telemetry.addData("Bateria (V)", "%.2f  %s", bateria.getVoltage(),
                    bateria.getVoltage() < 12.5 ? "<- TROQUE A BATERIA" : "ok");
            telemetry.addLine("START para comecar (~45 s). B = abortar.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        abrirCsv();
        relogio.reset();
        cronoCiclo.reset();

        // ================= FASE 1: RAMPA (kS estatico) =================
        List<Double> ksRampa = new ArrayList<>();
        for (int i = 0; i < REPETICOES_RAMPA && !abortado; i++) {
            fase = "1-rampa " + (i + 1) + "/" + REPETICOES_RAMPA;
            esperarParar();
            double ks = rampa();
            if (ks > 0) ksRampa.add(ks);
        }

        // ================= FASE 2: DEGRAUS (kS e kV) =================
        List<Double> listaU = new ArrayList<>();
        List<Double> listaV = new ArrayList<>();
        esperarParar();
        for (int i = 0; i < DEGRAUS.length && !abortado; i++) {
            fase = String.format(Locale.US, "2-degrau %.1f", DEGRAUS[i]);
            double[] r = degrau(DEGRAUS[i]);
            if (r != null) {
                listaU.add(r[0]);
                listaV.add(r[1]);
            }
        }

        // ================= FASE 3: PARTIDA (tau -> kA) =================
        List<Double> taus = new ArrayList<>();
        for (int i = 0; i < REPETICOES_TAU && !abortado; i++) {
            fase = "3-partida " + (i + 1) + "/" + REPETICOES_TAU;
            esperarParar();
            double tau = medirTau();
            if (tau > 0) taus.add(tau);
        }

        shooter.setPower(0);
        fase = "fim";

        // ================= CALCULOS =================
        StringBuilder res = new StringBuilder();
        if (encoderMorto) {
            res.append("ENCODER NAO LEU MOVIMENTO ate 0,4 de potencia.\n");
            res.append("A roda girou? SIM -> cabo do encoder solto/na porta errada.\n");
            res.append("              NAO -> motor em outra porta ou travado.\n");
        } else if (abortado) res.append("TESTE ABORTADO - resultados incompletos\n");

        double ksEstatico = media(ksRampa);
        res.append(String.format(Locale.US, "kS estatico (rampa)      = %.4f\n", ksEstatico));

        double kS = Double.NaN, kV = Double.NaN, r2 = Double.NaN;
        int n = listaU.size();
        if (n >= 3) {
            // Regressao linear: u = kS + kV * v   (minimos quadrados)
            double sx = 0, sy = 0, sxx = 0, sxy = 0;
            for (int i = 0; i < n; i++) {
                double x = listaV.get(i), y = listaU.get(i);
                sx += x; sy += y; sxx += x * x; sxy += x * y;
            }
            kV = (n * sxy - sx * sy) / (n * sxx - sx * sx);
            kS = (sy - kV * sx) / n;
            double mediaY = sy / n, ssTot = 0, ssRes = 0;
            for (int i = 0; i < n; i++) {
                double prev = kS + kV * listaV.get(i);
                ssRes += Math.pow(listaU.get(i) - prev, 2);
                ssTot += Math.pow(listaU.get(i) - mediaY, 2);
            }
            r2 = 1 - ssRes / ssTot;
        }
        res.append(String.format(Locale.US, "kS dinamico (regressao)  = %.4f\n", kS));
        res.append(String.format(Locale.US, "kV                       = %.7f  (potencia por tick/s)\n", kV));
        res.append(String.format(Locale.US, "R2 da regressao          = %.4f  (ideal > 0.99)\n", r2));

        double tau = media(taus);
        double kA = tau * kV;
        res.append(String.format(Locale.US, "tau (constante de tempo) = %.3f s\n", tau));
        res.append(String.format(Locale.US, "kA                       = %.7f  (potencia por tick/s^2)\n", kA));

        double vMax = (1.0 - kS) / kV;
        res.append(String.format(Locale.US, "Velocidade maxima a 12 V = %.0f ticks/s\n", vMax));
        res.append(String.format(Locale.US, "F sugerido p/ PIDF do hub= %.2f  (32767 / vMax)\n", 32767.0 / vMax));

        double dt = nCiclos > 0 ? somaDt / nCiclos : 0.02;
        res.append(String.format(Locale.US, "Tempo medio do loop      = %.1f ms\n", dt * 1000));

        // LQR discreto de 1 estado: v[k+1] = a v[k] + b u[k]
        double K = Double.NaN;
        if (tau > 0 && kV > 0) {
            double a = Math.exp(-dt / tau);
            double b = (1 - a) / kV;
            double q = 1.0 / (TOL_ERRO_TICKS * TOL_ERRO_TICKS);
            double r = 1.0 / (TOL_POTENCIA * TOL_POTENCIA);
            double P = q;
            for (int i = 0; i < 1000; i++) {
                P = q + a * a * P - (a * b * P) * (a * b * P) / (r + b * b * P);
            }
            K = a * b * P / (r + b * b * P);
            res.append(String.format(Locale.US, "LQR (tol %.0f ticks/s, %.1f pot): K = %.5f\n",
                    TOL_ERRO_TICKS, TOL_POTENCIA, K));
        }

        if (kV < 0) res.append("ATENCAO: kV negativo -> sentido do motor/encoder invertido!\n");
        if (r2 < 0.98) res.append("ATENCAO: R2 baixo -> dados ruidosos ou nao lineares. Mande o CSV.\n");

        res.append("\nPontos dos degraus (potencia 12V ; velocidade):\n");
        for (int i = 0; i < n; i++) {
            res.append(String.format(Locale.US, "  %.3f ; %.0f\n", listaU.get(i), listaV.get(i)));
        }

        salvarResultado(res.toString());
        fecharCsv();

        String[] linhas = res.toString().split("\n");
        while (opModeIsActive()) {
            telemetry.addLine("=== RESULTADO (tire foto) ===");
            for (String l : linhas) telemetry.addLine(l);
            telemetry.addLine("Arquivos em /sdcard/FIRST/identificacao_shooter*");
            telemetry.update();
            sleep(200);
        }
    }

    // ------------------------------------------------------------------
    // Um ciclo de controle: le sensores, aplica potencia, grava no CSV.
    // Retorna a velocidade medida (ticks/s).
    // ------------------------------------------------------------------
    private double ciclo(double potencia) {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double dt = cronoCiclo.seconds();
        cronoCiclo.reset();
        if (dt < 0.2) { somaDt += dt; nCiclos++; }

        if (gamepad1.b || !opModeIsActive()) abortado = true;
        if (abortado) potencia = 0;

        vBat = bateria.getVoltage();
        double v = shooter.getVelocity();
        double amps = shooter.getCurrent(CurrentUnit.AMPS);
        shooter.setPower(potencia);

        if (csv != null) {
            try {
                csv.write(String.format(Locale.US, "%.4f,%s,%.4f,%.3f,%.4f,%.1f,%.3f\n",
                        relogio.seconds(), fase, potencia, vBat, potencia * vBat / 12.0, v, amps));
            } catch (Exception ignored) { }
        }

        telemetry.addData("Fase", fase);
        telemetry.addData("Potencia", "%.3f", potencia);
        telemetry.addData("Velocidade (ticks/s)", "%.0f", v);
        telemetry.addData("Corrente do motor (A)", "%.2f", amps);
        telemetry.addData("Bateria (V)", "%.2f", vBat);
        telemetry.addLine("B = abortar");
        telemetry.update();
        return v;
    }

    /** Desliga o motor e espera a roda parar (ate 8 s). */
    private void esperarParar() {
        ElapsedTime t = new ElapsedTime();
        ElapsedTime parado = new ElapsedTime();
        while (!abortado && t.seconds() < 8) {
            double v = ciclo(0);
            if (Math.abs(v) > 5) parado.reset();
            if (parado.seconds() > 0.5) break;
        }
    }

    /** Sobe a potencia devagar ate a roda girar. Retorna kS equivalente a 12 V (ou -1). */
    private double rampa() {
        ElapsedTime t = new ElapsedTime();
        while (!abortado) {
            double pot = RAMPA_TAXA * t.seconds();
            if (pot > 0.4) {
                // Encoder nao registrou movimento: nao adianta continuar o teste.
                encoderMorto = true;
                abortado = true;
                return -1;
            }
            double v = ciclo(pot);
            if (Math.abs(v) > LIMIAR_MOVIMENTO) return pot * vBat / 12.0;
        }
        return -1;
    }

    /** Aplica uma potencia fixa; retorna {potencia media a 12 V, velocidade media} do trecho final. */
    private double[] degrau(double pot) {
        ElapsedTime t = new ElapsedTime();
        double somaU = 0, somaV = 0;
        int k = 0;
        while (!abortado && t.seconds() < TEMPO_DEGRAU_S) {
            double v = ciclo(pot);
            if (t.seconds() > TEMPO_DEGRAU_S - TEMPO_MEDIA_S) {
                somaU += pot * vBat / 12.0;
                somaV += v;
                k++;
            }
        }
        if (abortado || k == 0) return null;
        return new double[]{somaU / k, somaV / k};
    }

    /** Degrau a partir do repouso; tau = tempo ate 63,2% da velocidade final. */
    private double medirTau() {
        ElapsedTime t = new ElapsedTime();
        List<Double> tempos = new ArrayList<>();
        List<Double> vels = new ArrayList<>();
        while (!abortado && t.seconds() < TEMPO_TAU_S) {
            double v = ciclo(POT_TAU);
            tempos.add(t.seconds());
            vels.add(v);
        }
        if (abortado || vels.isEmpty()) return -1;

        double soma = 0;
        int k = 0;
        for (int i = 0; i < vels.size(); i++) {
            if (tempos.get(i) > TEMPO_TAU_S - 0.5) { soma += vels.get(i); k++; }
        }
        double vFinal = soma / Math.max(1, k);
        if (Math.abs(vFinal) < 50) return -1;   // roda nao girou (ou encoder sem leitura)
        for (int i = 0; i < vels.size(); i++) {
            if (vels.get(i) >= 0.632 * vFinal) return tempos.get(i);
        }
        return -1;
    }

    private static double media(List<Double> lista) {
        if (lista.isEmpty()) return Double.NaN;
        double s = 0;
        for (double x : lista) s += x;
        return s / lista.size();
    }

    private void abrirCsv() {
        try {
            csv = new FileWriter(new File(AppUtil.ROOT_FOLDER, "identificacao_shooter.csv"), false);
            csv.write("t_s,fase,potencia,tensao_V,potencia_eq_12V,velocidade_ticks_s,corrente_A\n");
        } catch (Exception e) {
            csv = null;
        }
    }

    private void fecharCsv() {
        try { if (csv != null) csv.close(); } catch (Exception ignored) { }
    }

    private void salvarResultado(String texto) {
        try {
            FileWriter f = new FileWriter(new File(AppUtil.ROOT_FOLDER, "identificacao_shooter_resultado.txt"), false);
            f.write(texto);
            f.close();
        } catch (Exception ignored) { }
    }
}
