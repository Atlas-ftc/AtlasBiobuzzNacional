package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * DIAGNOSTICO DA LOCOMOCAO
 *
 * Responde: o robo e lento por causa do HARDWARE (atrito, roda, motor) ou do CODIGO?
 *
 * Referencia teorica: REV UltraPlanetary "12:1" (real ~10,5:1) + HD Hex (~6000 RPM)
 * + roda de 4" = ~120 pol/s livres a 12 V. Encoder do HD Hex: 28 ticks/volta do motor
 * -> ~2800 ticks/s livres a 12 V.
 *
 * BOTOES (depois do START):
 *   A = TESTE SUSPENSO  (robo apoiado, RODAS NO AR!): cada roda sozinha a 100% por 2 s,
 *       depois as quatro juntas. Mede rotacao e corrente de cada roda.
 *       -> As 4 devem dar quase o mesmo. Roda mais lenta ou com corrente maior = ATRITO.
 *   B = NO CHAO: FRENTE a 100%  (= "strafeRobot" do TeleOp)
 *   X = NO CHAO: LADO a 100%    (= "forwardRobot" do TeleOp)
 *       Por que trocado: no TeleOp, forwardField = left_stick_x e
 *       strafeField = left_stick_y, entao "forwardRobot" anda de LADO e
 *       "strafeRobot" anda para FRENTE (visto no teste de 10/12). O piloto nao
 *       percebe porque os sticks tambem estao trocados. Aqui usamos o comando
 *       que de fato faz o robo andar na direcao do nome do botao.
 *       Deixe ~2,5 m LIVRES EM TODAS AS DIRECOES.
 *   Y = NO CHAO: giro no lugar a 100%
 *       Os comandos usam a MESMA mixagem e direcoes do TeleOpBiobuzz.
 *       Mede velocidade maxima, tempo de aceleracao, direcao real do movimento e
 *       quanto o robo girou sem querer (desvio de heading).
 *
 * Os resultados ficam na tela e em /sdcard/FIRST/diagnostico_locomocao_<data>.csv
 */
@Config
@TeleOp(name = "DiagnosticoLocomocao", group = "Testes")
public class DiagnosticoLocomocao extends LinearOpMode {

    // ---------- referencias teoricas ----------
    public static double VEL_TEORICA_POL_S = 120.0;      // a 12 V
    public static double TICKS_LIVRE_MOTOR = 2800.0;     // ticks/s do HD Hex livre a 12 V

    // ---------- seguranca dos testes no chao ----------
    public static double TEMPO_MAX_CHAO_S = 1.2;
    public static double DISTANCIA_MAX_POL = 60.0;
    public static double TEMPO_GIRO_S = 1.0;

    // ---------- Pinpoint (mesmos valores do pedro/Constants da V2) ----------
    public static double X_POD_OFFSET_POL = 0.8561091535673367;
    public static double Y_POD_OFFSET_POL = -5.337325569212906;

    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx[] motores;
    private final String[] nomes = {"superiorEsquerdo (FL)", "superiorDireito (FR)",
            "inferiorEsquerdo (BL)", "inferiorDireito (BR)"};
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor bateria;
    private List<LynxModule> hubs;
    private FileWriter csv;
    private final ElapsedTime relogio = new ElapsedTime();

    private final List<String> resultados = new ArrayList<>();

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");
        motores = new DcMotorEx[]{fl, fr, bl, br};

        // Mesmas direcoes do TeleOpBiobuzz
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx m : motores) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET_POL, Y_POD_OFFSET_POL, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();

        bateria = hardwareMap.voltageSensor.iterator().next();

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("DIAGNOSTICO DA LOCOMOCAO - robo PARADO ate o START");
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());
            telemetry.update();
        }
        if (isStopRequested()) return;

        abrirCsv();
        relogio.reset();

        while (opModeIsActive()) {
            if (gamepad1.a) testeSuspenso();
            // testeChao(nome, forwardRobot, strafeRobot, giro, tempo) - nomes do TeleOp
            else if (gamepad1.b) testeChao("frente", 0, 1, 0, TEMPO_MAX_CHAO_S);
            else if (gamepad1.x) testeChao("lado", 1, 0, 0, TEMPO_MAX_CHAO_S);
            else if (gamepad1.y) testeChao("giro", 0, 0, 1, TEMPO_GIRO_S);

            telemetry.addLine("A = suspenso (RODAS NO AR) | B = frente | X = lado | Y = giro");
            telemetry.addLine("No chao: 2,5 m livres em TODAS as direcoes!");
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());
            telemetry.addLine("=== RESULTADOS (tire foto) ===");
            for (String r : resultados) telemetry.addLine(r);
            telemetry.update();
        }
        pararTudo();
        try { if (csv != null) csv.close(); } catch (Exception ignored) { }
    }

    // =====================================================================
    // TESTE SUSPENSO: cada roda sozinha, depois as quatro
    // =====================================================================
    private void testeSuspenso() {
        resultados.clear();
        double vBat = bateria.getVoltage();
        double esperado = TICKS_LIVRE_MOTOR * vBat / 12.0;
        resultados.add(String.format(Locale.US, "SUSPENSO (esperado ~%.0f ticks/s a %.2f V)", esperado, vBat));

        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            double[] r = rodar(new int[]{i}, "suspenso " + nomes[i]);
            resultados.add(String.format(Locale.US, "%s: %.0f ticks/s (%.0f%%) | %.2f A",
                    nomes[i], r[0], 100 * r[0] / esperado, r[1]));
        }
        double[] todas = rodar(new int[]{0, 1, 2, 3}, "suspenso todas");
        resultados.add(String.format(Locale.US, "Todas juntas: media %.0f ticks/s (%.0f%%) | %.2f A por motor",
                todas[0], 100 * todas[0] / esperado, todas[1]));
        resultados.add("Velocidade 0 = encoder do motor nao conectado (use so a corrente)");
    }

    /** Liga os motores indicados a 100% por 2 s; retorna {media |ticks/s|, media corrente A} do ultimo 1 s. */
    private double[] rodar(int[] idx, String fase) {
        ElapsedTime t = new ElapsedTime();
        double somaV = 0, somaA = 0;
        int n = 0;
        while (opModeIsActive() && t.seconds() < 2.0) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            for (int i : idx) motores[i].setPower(1.0);
            if (t.seconds() > 1.0) {
                for (int i : idx) {
                    somaV += Math.abs(motores[i].getVelocity());
                    somaA += motores[i].getCurrent(CurrentUnit.AMPS);
                    n++;
                }
            }
            log(fase, 0, 0, 0);
        }
        pararTudo();
        sleep(800);   // espera a roda parar
        return new double[]{n > 0 ? somaV / n : 0, n > 0 ? somaA / n : 0};
    }

    // =====================================================================
    // TESTE NO CHAO: frente, lado ou giro a 100%
    // =====================================================================
    private void testeChao(String nome, double f, double s, double giro, double tempoMax) {
        pinpoint.update();
        double x0 = pinpoint.getPosX(DistanceUnit.INCH);
        double y0 = pinpoint.getPosY(DistanceUnit.INCH);
        double h0 = pinpoint.getHeading(AngleUnit.DEGREES);

        List<Double> ts = new ArrayList<>(), xs = new ArrayList<>(), ys = new ArrayList<>(), hs = new ArrayList<>();
        ElapsedTime t = new ElapsedTime();
        double vBat = bateria.getVoltage();
        double vMinBat = vBat;

        while (opModeIsActive() && t.seconds() < tempoMax) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            pinpoint.update();
            double x = pinpoint.getPosX(DistanceUnit.INCH);
            double y = pinpoint.getPosY(DistanceUnit.INCH);
            double h = pinpoint.getHeading(AngleUnit.DEGREES);
            ts.add(t.seconds()); xs.add(x); ys.add(y); hs.add(h);
            vMinBat = Math.min(vMinBat, bateria.getVoltage());

            if (Math.hypot(x - x0, y - y0) > DISTANCIA_MAX_POL) break;   // seguranca

            // Mesma mixagem do TeleOpBiobuzz
            double pFL = f - s + giro, pFR = f + s + giro, pBL = f + s - giro, pBR = f - s - giro;
            double den = Math.max(1.0, Math.max(Math.max(Math.abs(pFL), Math.abs(pFR)),
                    Math.max(Math.abs(pBL), Math.abs(pBR))));
            fl.setPower(pFL / den); fr.setPower(pFR / den);
            bl.setPower(pBL / den); br.setPower(pBR / den);
            log("chao " + nome, x, y, h);
        }
        pararTudo();
        sleep(1000);
        pinpoint.update();

        int n = ts.size();
        if (n < 5) { resultados.add(nome + ": poucas amostras"); return; }

        double vTeorica = VEL_TEORICA_POL_S * vBat / 12.0;

        if (giro != 0) {
            double maxW = 0;
            for (int i = 3; i < n; i++) {
                double dh = normalizar(hs.get(i) - hs.get(i - 3));
                maxW = Math.max(maxW, Math.abs(dh / (ts.get(i) - ts.get(i - 3))));
            }
            resultados.add(String.format(Locale.US, "GIRO: max %.0f graus/s | deslocou %.1f pol sem querer",
                    maxW, Math.hypot(xs.get(n - 1) - x0, ys.get(n - 1) - y0)));
            return;
        }

        // velocidade suavizada (janela de 3 amostras)
        double vMax = 0;
        double[] v = new double[n];
        for (int i = 3; i < n; i++) {
            double d = Math.hypot(xs.get(i) - xs.get(i - 3), ys.get(i) - ys.get(i - 3));
            v[i] = d / (ts.get(i) - ts.get(i - 3));
            vMax = Math.max(vMax, v[i]);
        }
        double t90 = -1;
        for (int i = 3; i < n; i++) if (v[i] >= 0.9 * vMax) { t90 = ts.get(i); break; }

        double dx = xs.get(n - 1) - x0, dy = ys.get(n - 1) - y0;
        // direcao do movimento em relacao a frente do robo no inicio
        double direcao = normalizar(Math.toDegrees(Math.atan2(dy, dx)) - h0);
        double desvioHeading = normalizar(hs.get(n - 1) - h0);

        resultados.add(String.format(Locale.US,
                "%s: vmax %.1f pol/s (%.0f%% da teorica) | 90%% em %.2f s | %.0f pol | bateria min %.2f V",
                nome.toUpperCase(), vMax, 100 * vMax / vTeorica, t90, Math.hypot(dx, dy), vMinBat));
        resultados.add(String.format(Locale.US,
                "   direcao real %.0f graus (0 = frente do robo) | girou sem querer %.1f graus",
                direcao, desvioHeading));
    }

    private void pararTudo() {
        for (DcMotorEx m : motores) m.setPower(0);
    }

    private double normalizar(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    private void log(String fase, double x, double y, double h) {
        if (csv == null) return;
        try {
            StringBuilder sb = new StringBuilder();
            sb.append(String.format(Locale.US, "%.4f,%s,%.3f,%.3f,%.2f,%.3f",
                    relogio.seconds(), fase, x, y, h, bateria.getVoltage()));
            for (DcMotorEx m : motores) {
                sb.append(String.format(Locale.US, ",%.0f,%.2f", m.getVelocity(), m.getCurrent(CurrentUnit.AMPS)));
            }
            sb.append('\n');
            csv.write(sb.toString());
        } catch (Exception ignored) { }
    }

    private void abrirCsv() {
        try {
            String nome = "diagnostico_locomocao_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US)
                    .format(new java.util.Date()) + ".csv";
            csv = new FileWriter(new File(AppUtil.ROOT_FOLDER, nome), false);
            csv.write("t_s,fase,x_pol,y_pol,heading_graus,tensao_V,"
                    + "fl_ticks_s,fl_A,fr_ticks_s,fr_A,bl_ticks_s,bl_A,br_ticks_s,br_A\n");
        } catch (Exception e) {
            csv = null;
        }
    }
}
