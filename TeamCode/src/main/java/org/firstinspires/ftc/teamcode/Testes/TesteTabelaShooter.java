package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Mecanismos.TabelaShooter;
import org.firstinspires.ftc.teamcode.Subsistemas.ShooterControlado;
import org.firstinspires.ftc.teamcode.TeleOp.TeleOpBiobuzz;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/*
 * TESTE PARA MONTAR A TABELA VELOCIDADE x DISTÂNCIA DO SHOOTER
 *
 * A odometria (Pinpoint, mesma configuração do Pedro) diz onde o robô está;
 * a tela mostra a distância até o alvo (TabelaShooter.ALVO_X / ALVO_Y).
 * Em cada distância, testem várias velocidades e marquem acerto/erro.
 *
 * ANTES DE COMEÇAR:
 *   - Coloquem o robô na posição inicial (INICIO_X/Y/H, padrão = início dos
 *     autônomos HiveUp Azul) e só então deem START. START do gamepad1 zera
 *     a posição de novo nesse ponto.
 *   - Confiram o ALVO_X / ALVO_Y no Dashboard (é uma ESTIMATIVA).
 *   - A torre fica parada: mirem girando o robô.
 *   - Bateria acima de 12,2 V; mesmo alvo e posição em cada série.
 *
 * CONTROLES (gamepad1):
 *   Sticks           = andar (devagar, para posicionar)
 *   A (segurar)      = shooter ligado
 *   DPAD cima/baixo  = velocidade +10 / -10 ticks/s
 *   DPAD dir/esq     = velocidade +50 / -50 ticks/s
 *   RB (segurar)     = alimentar SÓ quando o shooter estiver PRONTO
 *   B                = intake + transfer ao contrário (desengasgar)
 *   START            = zerar a posição no ponto inicial
 *
 * gamepad2: A = ACERTO do último disparo, B = ERRO do último disparo
 *
 * Log: /sdcard/FIRST/tabela_shooter_AAAAMMDD_HHMMSS.csv
 *   uma linha por marcação: posição, distância, alvo, velocidade real no
 *   disparo, tensão e acerto. O x/y ficam no log para recalcular a
 *   distância se a posição do alvo for corrigida depois.
 *
 * ESTATÍSTICA: com 10 disparos por velocidade, diferenças pequenas podem ser
 * sorte. Comparem com o teste exato de Fisher antes de concluir.
 */
@Config
@TeleOp(name = "TesteTabelaShooter", group = "Testes")
public class TesteTabelaShooter extends LinearOpMode {

    // Posição inicial (Pedro, pol e graus). Padrão: início do HiveUp Azul.
    public static double INICIO_X = 82.2779;
    public static double INICIO_Y = 132.3681;
    public static double INICIO_H = 270;

    public static double VELOCIDADE_INICIAL = 1150;
    public static double POTENCIA_ANDAR = 0.4;
    public static double INTAKE_POT = 0.7;

    // "Pronto para disparar"
    public static double PRONTO_TOL = 40;
    public static double PRONTO_TEMPO = 0.10;

    // false = PIDF do hub (o controle atual de competição)
    // true  = ShooterControlado. Mude antes do INIT. Anotem qual usaram!
    public static boolean USAR_SHOOTER_CONTROLADO = false;

    private DcMotorEx fl, fr, bl, br, shooter, intake, transfer;
    private VoltageSensor bateria;
    private PinpointLocalizer odometria;
    private ShooterControlado controlado = null;
    private FileWriter csv;

    // placar por (distância arredondada, velocidade)
    private final Map<String, int[]> placar = new LinkedHashMap<>();

    @Override
    public void runOpMode() {

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // Drive com as direções do TeleOpBiobuzz (mixagem própria)
        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        bateria = hardwareMap.voltageSensor.iterator().next();

        if (USAR_SHOOTER_CONTROLADO) {
            controlado = new ShooterControlado(shooter, bateria);
        } else {
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            // Mesmo PIDF do TeleOpBiobuzz (enviado uma vez)
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(TeleOpBiobuzz.P, TeleOpBiobuzz.I,
                            TeleOpBiobuzz.D, TeleOpBiobuzz.F));
        }

        // Mesma odometria do Pedro (Constants.localizerConfig)
        odometria = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeInInit()) {
            telemetry.addLine("TESTE TABELA VELOCIDADE x DISTANCIA");
            telemetry.addData("Coloque o robo em", "x=%.1f y=%.1f h=%.0f",
                    INICIO_X, INICIO_Y, INICIO_H);
            telemetry.addData("Alvo (CONFIRMAR!)", "x=%.1f y=%.1f",
                    TabelaShooter.ALVO_X, TabelaShooter.ALVO_Y);
            telemetry.addData("Controle", USAR_SHOOTER_CONTROLADO ? "ShooterControlado" : "PIDF do hub");
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());
            telemetry.update();
        }
        if (isStopRequested()) return;

        zerarPosicao();
        abrirCsv();

        double alvo = VELOCIDADE_INICIAL;
        double tensao = bateria.getVoltage();
        int ciclos = 0;

        ElapsedTime relogio = new ElapsedTime();
        ElapsedTime tempoDentro = new ElapsedTime();

        boolean prevCima = false, prevBaixo = false, prevDir = false, prevEsq = false;
        boolean prevRb = false, prevAcerto = false, prevErro = false, prevStart = false;

        double velNoDisparo = Double.NaN;
        double distNoDisparo = Double.NaN;
        double alvoNoDisparo = Double.NaN;
        Pose poseNoDisparo = null;
        String ultimaMarcacao = "-";

        while (opModeIsActive()) {

            for (LynxModule hub : hubs) hub.clearBulkCache();

            odometria.update();
            Pose pose = odometria.state().pose();
            double distancia = TabelaShooter.distanciaAteAlvo(pose.x(), pose.y());

            if (++ciclos >= 10) {   // tensão com pouca frequência
                ciclos = 0;
                tensao = bateria.getVoltage();
            }

            // ---------------- botões ----------------
            if (gamepad1.dpad_up && !prevCima) alvo += 10;
            if (gamepad1.dpad_down && !prevBaixo) alvo = Math.max(0, alvo - 10);
            if (gamepad1.dpad_right && !prevDir) alvo += 50;
            if (gamepad1.dpad_left && !prevEsq) alvo = Math.max(0, alvo - 50);
            prevCima = gamepad1.dpad_up; prevBaixo = gamepad1.dpad_down;
            prevDir = gamepad1.dpad_right; prevEsq = gamepad1.dpad_left;

            if (gamepad1.start && !prevStart) zerarPosicao();
            prevStart = gamepad1.start;

            // ---------------- andar (robot-centric, mixagem do TeleOp) ----------------
            double frente = gamepad1.left_stick_x;
            double lado = gamepad1.left_stick_y;
            double giro = gamepad1.right_stick_x;
            double pFl = frente - lado + giro;
            double pFr = frente + lado + giro;
            double pBl = frente + lado - giro;
            double pBr = frente - lado - giro;
            double maior = Math.max(1.0, Math.max(Math.max(Math.abs(pFl), Math.abs(pFr)),
                    Math.max(Math.abs(pBl), Math.abs(pBr))));
            fl.setPower(pFl / maior * POTENCIA_ANDAR);
            fr.setPower(pFr / maior * POTENCIA_ANDAR);
            bl.setPower(pBl / maior * POTENCIA_ANDAR);
            br.setPower(pBr / maior * POTENCIA_ANDAR);

            // ---------------- shooter ----------------
            boolean ligado = gamepad1.a;
            double alvoAgora = ligado ? alvo : 0;
            double velocidade;

            if (controlado != null) {
                controlado.setAlvo(alvoAgora);
                controlado.update();
                velocidade = controlado.getVelocidade();
            } else {
                shooter.setVelocity(alvoAgora);
                velocidade = shooter.getVelocity();
            }

            if (!ligado || Math.abs(alvoAgora - velocidade) > PRONTO_TOL) tempoDentro.reset();
            boolean pronto = ligado && tempoDentro.seconds() >= PRONTO_TEMPO;

            // ---------------- alimentação ----------------
            boolean alimentando = gamepad1.right_bumper && pronto;

            // Guarda o estado no instante em que a alimentação começa (= disparo)
            if (alimentando && !prevRb) {
                velNoDisparo = velocidade;
                distNoDisparo = distancia;
                alvoNoDisparo = alvo;
                poseNoDisparo = pose;
            }
            prevRb = alimentando;

            if (gamepad1.b) {
                intake.setPower(0.9);
                transfer.setPower(-1);
            } else if (alimentando) {
                intake.setPower(INTAKE_POT);
                transfer.setPower(1);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }

            // ---------------- marcação acerto / erro ----------------
            int marcacao = 0;
            if (gamepad2.a && !prevAcerto) marcacao = 1;
            if (gamepad2.b && !prevErro) marcacao = -1;
            prevAcerto = gamepad2.a;
            prevErro = gamepad2.b;

            if (marcacao != 0 && poseNoDisparo != null) {
                registrar(relogio.seconds(), poseNoDisparo, distNoDisparo, alvoNoDisparo,
                        velNoDisparo, tensao, marcacao == 1);
                ultimaMarcacao = String.format(Locale.US, "%s @ %.0f pol, alvo %.0f",
                        marcacao == 1 ? "ACERTO" : "ERRO", distNoDisparo, alvoNoDisparo);
            }

            // ---------------- telemetria ----------------
            TelemetryPacket p = new TelemetryPacket();
            p.put("alvo", alvoAgora);
            p.put("velocidade", velocidade);
            p.put("distancia", distancia);
            p.put("bateria", tensao);
            dashboard.sendTelemetryPacket(p);

            telemetry.addData("Posicao", "x=%.1f y=%.1f h=%.0f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("DISTANCIA ate o alvo", "%.1f pol", distancia);
            telemetry.addData("Velocidade alvo / real", "%.0f / %.0f ticks/s", alvo, velocidade);
            telemetry.addData("PRONTO", pronto ? "SIM" : "nao");
            telemetry.addData("Bateria", "%.2f V%s", tensao, tensao < 12.2 ? "  (TROCAR!)" : "");
            telemetry.addData("Ultima marcacao", ultimaMarcacao);
            telemetry.addLine("--- acertos por distancia (6 pol) e alvo ---");
            for (Map.Entry<String, int[]> e : placar.entrySet()) {
                telemetry.addData(e.getKey(), "%d/%d", e.getValue()[0], e.getValue()[1]);
            }
            telemetry.update();
        }

        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br, intake, transfer}) m.setPower(0);
        shooter.setPower(0);
        try { if (csv != null) csv.close(); } catch (Exception ignored) { }
    }

    private void zerarPosicao() {
        odometria.setPose(new Pose(INICIO_X, INICIO_Y, Math.toRadians(INICIO_H)));
    }

    private void registrar(double t, Pose pose, double distancia, double alvo,
                           double velocidade, double tensao, boolean acerto) {

        // Placar agrupado: distância arredondada para 6 pol
        String chave = String.format(Locale.US, "%3.0f pol | alvo %4.0f",
                Math.round(distancia / 6.0) * 6.0, alvo);
        int[] c = placar.get(chave);
        if (c == null) {
            c = new int[2];
            placar.put(chave, c);
        }
        if (acerto) c[0]++;
        c[1]++;

        if (csv == null) return;
        try {
            csv.write(String.format(Locale.US, "%.2f,%.2f,%.2f,%.1f,%.2f,%.0f,%.1f,%.2f,%d,%s\n",
                    t, pose.x(), pose.y(), Math.toDegrees(pose.heading()), distancia,
                    alvo, velocidade, tensao, acerto ? 1 : 0,
                    controlado != null ? "controlado" : "pidf_hub"));
            csv.flush();
        } catch (Exception ignored) { }
    }

    private void abrirCsv() {
        try {
            String nome = "tabela_shooter_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US)
                    .format(new java.util.Date()) + ".csv";
            csv = new FileWriter(new File(AppUtil.ROOT_FOLDER, nome), false);
            csv.write("t_s,x,y,heading_graus,distancia_pol,alvo,vel_no_disparo,tensao_V,acerto,controle\n");
        } catch (Exception e) {
            csv = null;
        }
    }
}
