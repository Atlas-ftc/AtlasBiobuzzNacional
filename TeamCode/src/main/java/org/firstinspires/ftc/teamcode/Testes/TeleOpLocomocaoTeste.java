package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.util.LinkedList;
import java.util.List;
import java.util.Locale;

/*
 * TELEOP DE TESTE DA LOCOMOCAO
 *
 * So o drive field-centric do TeleOpBiobuzz (mesmos sticks, mesma mixagem, mesmas
 * direcoes), com as correcoes propostas. Serve para o piloto comparar ANTES x DEPOIS.
 *
 * Y (gamepad1) alterna (e tambem leva o heading para 0):  MODO ORIGINAL  <->  MODO NOVO
 *   Modo original: comportamento do TeleOpBiobuzz (trava o heading na hora que solta o
 *                  stick, sem compensacao, sem curva, correcao ate 0,8).
 *   Modo novo: as correcoes abaixo (cada uma pode ser desligada no FTC Dashboard,
 *              classe TeleOpLocomocaoTeste):
 *     1. TRAVA_INTELIGENTE   - so trava o heading quando o robo PARA de girar
 *                              (resolve o "tranco para voltar a posicao").
 *     2. COMPENSAR_STRAFE    - multiplica o eixo lento do mecanum (resolve o "anda torto").
 *     3. PRIORIZAR_TRANSLACAO - limita a correcao de heading enquanto anda
 *                              (resolve parte da "velocidade inconstante").
 *     4. CURVA_STICK         - precisao perto do centro, forca total no fim do curso.
 *     5. COMPENSAR_BATERIA   - multiplica a potencia por 12 V / tensao da bateria, para o
 *                              robo responder igual com bateria cheia ou no fim da partida.
 *   Nos DOIS modos: loop rapido (bulk read, sem sleep, telemetria leve),
 *   o que resolve a "demora no tempo de resposta". Compare tambem com o TeleOpBiobuzz.
 *
 * OUTROS BOTOES (gamepad1): igual ao TeleOpBiobuzz
 *   START = zera a frente (robo PARADO)   X/B/Y/A = heading 90 / -90 / 0 / 180
 *   LB (segurar) = modo precisao (40%)
 *   Botao do stick direito = cronometro de volta (inicia / para). Tempos vao para
 *   /sdcard/FIRST/voltas_locomocao.txt com o modo usado.
 */
@Config
@TeleOp(name = "TeleOpLocomocaoTeste", group = "Testes")
public class TeleOpLocomocaoTeste extends LinearOpMode {

    // ---------- igual ao TeleOpBiobuzz ----------
    public static double DRIVE_SPEED = 1.0;
    public static double TURN_SPEED = 1.0;
    public static double kP = 0.039;
    public static double kD = 0.003;
    public static double DEAD_ZONE_HEADING = 0.5;
    public static double MAX_HEADING_CORRECTION = 0.8;
    public static double ZONA_MORTA_STICK = 0.05;

    // ---------- 1. trava inteligente ----------
    public static boolean TRAVA_INTELIGENTE = true;
    public static double TRAVA_ATRASO_S = 0.20;          // espera minima depois de soltar o stick
    public static double TRAVA_VEL_ANGULAR = 30.0;        // graus/s: abaixo disso considera parado
    public static double TRAVA_TEMPO_MAX_S = 0.60;        // trava de qualquer jeito depois disso

    // ---------- 2. compensacao do strafe ----------
    // Diagnostico de 11/12 (3 baterias): forwardRobot = FRENTE fisica (~85 pol/s),
    // strafeRobot = LADO fisico (~51 pol/s). O eixo lento e o strafeRobot.
    // (O teste de 10/12 tinha indicado o contrario; aquele resultado estava errado.)
    public static boolean COMPENSAR_STRAFE = true;
    public static double MULT_FORWARD_ROBOT = 1.0;        // eixo FRONTAL fisico
    public static double MULT_STRAFE_ROBOT = 1.3;         // eixo LATERAL fisico (lento)

    // ---------- 3. prioridade para a translacao ----------
    public static boolean PRIORIZAR_TRANSLACAO = true;
    public static double MAX_CORRECAO_ANDANDO = 0.3;

    // ---------- 4. curva do stick ----------
    public static boolean CURVA_STICK = true;
    public static double CURVA_EXPOENTE = 2.0;            // 1 = linear, 2 = quadratica, 3 = cubica

    // ---------- 5. compensacao de bateria ----------
    // O motor anda proporcional a TENSAO (potencia x bateria). Com 12,8 V, potencia 0,5
    // da 6,4 V; com 11 V, da so 5,5 V e o robo fica ~14% mais lento no mesmo stick.
    // Multiplicando por 12 / tensao, a mesma posicao do stick da sempre ~a mesma tensao.
    // Limite: com o stick no fundo a potencia ja e 1,0, entao nao ha o que compensar
    // (a velocidade maxima continua caindo com a bateria; isso nenhum codigo resolve).
    public static boolean COMPENSAR_BATERIA = true;
    public static double TENSAO_NOMINAL = 12.0;
    public static double FATOR_BATERIA_MAX = 1.3;        // protecao contra leitura ruim
    public static int CICLOS_LEITURA_TENSAO = 10;         // le a bateria a cada N ciclos

    public static double POTENCIA_PRECISAO = 0.4;

    // ---------- Pinpoint (pedro/Constants da V2) ----------
    public static double X_POD_OFFSET_POL = 0.8561091535673367;
    public static double Y_POD_OFFSET_POL = -5.337325569212906;

    private DcMotorEx fl, fr, bl, br;
    private GoBildaPinpointDriver pinpoint;

    private boolean modoNovo = true;
    private double targetHeading = 0;
    private boolean travado = true;
    private double tUltimoGiro = -10;
    private double headingAnterior = 0;
    private double velAngular = 0;          // graus/s, filtrada
    private double medidaAnteriorPid = Double.NaN;
    private double tensaoFiltrada = 12.0;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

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

        // O TeleOpBiobuzz nao configura o Pinpoint; aqui configuramos para o teste
        // funcionar sozinho, sem depender do autonomo.
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET_POL, Y_POD_OFFSET_POL, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();

        List<VoltageSensor> sensoresTensao = hardwareMap.getAll(VoltageSensor.class);
        tensaoFiltrada = lerTensao(sensoresTensao, 12.0);
        int ciclo = 0;

        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("TELEOP DE TESTE DA LOCOMOCAO - robo PARADO");
            telemetry.addLine("Y = modo original / novo | stick dir. (clique) = cronometro");
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("Bateria (V)", "%.2f  (testar com > 12,5 V parada)", lerTensao(sensoresTensao, 12.0));
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime relogio = new ElapsedTime();
        ElapsedTime cronoLoop = new ElapsedTime();
        ElapsedTime cronoTelemetria = new ElapsedTime();
        ElapsedTime cronoVolta = new ElapsedTime();
        boolean voltaRodando = false;
        LinkedList<String> voltas = new LinkedList<>();

        boolean prevBack = false, prevStart = false, prevStickBtn = false;
        double loopMedioMs = 0;

        pinpoint.update();
        targetHeading = heading();
        headingAnterior = targetHeading;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double dt = cronoLoop.seconds();
            cronoLoop.reset();
            if (dt <= 0 || dt > 0.25) dt = 0.01;
            loopMedioMs = 0.95 * loopMedioMs + 0.05 * dt * 1000;
            double agora = relogio.seconds();

            pinpoint.update();
            double h = heading();
            double w = normalizar(h - headingAnterior) / dt;
            headingAnterior = h;
            velAngular = 0.7 * velAngular + 0.3 * w;     // filtro simples

            // bateria: le pouco (cada leitura custa tempo de loop) e filtra, porque a
            // tensao cai por instantes quando o robo arranca
            if (++ciclo % Math.max(1, CICLOS_LEITURA_TENSAO) == 0) {
                double v = lerTensao(sensoresTensao, tensaoFiltrada);
                tensaoFiltrada = 0.8 * tensaoFiltrada + 0.2 * v;
            }

            // ---------- botoes ----------
            if (gamepad1.y && !prevBack) {
                modoNovo = !modoNovo;
                travado = true;
                targetHeading = h;
                medidaAnteriorPid = Double.NaN;
            }
            prevBack = gamepad1.y;

            if (gamepad1.start && !prevStart) {
                pinpoint.setHeading(0.0, AngleUnit.DEGREES);
                pinpoint.update();
                h = 0; headingAnterior = 0; targetHeading = 0;
                travado = true; medidaAnteriorPid = Double.NaN;
            }
            prevStart = gamepad1.start;

            if (gamepad1.right_stick_button && !prevStickBtn) {
                if (!voltaRodando) {
                    cronoVolta.reset();
                    voltaRodando = true;
                } else {
                    voltaRodando = false;
                    String linha = String.format(Locale.US, "%s: %.2f s  (%.2f V)",
                            nomeModo(), cronoVolta.seconds(), tensaoFiltrada);
                    voltas.addFirst(linha);
                    while (voltas.size() > 6) voltas.removeLast();
                    salvarVolta(linha);
                }
            }
            prevStickBtn = gamepad1.right_stick_button;

            // ---------- sticks (mesmo mapeamento do TeleOpBiobuzz) ----------
            double forwardField = gamepad1.left_stick_x;
            double strafeField = gamepad1.left_stick_y;
            double manualTurn = gamepad1.right_stick_x;
            // decidido ANTES da curva: um toque leve no stick continua sendo giro
            boolean girando = Math.abs(manualTurn) > ZONA_MORTA_STICK;

            double mag = Math.hypot(forwardField, strafeField);
            if (mag < ZONA_MORTA_STICK) {
                forwardField = 0; strafeField = 0; mag = 0;
            } else if (modoNovo && CURVA_STICK) {
                // curva aplicada ao TAMANHO do vetor: mantem a direcao pedida
                double m = Math.min(1.0, mag);
                double escala = Math.pow(m, CURVA_EXPOENTE) / mag;
                forwardField *= escala;
                strafeField *= escala;
            }
            if (modoNovo && CURVA_STICK && girando) {
                manualTurn = Math.signum(manualTurn) * Math.pow(Math.abs(manualTurn), CURVA_EXPOENTE);
            }

            // ---------- field-centric (igual ao TeleOpBiobuzz) ----------
            double rad = Math.toRadians(h);
            double forwardRobot = forwardField * Math.cos(rad) - strafeField * Math.sin(rad);
            double strafeRobot = forwardField * Math.sin(rad) + strafeField * Math.cos(rad);

            if (modoNovo && COMPENSAR_STRAFE) {
                forwardRobot *= MULT_FORWARD_ROBOT;
                strafeRobot *= MULT_STRAFE_ROBOT;
            }

            // ---------- heading ----------
            if (gamepad1.x) { targetHeading = 90; travado = true; }
            if (gamepad1.b) { targetHeading = -90; travado = true; }
            if (gamepad1.y) { targetHeading = 0; travado = true; }
            if (gamepad1.a) { targetHeading = 180; travado = true; }

            double correcao = 0;
            if (girando) {
                travado = false;
                tUltimoGiro = agora;
                medidaAnteriorPid = Double.NaN;
            } else if (!travado) {
                boolean podeTravar;
                if (modoNovo && TRAVA_INTELIGENTE) {
                    double desdeSoltou = agora - tUltimoGiro;
                    podeTravar = (desdeSoltou >= TRAVA_ATRASO_S && Math.abs(velAngular) < TRAVA_VEL_ANGULAR)
                            || desdeSoltou >= TRAVA_TEMPO_MAX_S;
                } else {
                    podeTravar = true;   // original: trava no mesmo instante
                }
                if (podeTravar) {
                    targetHeading = h;
                    travado = true;
                    medidaAnteriorPid = Double.NaN;
                }
            }

            if (travado && !girando) {
                double erro = normalizar(targetHeading - h);
                if (Math.abs(erro) > DEAD_ZONE_HEADING) {
                    // derivada da MEDIDA (sem "chute" quando o alvo muda pelos botoes)
                    double derivada = Double.isNaN(medidaAnteriorPid) ? 0
                            : -normalizar(h - medidaAnteriorPid) / dt;
                    correcao = kP * erro + kD * derivada;
                }
                medidaAnteriorPid = h;
            }

            double limite = MAX_HEADING_CORRECTION;
            if (modoNovo && PRIORIZAR_TRANSLACAO && mag > 0.1) limite = MAX_CORRECAO_ANDANDO;
            correcao = Math.max(-limite, Math.min(limite, correcao));

            double turn = girando ? manualTurn * TURN_SPEED : -correcao;

            // ---------- mixagem (igual ao TeleOpBiobuzz) ----------
            double pFL = forwardRobot - strafeRobot + turn;
            double pFR = forwardRobot + strafeRobot + turn;
            double pBL = forwardRobot + strafeRobot - turn;
            double pBR = forwardRobot - strafeRobot - turn;
            double den = Math.max(1.0, Math.max(Math.max(Math.abs(pFL), Math.abs(pFR)),
                    Math.max(Math.abs(pBL), Math.abs(pBR))));
            double escala = DRIVE_SPEED * (gamepad1.left_bumper ? POTENCIA_PRECISAO : 1.0);

            double fatorBateria = 1.0;
            if (modoNovo && COMPENSAR_BATERIA && tensaoFiltrada > 6.0) {
                fatorBateria = Math.min(FATOR_BATERIA_MAX, TENSAO_NOMINAL / tensaoFiltrada);
            }
            escala *= fatorBateria;
            pFL = pFL / den * escala;
            pFR = pFR / den * escala;
            pBL = pBL / den * escala;
            pBR = pBR / den * escala;
            // se passou de 1, divide as 4 rodas pelo mesmo numero: mantem a DIRECAO
            // (cortar so a roda que passou faria o robo andar torto)
            double maior = Math.max(Math.max(Math.abs(pFL), Math.abs(pFR)),
                    Math.max(Math.abs(pBL), Math.abs(pBR)));
            if (maior > 1.0) { pFL /= maior; pFR /= maior; pBL /= maior; pBR /= maior; }
            fl.setPower(pFL);
            fr.setPower(pFR);
            bl.setPower(pBL);
            br.setPower(pBR);

            // ---------- telemetria leve (a cada 100 ms) ----------
            if (cronoTelemetria.seconds() > 0.1) {
                cronoTelemetria.reset();
                telemetry.addData("MODO", modoNovo ? nomeModo() : "ORIGINAL  (Y troca)");
                telemetry.addData("Bateria / fator", "%.2f V / x%.2f", tensaoFiltrada, fatorBateria);
                telemetry.addData("Loop medio (ms)", "%.1f", loopMedioMs);
                telemetry.addData("Heading / alvo", "%.1f / %.1f %s", h, targetHeading, travado ? "(travado)" : "");
                telemetry.addData("Vel. angular (graus/s)", "%.0f", velAngular);
                telemetry.addData("Cronometro", voltaRodando
                        ? String.format(Locale.US, "%.2f s rodando", cronoVolta.seconds()) : "parado");
                telemetry.addLine("--- ultimas voltas ---");
                for (String v : voltas) telemetry.addLine(v);
                telemetry.update();

                TelemetryPacket p = new TelemetryPacket();
                p.put("heading", h);
                p.put("heading alvo", targetHeading);
                p.put("correcao", correcao);
                p.put("vel angular", velAngular);
                p.put("loop ms", loopMedioMs);
                p.put("modo novo", modoNovo ? 1 : 0);
                p.put("bateria V", tensaoFiltrada);
                p.put("fator bateria", fatorBateria);
                dashboard.sendTelemetryPacket(p);
            }
        }

        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) m.setPower(0);
    }

    private String nomeModo() {
        if (!modoNovo) return "ORIGINAL";
        return COMPENSAR_BATERIA ? "NOVO+BAT" : "NOVO";
    }

    /** Menor tensao valida entre os hubs (a do hub mais carregado). */
    private double lerTensao(List<VoltageSensor> sensores, double padrao) {
        double menor = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : sensores) {
            double v = s.getVoltage();
            if (v > 6.0) menor = Math.min(menor, v);
        }
        return Double.isInfinite(menor) ? padrao : menor;
    }

    private double heading() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    private double normalizar(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    private void salvarVolta(String linha) {
        try {
            FileWriter f = new FileWriter(new File(AppUtil.ROOT_FOLDER, "voltas_locomocao.txt"), true);
            f.write(new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new java.util.Date())
                    + " " + linha + "\n");
            f.close();
        } catch (Exception ignored) { }
    }
}
