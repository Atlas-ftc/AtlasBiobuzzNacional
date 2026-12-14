package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Subsistemas.ShooterControlado;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.revhub.localizers.PinpointConfig;

import java.util.OptionalDouble;

@Config
@TeleOp(name = "TeleOpBiobuzz", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {

 // =====================================================
 // MOTORES
 // =====================================================

 private DcMotorEx fl, fr, bl, br;
 private DcMotorEx torre;
 private GoBildaPinpointDriver pinpoint;
 private DcMotorEx shooter, intake, transfer;
 private Servo flower, flower1;
 private FtcDashboard dashboard;

 // =====================================================
 // FIELD-CENTRIC
 // =====================================================

 public static double DRIVE_SPEED = 1.0;
 public static double TURN_SPEED = 1.0;

 public static double kP = 0.039;
 public static double kD = 0.003;

 public static double DEAD_ZONE_HEADING = 0.5;
 public static double MAX_HEADING_CORRECTION = 0.8;
 public static double ZONA_MORTA_STICK = 0.05;

 // Movimentação "nova", trazida do Testes/TeleOpLocomocaoTeste (aprovada pelo
 // piloto em 14/12). Cada correção pode ser desligada no FTC Dashboard.
 // 1. Trava inteligente: só trava o heading quando o robô PARA de girar
 //    (antes travava no instante em que soltava o stick e dava um tranco de volta).
 public static boolean TRAVA_INTELIGENTE = true;
 public static double TRAVA_ATRASO_S = 0.20;      // espera mínima depois de soltar o stick
 public static double TRAVA_VEL_ANGULAR = 30.0;    // graus/s: abaixo disso considera parado
 public static double TRAVA_TEMPO_MAX_S = 0.60;    // trava de qualquer jeito depois disso
 // 2. Compensação do strafe: o eixo lateral físico do mecanum é mais lento.
 public static boolean COMPENSAR_STRAFE = true;
 public static double MULT_FORWARD_ROBOT = 1.0;
 public static double MULT_STRAFE_ROBOT = 1.3;
 // 3. Prioridade à translação: limita a correção de heading enquanto anda.
 public static boolean PRIORIZAR_TRANSLACAO = true;
 public static double MAX_CORRECAO_ANDANDO = 0.3;
 // 4. Curva do stick: precisão perto do centro, força total no fim do curso.
 public static boolean CURVA_STICK = true;
 public static double CURVA_EXPOENTE = 2.0;
 // 5. Compensação de bateria: potência x 12 V / tensão (mesma sensação do
 //    início ao fim da partida). Ainda não testada no robô.
 public static boolean COMPENSAR_BATERIA_DRIVE = true;
 public static double TENSAO_NOMINAL_DRIVE = 12.0;
 public static double FATOR_BATERIA_MAX_DRIVE = 1.3;

 // =====================================================
 // CONFIGURACAO DA TURRET
 // =====================================================

 public static double TICKS_PER_TURRET_REV = 700.0;

 public static double TURRET_KP = 0.02;
 public static double TURRET_KD = 0.001;

 public static double TURRET_MAX_POWER = 0.65;
 public static double TURRET_MIN_POWER = 0.03;
 public static double TURRET_TOLERANCE_DEG = 0.5;

 public static double HEADING_SIGN = 1.0;
 public static double ENCODER_SIGN = 1.0;
 public static double TURRET_MOTOR_SIGN = 1.0;

 public static double TURRET_ZERO_OFFSET_DEG = 0.0;

 public static double TURRET_MIN_ANGLE = -180.0;
 public static double TURRET_MAX_ANGLE = 180.0;

 public static double TURRET_ANGLE_Y = 0.0;
 public static double TURRET_ANGLE_X = -30.0;
 public static double TURRET_ANGLE_B = 40.0;

 // Presets opostos do D-pad
 public static double TURRET_DPAD_UP = 190.0;
 public static double TURRET_DPAD_LEFT = 150.0;
 public static double TURRET_DPAD_RIGHT = 230.0;

 // =====================================================
 // DESENROLAMENTO AUTOMATICO
 // =====================================================

 public static double UNWIND_TRIGGER_MARGIN_DEG = 15.0;
 public static double UNWIND_MAX_POWER = 0.30;
 public static double UNWIND_TOLERANCE_DEG = 2.0;
 public static double UNWIND_STOP_VELOCITY = 4.0;
 public static double UNWIND_TIMEOUT_SECONDS = 20.0;
 public static double UNWIND_REARM_DISTANCE_DEG = 20.0;

 private boolean turretUnwinding = false;
 private boolean unwindCompletedLatch = false;
 private boolean unwindFault = false;

 private double unwindStartAngle = 0.0;
 private double unwindTargetAngle = 0.0;
 private double unwindDirection = 0.0;

 private long unwindStartTime = 0;

 private double turretEncoderOffset = 0.0;

 private int unwindCount = 0;

 // =====================================================
 // ZERO DINAMICO
 // =====================================================

 private double turretZeroFieldAngle = 0.0;
 private double desiredTurretFieldAngle = 0.0;
 private double turretPresetOffset = 0.0;

 private boolean turretZeroInitialized = false;

 // =====================================================
 // PID HEADING
 // =====================================================

 private double targetHeading = 0.0;
 private long lastTime = 0;
 private boolean headingTravado = true;
 private double tUltimoGiro = -10.0;            // s (relógio do drive)
 private double headingAnteriorDrive = Double.NaN;
 private double velAngularDrive = 0.0;          // graus/s, filtrada
 private double medidaAnteriorPid = Double.NaN;
 private double fatorBateriaDrive = 1.0;

 // =====================================================
 // ESTADO DA TORRE
 // =====================================================

 private boolean previousStart = false;
 // Detecta o Y do gamepad 1 apenas no instante do pressionamento.
 private boolean previousGamepad1Y = false;

 private String selectedTurretPreset = "Zero dinamico";

 private boolean shooterEnabled = false;
 private boolean intakeEnabled = false;

 private boolean oppositePresetActive = false;

 private double turretCurrentAngle = 0.0;
 private double turretTargetAngle = 0.0;
 private double turretError = 0.0;
 private double turretPower = 0.0;

 private double turretAngularVelocity = 0.0;
 private double robotAngularVelocity = 0.0;

 private double previousTurretAngle = 0.0;
 private double previousRobotHeading = 0.0;

 private long previousTurretTime = 0;
 private long headingLastTime = 0;

 // =====================================================
 // SHOOTER / INTAKE
 // =====================================================

 // Velocidade dos presets do "D-pad" (LB, RB e LT do gamepad2: torre virada
 // para trás/lados). Quem manda no shooter é só o intake().
 public static double SHOOTER_VELOCITY = 1150.0;

 // Velocidades do shooter por botão do gamepad2 (ticks/s).
 // Y: posição do teste de 08-09/12. Faixa boa (velocidade REAL) ~1133-1184;
 //    o meio é ~1158. O PIDF do hub roda ~16 ticks/s ACIMA do alvo, então
 //    alvo 1150 -> real ~1166. (Antes: 1170 -> real ~1186, na borda de cima.)
 //    Se usar o ShooterControlado (sem esse desvio), use ~1158.
 // X/B e D-pad: outras posições, ainda sem dados. Usam 1150 (decisão da
 //    equipe em 14/12, antes 1190 e 1170) até o TesteTabelaShooter medir a
 //    faixa boa de cada distância.
 public static double VELOCIDADE_Y = 1150.0;
 public static double VELOCIDADE_XB = 1150.0;
 public static double INTAKE_VELOCITY = 0.7;

 public static double P = 121.0;
 public static double I = 0.1;
 public static double D = 123.0;
 public static double F = 15.0;

 private PIDFCoefficients pidf;

 // Compensação de bateria do shooter (PIDF do hub).
 // O F é a parte "feedforward": a potência que mantém a roda girando. Potência
 // vira TENSÃO multiplicando pela bateria, então com bateria fraca o mesmo F
 // dá menos tensão, a roda cai, e só o P/I corrigem (com atraso, e a roda
 // demora mais para voltar depois de cada bola). Aqui o F enviado ao hub vira
 // F x 12 / tensão: a mesma tensão no motor com qualquer bateria.
 // Só reenvia ao hub quando o F muda mais que F_MUDANCA_MINIMA.
 public static boolean COMPENSAR_BATERIA_SHOOTER = true;
 public static double TENSAO_NOMINAL_SHOOTER = 12.0;
 public static double FATOR_BATERIA_MAX_SHOOTER = 1.3;
 public static double F_MUDANCA_MINIMA = 0.1;
 private VoltageSensor sensorBateria = null;
 private double tensaoBateria = 12.0;      // filtrada; usada pelo shooter e pelo drive
 private int ciclosBateria = 0;
 private double fEnviadoAoHub = Double.NaN;

 // Últimos valores enviados ao hub (NaN = ainda não enviou)
 private double pidfEnviadoP = Double.NaN;
 private double pidfEnviadoI = Double.NaN;
 private double pidfEnviadoD = Double.NaN;
 private double pidfEnviadoF = Double.NaN;

 private double shooterTargetVelocity = 0.0;

 // Controle novo do shooter (FF + LQR + integral lenta + bateria).
 // DESLIGADO até ser testado no robô (TesteShooterControle, modo 3).
 // Mude no Dashboard ANTES de dar INIT: a escolha é feita no init.
 public static boolean USAR_SHOOTER_CONTROLADO = false;

 private ShooterControlado controlado = null;   // null = PIDF do hub

 // =====================================================
 // INICIO
 // =====================================================

 @Override
 public void runOpMode() {

  fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
  fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
  bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
  br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");

  shooter = hardwareMap.get(DcMotorEx.class, "shooter");
  intake = hardwareMap.get(DcMotorEx.class, "intake");
  transfer = hardwareMap.get(DcMotorEx.class, "transfer");

  flower = hardwareMap.get(Servo.class, "Flower");
  flower1 = hardwareMap.get(Servo.class, "Flower1");

  torre = hardwareMap.get(DcMotorEx.class, "torre");

  pinpoint = hardwareMap.get(
          GoBildaPinpointDriver.class, "pinpoint");

  dashboard = FtcDashboard.getInstance();

  fl.setDirection(DcMotorSimple.Direction.REVERSE);
  fr.setDirection(DcMotorSimple.Direction.REVERSE);
  bl.setDirection(DcMotorSimple.Direction.FORWARD);
  br.setDirection(DcMotorSimple.Direction.FORWARD);

  fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
  fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
  bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
  br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

  torre.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
  torre.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

  shooter.setDirection(DcMotorSimple.Direction.REVERSE);
  transfer.setDirection(DcMotorSimple.Direction.REVERSE);

  shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

  if (USAR_SHOOTER_CONTROLADO) {
   controlado = new ShooterControlado(
           shooter, hardwareMap.voltageSensor.iterator().next());
  }

  // O Pinpoint "esquece" a configuração quando o robô é desligado.
  // No autônomo o Pedro configura; aqui no TeleOp fazíamos isso só por
  // sorte (dependia do autônomo ter rodado antes sem desligar o robô).
  configurarPinpoint();

  pinpoint.update();

  // Durante o INIT mostra o estado do Pinpoint para a equipe conferir
  // ANTES de começar a partida.
  while (opModeInInit()) {

   pinpoint.update();

   telemetry.addLine("Field-centric + PID Heading");
   telemetry.addLine("Turret com zero dinamico");
   telemetry.addLine("Desenrolamento automatico");

   boolean pinpointOk =
           pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;

   telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
   if (!pinpointOk) {
    telemetry.addLine("ATENCAO: Pinpoint NAO esta READY! Confira cabos/pods e reinicie.");
   }
   telemetry.addData("Heading", "%.1f deg", getHeading());
   telemetry.addData("Posicao X / Y", "%.1f / %.1f in",
           pinpoint.getPosX(DistanceUnit.INCH),
           pinpoint.getPosY(DistanceUnit.INCH));
   telemetry.addData("Offsets X / Y", "%.3f / %.3f in",
           pinpoint.getXOffset(DistanceUnit.INCH),
           pinpoint.getYOffset(DistanceUnit.INCH));
   telemetry.addLine("Aguardando inicio...");
   telemetry.update();
  }

  waitForStart();

  if (isStopRequested()) {
   return;
  }

  pinpoint.update();

  targetHeading = getHeading();

  lastTime = System.nanoTime();

  // =================================================
  // CALIBRACAO DA REFERENCIA DA TURRET
  // =================================================

  double rawTurretAngle =
          torre.getCurrentPosition()
                  * 360.0
                  / TICKS_PER_TURRET_REV
                  * ENCODER_SIGN;

  // Define a posicao atual como zero logico.
  turretEncoderOffset = -rawTurretAngle;

  turretCurrentAngle = getTurretAngleFromEncoder();

  previousTurretAngle = turretCurrentAngle;
  previousTurretTime = System.nanoTime();

  turretAngularVelocity = 0.0;

  previousRobotHeading = targetHeading;
  headingLastTime = System.nanoTime();

  captureTurretZero(targetHeading);

  while (opModeIsActive()) {

   pinpoint.update();

   boolean startPressed = gamepad1.start;

   if (startPressed && !previousStart) {

    pinpoint.setPosition(new Pose2D(
            DistanceUnit.INCH,
            133.0,
            9.0,
            AngleUnit.DEGREES,
            0.0
    ));

    pinpoint.update();

    targetHeading = 0.0;
    headingTravado = true;
    medidaAnteriorPid = Double.NaN;
    headingAnteriorDrive = Double.NaN;

    double currentHeading = getHeading();

    turretCurrentAngle = getTurretAngleFromEncoder();

    captureTurretZero(currentHeading);

    previousRobotHeading = currentHeading;
    headingLastTime = System.nanoTime();

    previousTurretAngle = turretCurrentAngle;
    previousTurretTime = System.nanoTime();

    robotAngularVelocity = 0.0;
    turretAngularVelocity = 0.0;
   }

   previousStart = startPressed;

   double heading = getHeading();

   // Y do gamepad 1: recupera a torre e alinha com a frente atual do robo.
   // Deteccao de borda evita repetir a calibracao enquanto o botao estiver pressionado.
   boolean yPressed = gamepad1.y && !previousGamepad1Y;
   if (yPressed) {
    recoverTurret(heading);
   }
   previousGamepad1Y = gamepad1.y;

   atualizarBateria();

   driveFieldCentric(heading);

   controlTurret(heading);

   intake();

   sendTelemetry(heading);

   sleep(10);
  }

  fl.setPower(0);
  fr.setPower(0);
  bl.setPower(0);
  br.setPower(0);

  torre.setPower(0);

  shooter.setPower(0);
  intake.setPower(0);
  transfer.setPower(0);
 }

 // =====================================================
 // CONFIGURACAO DO PINPOINT
 // =====================================================
 //
 // Usa os MESMOS valores do pedro/Constants (uma fonte só de verdade):
 // offsets dos pods, tipo de pod e direção dos encoders.
 //
 // De propósito NÃO chama resetPosAndIMU() nem recalibrateIMU():
 // o TeleOp precisa continuar com a posição e o heading que o autônomo
 // deixou. O heading vem do giroscópio do próprio Pinpoint; os pods
 // só afetam X e Y (que aqui são usados só na telemetria).

 private void configurarPinpoint() {

  PinpointConfig cfg = Constants.localizerConfig;

  pinpoint.setOffsets(
          cfg.xPodOffset.get(),
          cfg.yPodOffset.get(),
          cfg.offsetUnits.get());

  OptionalDouble ticksPorUnidade = cfg.ticksPerUnit.get();

  if (ticksPorUnidade != null && ticksPorUnidade.isPresent()) {
   pinpoint.setEncoderResolution(
           ticksPorUnidade.getAsDouble(),
           cfg.encoderResolutionUnit.get());
  } else {
   pinpoint.setEncoderResolution(cfg.podType.get());
  }

  pinpoint.setEncoderDirections(
          cfg.xPodDirection.get(),
          cfg.yPodDirection.get());
 }

 // =====================================================
 // RECUPERACAO DA TORRE PELO Y DO GAMEPAD 1
 // =====================================================

 private void recoverTurret(double headingDeg) {

  // Cancela qualquer desenrolamento/falha anterior.
  turretUnwinding = false;
  unwindFault = false;
  unwindCompletedLatch = true;

  // Preserva a leitura real do encoder; nao altera turretEncoderOffset.
  turretCurrentAngle = getTurretAngleFromEncoder();

  // O Y manda a torre para o mesmo heading absoluto do B.
  // No driveFieldCentric(), o B define targetHeading = -90 graus.
  // Assim, a torre mira para -90 graus no campo, independentemente
  // da direcao atual do robo.
  double recoveryFieldAngle = -90.0;

  turretZeroFieldAngle = normalizeAngle(
          recoveryFieldAngle - TURRET_ZERO_OFFSET_DEG);

  desiredTurretFieldAngle = turretZeroFieldAngle;
  turretPresetOffset = 0.0;
  turretZeroInitialized = true;

  // Converte o alvo absoluto para o angulo relativo da torre
  // em relacao ao heading atual do robo.
  double relativeTarget = normalizeAngle(
          desiredTurretFieldAngle
                  - (headingDeg * HEADING_SIGN)
                  + TURRET_ZERO_OFFSET_DEG);

  turretTargetAngle = findClosestLegalTurretAngle(
          relativeTarget,
          turretCurrentAngle);

  turretError = turretTargetAngle - turretCurrentAngle;
  selectedTurretPreset = "Recuperacao Y: heading -90 graus (B)";

  // Reinicia as estimativas de velocidade para evitar derivativo falso.
  long now = System.nanoTime();
  previousTurretAngle = turretCurrentAngle;
  previousTurretTime = now;
  turretAngularVelocity = 0.0;

  // Limpa dados do desenrolamento anterior.
  unwindStartTime = 0;
  unwindDirection = 0.0;
 }

 // =====================================================
 // CAPTURA DO ZERO DINAMICO
 // =====================================================

 private void captureTurretZero(double headingDeg) {

  turretCurrentAngle = getTurretAngleFromEncoder();

  turretZeroFieldAngle = normalizeAngle(
          headingDeg * HEADING_SIGN
                  + turretCurrentAngle
                  - TURRET_ZERO_OFFSET_DEG
  );

  turretPresetOffset = 0.0;

  turretZeroInitialized = true;

  desiredTurretFieldAngle = turretZeroFieldAngle;

  turretTargetAngle = turretCurrentAngle;
  turretError = 0.0;

  selectedTurretPreset = "Zero capturado";
 }

 // =====================================================
 // FIELD-CENTRIC
 // =====================================================

 public void driveFieldCentric(double headingDeg) {

  long now = System.nanoTime();
  double dt = (now - lastTime) / 1_000_000_000.0;
  if (dt <= 0.0 || dt > 0.25) dt = 0.01;
  lastTime = now;
  double agora = now / 1_000_000_000.0;

  // velocidade angular (para a trava inteligente), com filtro simples
  if (!Double.isNaN(headingAnteriorDrive)) {
   double w = normalizeAngle(headingDeg - headingAnteriorDrive) / dt;
   velAngularDrive = 0.7 * velAngularDrive + 0.3 * w;
  }
  headingAnteriorDrive = headingDeg;

  // Atenção: os nomes estão trocados (ver CLAUDE.md): forwardField anda de
  // LADO e strafeField anda para FRENTE. Os sticks também, e o piloto não sente.
  double forwardField = gamepad1.left_stick_x;
  double strafeField = gamepad1.left_stick_y;
  double manualTurn = gamepad1.right_stick_x;
  // decidido ANTES da curva: um toque leve no stick continua sendo giro
  boolean girando = Math.abs(manualTurn) > ZONA_MORTA_STICK;

  // ---------- curva do stick ----------
  double mag = Math.hypot(forwardField, strafeField);
  if (mag < ZONA_MORTA_STICK) {
   forwardField = 0.0; strafeField = 0.0; mag = 0.0;
  } else if (CURVA_STICK) {
   // curva aplicada ao TAMANHO do vetor: mantém a direção pedida
   double m = Math.min(1.0, mag);
   double escalaCurva = Math.pow(m, CURVA_EXPOENTE) / mag;
   forwardField *= escalaCurva;
   strafeField *= escalaCurva;
  }
  if (CURVA_STICK && girando) {
   manualTurn = Math.signum(manualTurn) * Math.pow(Math.abs(manualTurn), CURVA_EXPOENTE);
  }

  // ---------- field-centric ----------
  double headingRad = Math.toRadians(headingDeg);
  double forwardRobot = forwardField * Math.cos(headingRad) - strafeField * Math.sin(headingRad);
  double strafeRobot = forwardField * Math.sin(headingRad) + strafeField * Math.cos(headingRad);

  if (COMPENSAR_STRAFE) {
   forwardRobot *= MULT_FORWARD_ROBOT;
   strafeRobot *= MULT_STRAFE_ROBOT;
  }

  // ---------- heading ----------
  if (gamepad1.x) { targetHeading = 90.0; headingTravado = true; }
  if (gamepad1.b) { targetHeading = -90.0; headingTravado = true; }
  if (gamepad1.y) { targetHeading = 0.0; headingTravado = true; }
  if (gamepad1.a) { targetHeading = 180.0; headingTravado = true; }

  double correction = 0.0;

  if (girando) {
   headingTravado = false;
   tUltimoGiro = agora;
   medidaAnteriorPid = Double.NaN;
  } else if (!headingTravado) {
   boolean podeTravar;
   if (TRAVA_INTELIGENTE) {
    double desdeSoltou = agora - tUltimoGiro;
    podeTravar = (desdeSoltou >= TRAVA_ATRASO_S && Math.abs(velAngularDrive) < TRAVA_VEL_ANGULAR)
            || desdeSoltou >= TRAVA_TEMPO_MAX_S;
   } else {
    podeTravar = true;   // antigo: trava no mesmo instante
   }
   if (podeTravar) {
    targetHeading = headingDeg;
    headingTravado = true;
    medidaAnteriorPid = Double.NaN;
   }
  }

  if (headingTravado && !girando) {
   double error = normalizeAngle(targetHeading - headingDeg);
   if (Math.abs(error) > DEAD_ZONE_HEADING) {
    // derivada da MEDIDA (sem "chute" quando o alvo muda pelos botões)
    double derivative = Double.isNaN(medidaAnteriorPid) ? 0.0
            : -normalizeAngle(headingDeg - medidaAnteriorPid) / dt;
    correction = kP * error + kD * derivative;
   }
   medidaAnteriorPid = headingDeg;
  }

  double limite = MAX_HEADING_CORRECTION;
  if (PRIORIZAR_TRANSLACAO && mag > 0.1) limite = MAX_CORRECAO_ANDANDO;
  correction = Math.max(-limite, Math.min(limite, correction));

  double turn = girando ? manualTurn * TURN_SPEED : -correction;

  // ---------- mixagem ----------
  double flPower = forwardRobot - strafeRobot + turn;
  double frPower = forwardRobot + strafeRobot + turn;
  double blPower = forwardRobot + strafeRobot - turn;
  double brPower = forwardRobot - strafeRobot - turn;

  double denominator = Math.max(1.0,
          Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)),
                  Math.max(Math.abs(blPower), Math.abs(brPower))));

  // ---------- compensação de bateria ----------
  fatorBateriaDrive = 1.0;
  if (COMPENSAR_BATERIA_DRIVE && tensaoBateria > 6.0) {
   fatorBateriaDrive = Math.min(FATOR_BATERIA_MAX_DRIVE, TENSAO_NOMINAL_DRIVE / tensaoBateria);
  }
  double escala = DRIVE_SPEED * fatorBateriaDrive;

  flPower = flPower / denominator * escala;
  frPower = frPower / denominator * escala;
  blPower = blPower / denominator * escala;
  brPower = brPower / denominator * escala;
  // se passou de 1, divide as 4 rodas pelo mesmo número: mantém a DIREÇÃO
  double maior = Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)),
          Math.max(Math.abs(blPower), Math.abs(brPower)));
  if (maior > 1.0) {
   flPower /= maior; frPower /= maior; blPower /= maior; brPower /= maior;
  }

  fl.setPower(flPower);
  fr.setPower(frPower);
  bl.setPower(blPower);
  br.setPower(brPower);
 }

 // =====================================================
 // MEDICOES DA TURRET
 // =====================================================

 private void updateTurretMeasurements(long now, double headingDeg) {

  turretCurrentAngle = getTurretAngleFromEncoder();

  double turretDt =
          (now - previousTurretTime) / 1_000_000_000.0;

  if (turretDt > 0.005 && turretDt < 0.25) {

   turretAngularVelocity =
           (turretCurrentAngle - previousTurretAngle) / turretDt;

  } else {
   turretAngularVelocity = 0.0;
  }

  previousTurretAngle = turretCurrentAngle;
  previousTurretTime = now;

  double headingDt =
          (now - headingLastTime) / 1_000_000_000.0;

  if (headingDt > 0.005 && headingDt < 0.25) {

   double headingDifference =
           normalizeAngle(headingDeg - previousRobotHeading);

   robotAngularVelocity = headingDifference / headingDt;

  } else {
   robotAngularVelocity = 0.0;
  }

  previousRobotHeading = headingDeg;
  headingLastTime = now;
 }

 // =====================================================
 // CONTROLE PRINCIPAL DA TURRET
 // =====================================================

 public void controlTurret(double headingDeg) {

  long now = System.nanoTime();

  updateTurretMeasurements(now, headingDeg);

  if (!turretZeroInitialized) {
   captureTurretZero(headingDeg);
  }

  // =================================================
  // SELECAO DOS PRESETS
  // Prioridade para os D-pads.
  // =================================================

  boolean dpadUp = gamepad2.left_bumper;
  boolean dpadLeft = gamepad2.right_bumper;
  boolean dpadRight = gamepad2.left_trigger_pressed;

  oppositePresetActive = dpadUp || dpadLeft || dpadRight;

  if (dpadUp) {

   turretPresetOffset = TURRET_DPAD_UP;
   selectedTurretPreset = "D-pad cima (180 graus)";
  } else if (dpadLeft) {

   turretPresetOffset = TURRET_DPAD_LEFT;
   selectedTurretPreset = "D-pad esquerda (+150 graus)";
  } else if (dpadRight) {

   turretPresetOffset = TURRET_DPAD_RIGHT;
   selectedTurretPreset = "D-pad direita (-150 graus)";
  } else if (gamepad2.x) {

   turretPresetOffset = TURRET_ANGLE_X;
   selectedTurretPreset = "X (-30 graus)";

  } else if (gamepad2.b) {

   turretPresetOffset = TURRET_ANGLE_B;
   selectedTurretPreset = "B (+30 graus)";

  } else {

   turretPresetOffset = TURRET_ANGLE_Y;

   if (gamepad2.y) {
    selectedTurretPreset = "Y (0 graus)";
   } else {
    selectedTurretPreset = "Retorno ao zero";
   }
  }

  desiredTurretFieldAngle = normalizeAngle(
          turretZeroFieldAngle + turretPresetOffset);

  // Alvo relativo ao robo.
  double relativeDesired = normalizeAngle(
          desiredTurretFieldAngle
                  - (headingDeg * HEADING_SIGN)
                  + TURRET_ZERO_OFFSET_DEG);

  // =================================================
  // MODO ESPECIAL DO D-PAD
  // Ignora desenrolamento e limites logicos.
  // =================================================

  if (oppositePresetActive) {

   // Interrompe um desenrolamento que estava em andamento.
   // Nao altera o offset do encoder, pois a volta nao foi concluida.
   turretUnwinding = false;

   // Encontra a representacao equivalente mais proxima,
   // sem obrigar o alvo a ficar entre -180 e +180.
   turretTargetAngle = findClosestEquivalentTurretAngle(
           relativeDesired,
           turretCurrentAngle);

   turretError = turretTargetAngle - turretCurrentAngle;

   // PID normal, mas sem protecao de limites.
   applyTurretPID(false);

   return;
  }

  // =================================================
  // MODO NORMAL
  // =================================================

  // Falha no desenrolamento.
  if (unwindFault) {

   turretPower = 0.0;
   torre.setPower(0.0);

   return;
  }

  // Desenrolamento em andamento.
  if (turretUnwinding) {

   executeTurretUnwind(now);

   return;
  }

  turretTargetAngle = findClosestLegalTurretAngle(
          relativeDesired,
          turretCurrentAngle);

  turretError = turretTargetAngle - turretCurrentAngle;

  // Rearme do desenrolamento.
  if (turretCurrentAngle <
          TURRET_MAX_ANGLE
                  - UNWIND_TRIGGER_MARGIN_DEG
                  - UNWIND_REARM_DISTANCE_DEG
          &&
          turretCurrentAngle >
                  TURRET_MIN_ANGLE
                          + UNWIND_TRIGGER_MARGIN_DEG
                          + UNWIND_REARM_DISTANCE_DEG) {

   unwindCompletedLatch = false;
  }

  // Deteccao antecipada dos limites.
  boolean upperLimitRequested =
          turretCurrentAngle >=
                  TURRET_MAX_ANGLE - UNWIND_TRIGGER_MARGIN_DEG
                  &&
                  turretTargetAngle >=
                          TURRET_MAX_ANGLE - UNWIND_TRIGGER_MARGIN_DEG
                  &&
                  turretError >= -TURRET_TOLERANCE_DEG;

  boolean lowerLimitRequested =
          turretCurrentAngle <=
                  TURRET_MIN_ANGLE + UNWIND_TRIGGER_MARGIN_DEG
                  &&
                  turretTargetAngle <=
                          TURRET_MIN_ANGLE + UNWIND_TRIGGER_MARGIN_DEG
                  &&
                  turretError <= TURRET_TOLERANCE_DEG;

  if (!unwindCompletedLatch
          && (upperLimitRequested || lowerLimitRequested)) {

   startTurretUnwind(upperLimitRequested);

   executeTurretUnwind(System.nanoTime());

   return;
  }

  // PID normal com protecao dos limites.
  applyTurretPID(true);
 }

 // =====================================================
 // PID DA TURRET
 // =====================================================

 private void applyTurretPID(boolean useLimits) {

  double pidOutput =
          (TURRET_KP * turretError)
                  - (TURRET_KD * turretAngularVelocity);

  double output = pidOutput;

  if (Math.abs(turretError) <= TURRET_TOLERANCE_DEG
          && Math.abs(turretAngularVelocity) < 2.0) {

   output = 0.0;

  } else {

   output = Math.max(
           -TURRET_MAX_POWER,
           Math.min(TURRET_MAX_POWER, output));

   if (Math.signum(output) == Math.signum(turretError)
           && Math.abs(turretError) > TURRET_TOLERANCE_DEG
           && Math.abs(output) > 0.001
           && Math.abs(output) < TURRET_MIN_POWER) {

    output = Math.signum(output) * TURRET_MIN_POWER;
   }
  }

  // Protecao dos limites somente no modo normal.
  if (useLimits) {

   if ((turretCurrentAngle >= TURRET_MAX_ANGLE && output > 0)
           ||
           (turretCurrentAngle <= TURRET_MIN_ANGLE && output < 0)) {

    output = 0.0;
   }
  }

  turretPower = output * TURRET_MOTOR_SIGN;

  torre.setPower(turretPower);
 }

 // =====================================================
 // ANGULO EQUIVALENTE MAIS PROXIMO
 // SEM LIMITES DE ±180 GRAUS
 // =====================================================

 private double findClosestEquivalentTurretAngle(
         double normalizedTarget,
         double currentAngle) {

  double turns = Math.round(
          (currentAngle - normalizedTarget) / 360.0);

  return normalizedTarget + (360.0 * turns);
 }

 // =====================================================
 // INICIO DO DESENROLAMENTO
 // =====================================================

 private void startTurretUnwind(boolean upperLimit) {

  turretUnwinding = true;

  unwindStartAngle = turretCurrentAngle;

  unwindDirection = upperLimit ? -1.0 : 1.0;

  unwindTargetAngle =
          unwindStartAngle + (360.0 * unwindDirection);

  unwindStartTime = System.nanoTime();

  turretTargetAngle = unwindTargetAngle;

  turretError = unwindTargetAngle - turretCurrentAngle;
 }

 // =====================================================
 // EXECUCAO DO DESENROLAMENTO
 // =====================================================

 private void executeTurretUnwind(long now) {

  turretCurrentAngle = getTurretAngleFromEncoder();

  double dt =
          (now - previousTurretTime) / 1_000_000_000.0;

  if (dt > 0.005 && dt < 0.25) {

   turretAngularVelocity =
           (turretCurrentAngle - previousTurretAngle) / dt;

  } else if (dt >= 0.25) {

   turretAngularVelocity = 0.0;
  }

  previousTurretAngle = turretCurrentAngle;
  previousTurretTime = now;

  turretTargetAngle = unwindTargetAngle;

  turretError = unwindTargetAngle - turretCurrentAngle;

  double elapsedSeconds =
          (now - unwindStartTime) / 1_000_000_000.0;

  // Timeout.
  if (elapsedSeconds > UNWIND_TIMEOUT_SECONDS) {

   turretUnwinding = false;
   unwindFault = true;

   turretPower = 0.0;
   torre.setPower(0.0);

   return;
  }

  // Conclusao do desenrolamento.
  boolean positionReached =
          Math.abs(turretError) <= UNWIND_TOLERANCE_DEG;

  boolean velocityLow =
          Math.abs(turretAngularVelocity) <= UNWIND_STOP_VELOCITY;

  if (positionReached && velocityLow) {

   torre.setPower(0.0);
   turretPower = 0.0;

   // Corrige a referencia logica apos os 360 graus.
   turretEncoderOffset -= unwindDirection * 360.0;

   turretUnwinding = false;
   unwindCompletedLatch = true;
   unwindCount++;

   turretCurrentAngle = getTurretAngleFromEncoder();

   previousTurretAngle = turretCurrentAngle;
   previousTurretTime = now;
   turretAngularVelocity = 0.0;

   // Recalcula o alvo normal usando o zero dinamico.
   double heading = getHeading();

   double relativeDesired = normalizeAngle(
           desiredTurretFieldAngle
                   - heading * HEADING_SIGN
                   + TURRET_ZERO_OFFSET_DEG);

   turretTargetAngle = findClosestLegalTurretAngle(
           relativeDesired,
           turretCurrentAngle);

   turretError = turretTargetAngle - turretCurrentAngle;

   return;
  }

  // Controle PD com desaceleracao progressiva.
  double distancia = Math.abs(turretError);

  double maxPower;

  if (distancia > 45.0) {
   maxPower = 0.30;
  } else if (distancia > 15.0) {
   maxPower = 0.15;
  } else if (distancia > 5.0) {
   maxPower = 0.08;
  } else {
   maxPower = 0.05;
  }

  double output =
          (TURRET_KP * turretError)
                  - (TURRET_KD * turretAngularVelocity);

  output = Math.max(
          -maxPower,
          Math.min(maxPower, output));

  if (distancia > 5.0
          && Math.signum(output) == Math.signum(turretError)
          && Math.abs(output) < TURRET_MIN_POWER) {

   output = Math.signum(turretError) * TURRET_MIN_POWER;
  }

  turretPower = output * TURRET_MOTOR_SIGN;

  torre.setPower(turretPower);
 }

 // =====================================================
 // ESCOLHA DO ANGULO LEGAL MAIS PROXIMO
 // =====================================================

 private double findClosestLegalTurretAngle(
         double normalizedTarget,
         double currentAngle) {

  double bestCandidate = 0.0;
  double bestDistance = Double.POSITIVE_INFINITY;

  boolean foundInsideLimits = false;

  for (int turn = -2; turn <= 2; turn++) {

   double candidate = normalizedTarget + (360.0 * turn);

   if (candidate >= TURRET_MIN_ANGLE
           && candidate <= TURRET_MAX_ANGLE) {

    double distance = Math.abs(candidate - currentAngle);

    if (distance < bestDistance) {

     bestDistance = distance;
     bestCandidate = candidate;

     foundInsideLimits = true;
    }
   }
  }

  if (foundInsideLimits) {
   return bestCandidate;
  }

  double toMin = Math.abs(TURRET_MIN_ANGLE - currentAngle);
  double toMax = Math.abs(TURRET_MAX_ANGLE - currentAngle);

  return (toMin <= toMax)
          ? TURRET_MIN_ANGLE
          : TURRET_MAX_ANGLE;
 }

 // =====================================================
 // TELEMETRIA
 // =====================================================

 public void sendTelemetry(double headingDeg) {

  double robotX = pinpoint.getPosX(DistanceUnit.INCH);
  double robotY = pinpoint.getPosY(DistanceUnit.INCH);

  double velocidadeAtual = shooter.getVelocity();

  double erroShooter = shooterTargetVelocity - velocidadeAtual;

  telemetry.addLine("=== FIELD-CENTRIC ===");

  telemetry.addData("Heading", "%.2f deg", headingDeg);
  telemetry.addData("Heading alvo", "%.2f deg", targetHeading);
  telemetry.addData("Heading travado / vel. angular", "%s / %.0f graus/s", headingTravado, velAngularDrive);
  telemetry.addData("Drive: fator bateria", "x%.2f", fatorBateriaDrive);

  telemetry.addData("Posicao X", "%.2f in", robotX);
  telemetry.addData("Posicao Y", "%.2f in", robotY);

  telemetry.addLine("=== ZERO DINAMICO ===");

  telemetry.addData("Zero no campo", "%.2f deg", turretZeroFieldAngle);
  telemetry.addData("Deslocamento selecionado", "%.2f deg", turretPresetOffset);
  telemetry.addData("Angulo desejado no campo", "%.2f deg", desiredTurretFieldAngle);
  telemetry.addData("Preset", selectedTurretPreset);

  telemetry.addLine("=== CONTROLE DA TURRET ===");

  telemetry.addData("Encoder torre", torre.getCurrentPosition());
  telemetry.addData("Offset encoder", "%.2f", turretEncoderOffset);
  telemetry.addData("Angulo atual", "%.2f deg", turretCurrentAngle);
  telemetry.addData("Angulo alvo", "%.2f deg", turretTargetAngle);
  telemetry.addData("Erro torre", "%.2f deg", turretError);
  telemetry.addData("Velocidade angular torre", "%.2f deg/s", turretAngularVelocity);
  telemetry.addData("Velocidade angular robo", "%.2f deg/s", robotAngularVelocity);
  telemetry.addData("Potencia torre", "%.3f", turretPower);

  telemetry.addLine("=== DESENROLAMENTO ===");

  telemetry.addData("Desenrolando", turretUnwinding);
  telemetry.addData("Desenrolamento concluido", unwindCompletedLatch);
  telemetry.addData("Falha no desenrolamento", unwindFault);
  telemetry.addData("Angulo inicial da volta", "%.2f deg", unwindStartAngle);
  telemetry.addData("Alvo da volta", "%.2f deg", unwindTargetAngle);
  telemetry.addData("Direcao da volta", "%.0f", unwindDirection);
  telemetry.addData("Voltas concluidas", unwindCount);
  telemetry.addData("Modo D-pad ativo", oppositePresetActive);

  telemetry.addLine("=== SHOOTER / INTAKE ===");

  telemetry.addData("Shooter ligado", shooterEnabled);
  telemetry.addData("Intake ligado", intakeEnabled);
  telemetry.addData("Velocidade desejada", "%.1f ticks/s", shooterTargetVelocity);
  telemetry.addData("Velocidade atual", "%.1f ticks/s", velocidadeAtual);
  telemetry.addData("Erro shooter", "%.1f ticks/s", erroShooter);
  telemetry.addData("PIDF P/I/D/F", "%.2f / %.2f / %.2f / %.2f", P, I, D, F);
  telemetry.addData("Bateria / F enviado", "%.2f V / %.2f", tensaoBateria, fEnviadoAoHub);
  telemetry.addData("Shooter controlado", controlado != null);
  if (controlado != null) {
   telemetry.addData("Integral lenta", "%.4f", controlado.getIntegral());
   telemetry.addData("Encoder shooter falhou", controlado.encoderFalhou());
  }

  telemetry.update();

  TelemetryPacket packet = new TelemetryPacket();

  packet.put("Heading", headingDeg);
  packet.put("Heading alvo", targetHeading);
  packet.put("Heading travado", headingTravado);
  packet.put("Drive fator bateria", fatorBateriaDrive);

  packet.put("Robot X", robotX);
  packet.put("Robot Y", robotY);

  packet.put("Zero dinamico campo", turretZeroFieldAngle);
  packet.put("Deslocamento preset", turretPresetOffset);
  packet.put("Preset turret", selectedTurretPreset);

  packet.put("Turret angulo campo", desiredTurretFieldAngle);
  packet.put("Turret angulo atual", turretCurrentAngle);
  packet.put("Turret angulo alvo", turretTargetAngle);
  packet.put("Turret erro", turretError);

  packet.put("Turret velocidade angular", turretAngularVelocity);
  packet.put("Robo velocidade angular", robotAngularVelocity);
  packet.put("Turret potencia", turretPower);

  packet.put("Desenrolando", turretUnwinding);
  packet.put("Desenrolamento concluido", unwindCompletedLatch);
  packet.put("Falha desenrolamento", unwindFault);
  packet.put("Voltas concluidas", unwindCount);

  packet.put("Encoder offset", turretEncoderOffset);

  packet.put("Desenrolamento angulo inicial", unwindStartAngle);
  packet.put("Desenrolamento angulo alvo", unwindTargetAngle);

  packet.put("Modo D-pad ativo", oppositePresetActive);

  packet.put("Shooter ligado", shooterEnabled);
  packet.put("Intake ligado", intakeEnabled);

  packet.put("Shooter velocidade atual", velocidadeAtual);
  packet.put("Shooter velocidade desejada", shooterTargetVelocity);
  packet.put("Shooter erro", erroShooter);
  packet.put("Shooter bateria V", tensaoBateria);
  packet.put("Shooter F enviado", fEnviadoAoHub);

  dashboard.sendTelemetryPacket(packet);
 }

 // =====================================================
 // UTILITARIOS
 // =====================================================

 private double getTurretAngleFromEncoder() {

  int encoderTicks = torre.getCurrentPosition();

  double rawAngle =
          encoderTicks * 360.0
                  / TICKS_PER_TURRET_REV
                  * ENCODER_SIGN;

  return rawAngle + turretEncoderOffset;
 }

 public double getHeading() {

  return Math.toDegrees(
          pinpoint.getHeading(AngleUnit.RADIANS));
 }

 private double normalizeAngle(double angle) {

  while (angle > 180.0) {
   angle -= 360.0;
  }

  while (angle < -180.0) {
   angle += 360.0;
  }

  return angle;
 }

 // =====================================================
 // PIDF DO SHOOTER (só envia quando muda)
 // =====================================================

 // Bateria: lida a cada 10 ciclos e filtrada (cai por instantes quando o robô
 // arranca ou a cada bola). Uma leitura só para o drive e o shooter.
 private void atualizarBateria() {
  if (sensorBateria == null) {
   sensorBateria = hardwareMap.voltageSensor.iterator().next();
   double v0 = sensorBateria.getVoltage();
   if (v0 > 6.0) tensaoBateria = v0;
  }
  if (++ciclosBateria % 10 == 0) {
   double v = sensorBateria.getVoltage();
   if (v > 6.0) tensaoBateria = 0.8 * tensaoBateria + 0.2 * v;
  }
 }

 private void aplicarPidfSeMudou() {

  double fDesejado = F;
  if (COMPENSAR_BATERIA_SHOOTER && tensaoBateria > 6.0) {
   fDesejado = F * Math.min(FATOR_BATERIA_MAX_SHOOTER,
           TENSAO_NOMINAL_SHOOTER / tensaoBateria);
  }

  boolean fMudou = Double.isNaN(fEnviadoAoHub)
          || Math.abs(fDesejado - fEnviadoAoHub) > F_MUDANCA_MINIMA;

  if (P == pidfEnviadoP && I == pidfEnviadoI
          && D == pidfEnviadoD && F == pidfEnviadoF && !fMudou) {
   return;
  }

  pidf = new PIDFCoefficients(P, I, D, fDesejado);
  fEnviadoAoHub = fDesejado;

  shooter.setPIDFCoefficients(
          DcMotor.RunMode.RUN_USING_ENCODER,
          pidf);

  pidfEnviadoP = P;
  pidfEnviadoI = I;
  pidfEnviadoD = D;
  pidfEnviadoF = F;
 }

 // =====================================================
 // INTAKE, TRANSFER E SHOOTER
 // =====================================================

 public void intake() {

  // BUG CORRIGIDO: os presets do D-pad (LB/RB/LT) chamavam setVelocity dentro
  // do controlTurret(), mas logo depois, no mesmo ciclo, este intake() via
  // Y/X/B soltos e mandava setVelocity(0). A roda nunca girava.
  // Agora o D-pad entra aqui, num lugar só, com a mesma prioridade da torre.
  shooterEnabled =
          gamepad2.y || gamepad2.x || gamepad2.b || oppositePresetActive;

  intakeEnabled = gamepad2.a;

  shooterTargetVelocity = 0.0;

  if (oppositePresetActive) {

   shooterTargetVelocity = SHOOTER_VELOCITY;

  } else if (gamepad2.y) {

   shooterTargetVelocity = VELOCIDADE_Y;

  } else if (gamepad2.x || gamepad2.b) {

   shooterTargetVelocity = VELOCIDADE_XB;
  }

  // Antes o PIDF era enviado ao hub em TODO ciclo, o que gasta tempo de
  // comunicação. Agora só é enviado quando P, I, D ou F mudam (Dashboard).
  if (controlado != null) {

   // Controle novo: calcula a potência a cada ciclo
   controlado.setAlvo(shooterEnabled ? shooterTargetVelocity : 0.0);
   controlado.update();

  } else {

   aplicarPidfSeMudou();

   if (shooterEnabled) {
    shooter.setVelocity(shooterTargetVelocity);
   } else {
    shooter.setVelocity(0.0);
   }
  }

  if (intakeEnabled) {

   intake.setPower(INTAKE_VELOCITY);
   transfer.setPower(1.0);

  } else if (gamepad1.right_bumper) {

   intake.setPower(0.8);
   transfer.setPower(-1.0);

  } else if (gamepad1.left_bumper) {

   intake.setPower(-0.8);
   transfer.setPower(-1.0);

  } else {

   intake.setPower(0.0);
   transfer.setPower(0.0);
  }

  if (gamepad1.left_trigger_pressed) {

   flower.setPosition(0.45);
   flower1.setPosition(0.45);
  }

  if (gamepad1.right_trigger_pressed) {

   flower.setPosition(0);
   flower1.setPosition(0);

  }

 }
}

