package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@TeleOp(name = "TesteTorre", group = "Testes")
public class TesteTorre extends LinearOpMode {

    // =====================================================
    // MOTORES
    // =====================================================

    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx torre;
    private GoBildaPinpointDriver pinpoint;

    private FtcDashboard dashboard;

    // =====================================================
    // CONFIGURACOES DO FIELD-CENTRIC
    // =====================================================

    public static double DRIVE_SPEED = 0.65;
    public static double TURN_SPEED = 0.65;

    public static double kP = 0.039;
    public static double kI = 0.0;
    public static double kD = 0.003;

    public static double DEAD_ZONE_HEADING = 0.5;
    public static double MAX_HEADING_CORRECTION = 0.8;

    // =====================================================
    // CONFIGURACOES DOS DOIS ALVOS
    // =====================================================

    public static double TARGET_A_X = 72.0;
    public static double TARGET_A_Y = 72.0;

    public static double TARGET_B_X = 72.0;
    public static double TARGET_B_Y = 72.0;

    // Abaixo de 70 = A
    // 70 ou acima = B
    public static double TARGET_SIDE_SWITCH_Y = 70.0;

    // =====================================================
    // CONFIGURACOES DA TORRE
    // =====================================================

    // REV HD Hex + UltraPlanetary 5:1.
    public static double TICKS_PER_TURRET_REV = 720;

    public static double TURRET_KP = 0.025;
    public static double TURRET_MAX_POWER = 0.55;
    public static double TURRET_MIN_POWER = 0.10;
    public static double TURRET_TOLERANCE_DEG = 1.0;

    // Feedforward da torre.
    public static double TURRET_HEADING_FEEDFORWARD = 0.012;
    public static double TURRET_MAX_FEEDFORWARD = 0.45;
    public static double TURRET_FEEDFORWARD_SIGN = 1.0;

    public static double HEADING_SIGN = 1.0;

    public static double TURRET_ZERO_OFFSET_DEG = 0.0;

    public static double TURRET_MIN_ANGLE = -150.0;
    public static double TURRET_MAX_ANGLE = 150.0;

    public static double ENCODER_SIGN = 1.0;
    public static double TURRET_MOTOR_SIGN = 1.0;

    public static double TURRET_TEST_POWER = 0.20;

    // =====================================================
    // ESTADO DO PID DE HEADING
    // =====================================================

    private double targetHeading = 0.0;
    private double integralSum = 0.0;
    private double previousError = 0.0;
    private long lastTime = 0;

    // =====================================================
    // ESTADO DA TORRE
    // =====================================================

    private int turretZeroTicks = 0;
    private boolean previousY = false;
    private boolean previousStart = false;

    private double turretCurrentAngle = 0.0;
    private double turretTargetAngle = 0.0;
    private double turretError = 0.0;
    private double turretPower = 0.0;
    private double targetBearingField = 0.0;

    private double deltaX = 0.0;
    private double deltaY = 0.0;

    private double activeTargetX = 72.0;
    private double activeTargetY = 72.0;

    private String activeTargetSide = "A";

    private double distanceToA = 0.0;
    private double distanceToB = 0.0;

    // Feedforward.
    private double previousRobotHeading = 0.0;
    private double robotAngularVelocity = 0.0;
    private double turretFeedforward = 0.0;
    private long headingLastTime = 0;

    // =====================================================
    // INICIO
    // =====================================================

    @Override
    public void runOpMode() {

        fl = hardwareMap.get(DcMotorEx.class, "superiorEsquerdo");
        fr = hardwareMap.get(DcMotorEx.class, "superiorDireito");
        bl = hardwareMap.get(DcMotorEx.class, "inferiorEsquerdo");
        br = hardwareMap.get(DcMotorEx.class, "inferiorDireito");

        torre = hardwareMap.get(DcMotorEx.class, "torre");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        dashboard = FtcDashboard.getInstance();

        // Direcao dos motores.
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        // Freio.
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        torre.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        torre.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pinpoint.update();

        telemetry.addLine("Field-centric + torre");
        telemetry.addLine("Verifique os sentidos dos motores.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        pinpoint.update();

        targetHeading = getHeading();
        lastTime = System.nanoTime();

        previousRobotHeading = targetHeading;
        headingLastTime = System.nanoTime();

        while (opModeIsActive()) {

            pinpoint.update();

            // START redefine a frente do robo.
            boolean startPressed = gamepad1.start;

            if (startPressed && !previousStart) {

                pinpoint.setHeading(0.0, AngleUnit.DEGREES);

                targetHeading = 0.0;
                integralSum = 0.0;
                previousError = 0.0;
            }

            previousStart = startPressed;

            double heading = getHeading();

            driveFieldCentric(heading);

            controlTurret(heading);

            sendTelemetry(heading);

            sleep(10);
        }

        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
        torre.setPower(0);
    }

    // =====================================================
    // FIELD-CENTRIC COM PID DE HEADING
    // =====================================================

    public void driveFieldCentric(double headingDeg) {

        double forwardField = gamepad1.left_stick_x;
        double strafeField = gamepad1.left_stick_y;
        double manualTurn = gamepad1.right_stick_x;

        double headingRad = Math.toRadians(headingDeg);

        double forwardRobot =
                forwardField * Math.cos(headingRad)
                        + strafeField * Math.sin(headingRad);

        double strafeRobot =
                -forwardField * Math.sin(headingRad)
                        + strafeField * Math.cos(headingRad);

        double correction = 0.0;

        long now = System.nanoTime();

        double dt = (now - lastTime) / 1_000_000_000.0;

        if (dt <= 0.0 || dt > 0.25) {
            dt = 0.01;
        }

        if (Math.abs(manualTurn) > 0.05) {

            targetHeading = headingDeg;
            integralSum = 0.0;
            previousError = 0.0;

        } else {

            double error = normalizeAngle(
                    targetHeading - headingDeg);

            if (Math.abs(error) > DEAD_ZONE_HEADING) {

                integralSum += error * dt;

                integralSum = Math.max(
                        -100.0,
                        Math.min(100.0, integralSum));

                double derivative =
                        (error - previousError) / dt;

                correction =
                        kP * error
                                + kI * integralSum
                                + kD * derivative;

            } else {

                integralSum = 0.0;
                correction = 0.0;
            }

            previousError = error;
        }

        lastTime = now;

        correction = Math.max(
                -MAX_HEADING_CORRECTION,
                Math.min(MAX_HEADING_CORRECTION, correction));

        double turn;

        if (Math.abs(manualTurn) > 0.05) {
            turn = manualTurn * TURN_SPEED;
        } else {
            turn = -correction;
        }

        double flPower =
                forwardRobot - strafeRobot + turn;

        double frPower =
                forwardRobot + strafeRobot + turn;

        double blPower =
                forwardRobot + strafeRobot - turn;

        double brPower =
                forwardRobot - strafeRobot - turn;

        double denominator = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(flPower), Math.abs(frPower)),
                        Math.max(Math.abs(blPower), Math.abs(brPower))));

        fl.setPower((flPower / denominator) * DRIVE_SPEED);
        fr.setPower((frPower / denominator) * DRIVE_SPEED);
        bl.setPower((blPower / denominator) * DRIVE_SPEED);
        br.setPower((brPower / denominator) * DRIVE_SPEED);
    }

    // =====================================================
    // CONTROLE DA TORRE
    // =====================================================

    public void controlTurret(double headingDeg) {

        // Mede a velocidade angular do robo.
        long headingNow = System.nanoTime();

        double headingDt =
                (headingNow - headingLastTime) / 1_000_000_000.0;

        if (headingDt > 0.001 && headingDt < 0.25) {

            double headingDifference = normalizeAngle(
                    headingDeg - previousRobotHeading);

            robotAngularVelocity = headingDifference / headingDt;

        } else {

            robotAngularVelocity = 0.0;
        }

        previousRobotHeading = headingDeg;
        headingLastTime = headingNow;

        boolean autoAim = gamepad1.left_bumper;

        // Y zera a referencia do encoder da torre.
        if (gamepad1.y && !previousY) {
            turretZeroTicks = torre.getCurrentPosition();
        }

        previousY = gamepad1.y;

        int encoderTicks = torre.getCurrentPosition();

        turretCurrentAngle =
                (encoderTicks - turretZeroTicks)
                        * 360.0 / TICKS_PER_TURRET_REV
                        * ENCODER_SIGN;

        // Controle manual da torre com A.
        if (!autoAim && gamepad1.a) {

            turretFeedforward = 0.0;

            turretPower =
                    TURRET_TEST_POWER * TURRET_MOTOR_SIGN;

            torre.setPower(turretPower);

            return;
        }

        if (!autoAim) {

            turretFeedforward = 0.0;
            turretPower = 0.0;

            torre.setPower(0.0);

            return;
        }

        // =================================================
        // POSICAO DO ROBO
        // =================================================

        double robotX = pinpoint.getPosX(DistanceUnit.INCH);

        // Corrige o eixo Y.
        // Agora Y positivo significa andar para frente/subir.
        double robotY = pinpoint.getPosY(DistanceUnit.INCH);

        // =================================================
        // DISTANCIA AOS DOIS PONTOS
        // =================================================

        distanceToA = Math.hypot(
                TARGET_A_X - robotX,
                TARGET_A_Y - robotY);

        distanceToB = Math.hypot(
                TARGET_B_X - robotX,
                TARGET_B_Y - robotY);

        // =================================================
        // SELECAO DO LADO A OU B
        // =================================================

        // Y menor que 70: ponto A.
        // Y igual ou maior que 70: ponto B.

        if (robotY < TARGET_SIDE_SWITCH_Y) {

            activeTargetX = TARGET_A_X;
            activeTargetY = TARGET_A_Y;

            activeTargetSide = "A";

        } else {

            activeTargetX = TARGET_B_X;
            activeTargetY = TARGET_B_Y;

            activeTargetSide = "B";
        }

        // =================================================
        // CALCULO DO ANGULO DA TORRE
        // =================================================

        deltaX = activeTargetX - robotX;
        deltaY = activeTargetY - robotY * -1;

        targetBearingField = Math.toDegrees(
                Math.atan2(deltaY, deltaX));

        turretTargetAngle = normalizeAngle(
                targetBearingField
                        - (headingDeg * HEADING_SIGN)
                        + TURRET_ZERO_OFFSET_DEG);

        // Limites mecanicos.
        turretTargetAngle = Math.max(
                TURRET_MIN_ANGLE,
                Math.min(TURRET_MAX_ANGLE, turretTargetAngle));

        turretError = turretTargetAngle - turretCurrentAngle;

        // =================================================
        // PID + FEEDFORWARD
        // =================================================

        double pidOutput = TURRET_KP * turretError;

        turretFeedforward =
                -robotAngularVelocity
                        * HEADING_SIGN
                        * TURRET_HEADING_FEEDFORWARD
                        * TURRET_FEEDFORWARD_SIGN;

        turretFeedforward = Math.max(
                -TURRET_MAX_FEEDFORWARD,
                Math.min(TURRET_MAX_FEEDFORWARD, turretFeedforward));

        double output = pidOutput + turretFeedforward;

        if (Math.abs(turretError) <= TURRET_TOLERANCE_DEG
                && Math.abs(turretFeedforward) < 0.01) {

            output = 0.0;

        } else {

            output = Math.max(
                    -TURRET_MAX_POWER,
                    Math.min(TURRET_MAX_POWER, output));

            if (Math.abs(output) > 0.001
                    && Math.abs(output) < TURRET_MIN_POWER) {

                output = Math.signum(output) * TURRET_MIN_POWER;
            }
        }

        // Protecao dos limites mecanicos.
        if ((turretCurrentAngle >= TURRET_MAX_ANGLE && output > 0)
                || (turretCurrentAngle <= TURRET_MIN_ANGLE && output < 0)) {

            output = 0.0;
        }

        turretPower = output * TURRET_MOTOR_SIGN;

        torre.setPower(turretPower);
    }

    // =====================================================
    // TELEMETRIA
    // =====================================================

    public void sendTelemetry(double headingDeg) {

        double robotX = pinpoint.getPosX(DistanceUnit.INCH);

        // Mesmo sentido de Y usado no calculo da torre.
        double robotY = -pinpoint.getPosY(DistanceUnit.INCH);

        telemetry.addLine("=== FIELD-CENTRIC ===");

        telemetry.addData("Heading", "%.2f deg", headingDeg);
        telemetry.addData("Heading alvo", "%.2f deg", targetHeading);

        telemetry.addData("Posicao X", "%.2f in", robotX);
        telemetry.addData("Posicao Y", "%.2f in", robotY);

        telemetry.addData("START: redefinir frente", gamepad1.start);

        telemetry.addLine("=== SELECAO DOS ALVOS ===");

        telemetry.addData("Alvo ativo", activeTargetSide);
        telemetry.addData("Limite A/B Y", "%.1f in", TARGET_SIDE_SWITCH_Y);

        telemetry.addData(
                "Ponto A X/Y",
                "%.1f / %.1f",
                TARGET_A_X,
                TARGET_A_Y);

        telemetry.addData(
                "Ponto B X/Y",
                "%.1f / %.1f",
                TARGET_B_X,
                TARGET_B_Y);

        telemetry.addData("Distancia ate A", "%.2f in", distanceToA);
        telemetry.addData("Distancia ate B", "%.2f in", distanceToB);

        telemetry.addData(
                "Alvo ativo X/Y",
                "%.1f / %.1f",
                activeTargetX,
                activeTargetY);

        telemetry.addData("Delta X/Y", "%.2f / %.2f", deltaX, deltaY);

        telemetry.addData("Bearing no campo", "%.2f deg", targetBearingField);

        telemetry.addData(
                "Heading usado",
                "%.2f deg",
                headingDeg * HEADING_SIGN);

        telemetry.addData("Heading sign", "%.1f", HEADING_SIGN);

        telemetry.addData(
                "Offset zero torre",
                "%.2f deg",
                TURRET_ZERO_OFFSET_DEG);

        telemetry.addData(
                "Angulo relativo desejado",
                "%.2f deg",
                turretTargetAngle);

        telemetry.addLine("=== TORRE ===");

        telemetry.addData("Auto aim", gamepad1.left_bumper);
        telemetry.addData("Encoder torre", torre.getCurrentPosition());

        telemetry.addData("Angulo atual", "%.2f deg", turretCurrentAngle);
        telemetry.addData("Angulo alvo", "%.2f deg", turretTargetAngle);
        telemetry.addData("Erro torre", "%.2f deg", turretError);

        telemetry.addData("Potencia torre", "%.3f", turretPower);

        telemetry.addData(
                "Velocidade angular robo",
                "%.2f deg/s",
                robotAngularVelocity);

        telemetry.addData(
                "Feedforward torre",
                "%.3f",
                turretFeedforward);

        telemetry.update();

        // =================================================
        // FTC DASHBOARD
        // =================================================

        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Heading", headingDeg);
        packet.put("Heading alvo", targetHeading);

        packet.put("Robot X", robotX);
        packet.put("Robot Y", robotY);

        packet.put("Alvo ativo", activeTargetSide);
        packet.put("Limite Y A/B", TARGET_SIDE_SWITCH_Y);

        packet.put("Alvo X", activeTargetX);
        packet.put("Alvo Y", activeTargetY);

        packet.put("Distancia A", distanceToA);
        packet.put("Distancia B", distanceToB);

        packet.put("Delta X", deltaX);
        packet.put("Delta Y", deltaY);

        packet.put("Bearing campo", targetBearingField);

        packet.put("Heading usado", headingDeg * HEADING_SIGN);
        packet.put("Heading sign", HEADING_SIGN);

        packet.put("Torre angulo atual", turretCurrentAngle);
        packet.put("Torre angulo alvo", turretTargetAngle);
        packet.put("Torre erro", turretError);
        packet.put("Torre potencia", turretPower);

        packet.put("Velocidade angular robo", robotAngularVelocity);
        packet.put("Torre feedforward", turretFeedforward);

        packet.put("Auto aim", gamepad1.left_bumper);

        dashboard.sendTelemetryPacket(packet);
    }

    // =====================================================
    // UTILITARIOS
    // =====================================================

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
}