package org.firstinspires.ftc.teamcode.Testes;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.OptionalDouble;

/*
 * DIAGNOSTICO DO PINPOINT
 *
 * Feito para investigar o problema de 14/12: depois de pilotar um tempo o heading
 * passa a contar errado (robo gira 90 graus e o heading muda ~1), continua errado
 * ao reiniciar o codigo e so volta ao normal desligando o robo.
 *
 * IMPORTANTE: este diagnostico NAO reseta nem recalibra o Pinpoint sozinho. Assim,
 * quando o problema aparecer, ele mostra o estado do Pinpoint COMO ESTA, sem apagar
 * a evidencia. Abra este OpMode ANTES de desligar o robo.
 *
 * O heading do Pinpoint vem do giroscopio (IMU) DENTRO dele, nao das rodinhas.
 * Offsets, tipo de pod e direcao dos encoders afetam so X e Y.
 *
 * TESTES (robo no chao):
 *  1. Status: deve ser READY. FAULT_IMU_RUNAWAY = o giroscopio "disparou".
 *  2. Yaw scalar: e a "escala" do heading. Normal ~1,0. Muito diferente disso
 *     explicaria "90 graus vira 1".
 *  3. Deriva: robo PARADO, aperte B (marca) e espere ~30 s sem tocar. A "taxa desde
 *     a marca" deve ficar perto de 0 graus/min. Se correr sozinho = deriva.
 *  4. Teste dos 90 graus: robo parado, aperte B, gire o robo COM A MAO 90 graus
 *     (use a borda do tapete como referencia). "Giro desde a marca" deve dar ~90.
 *     Repita girando 360 (uma volta): deve dar ~360.
 *  5. Se der errado: aperte X (recalibra so o IMU, robo PARADO) e repita o 4.
 *     Depois A (reseta posicao e IMU, robo PARADO) e repita o 4.
 *     Anote qual resolveu (ou se nenhum resolveu) e tire foto da tela.
 *
 * Os eventos (status, resets, marcas, testes) vao para /sdcard/FIRST/diagnostico_pinpoint.txt
 *
 * BOTOES (gamepad1):
 *  B = marca (zera o contador "giro desde a marca")
 *  X = recalibrateIMU   (robo PARADO! mantem posicao)
 *  A = resetPosAndIMU   (robo PARADO! zera posicao e heading)
 *  Sticks = dirigir a 30% (mesmas direcoes e mixagem do Pedro)
 */
@TeleOp(name = "DiagnosticoPinpoint", group = "Testes")
public class DiagnosticoPinpoint extends LinearOpMode {

    // Potencia baixa para o teste dirigindo
    private static final double DRIVE_POWER = 0.3;

    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor bateria;

    @Override
    public void runOpMode() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        bateria = hardwareMap.voltageSensor.iterator().next();

        // Motores: mesmos nomes e direcoes do pedro/Constants (uma fonte so)
        DcMotor lf = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.frontLeftName.get());
        DcMotor rf = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.frontRightName.get());
        DcMotor lr = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.backLeftName.get());
        DcMotor rr = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.backRightName.get());
        lf.setDirection(Constants.drivetrainConfig.frontLeftDirection.get());
        rf.setDirection(Constants.drivetrainConfig.frontRightDirection.get());
        lr.setDirection(Constants.drivetrainConfig.backLeftDirection.get());
        rr.setDirection(Constants.drivetrainConfig.backRightDirection.get());
        for (DcMotor m : new DcMotor[]{lf, lr, rf, rr}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Le o yaw scalar ANTES de configurar qualquer coisa: e o valor que estava
        // guardado no Pinpoint (a configuracao abaixo nao mexe nele).
        pinpoint.update();
        float yawScalarInicial = pinpoint.getYawScalar();
        registrar(String.format(Locale.US,
                "INICIO status=%s firmware=%d yawScalar=%.4f heading=%.2f bateria=%.2fV",
                pinpoint.getDeviceStatus(), pinpoint.getDeviceVersion(), yawScalarInicial,
                pinpoint.getHeading(AngleUnit.DEGREES), bateria.getVoltage()));

        configurarComoPedro();

        GoBildaPinpointDriver.DeviceStatus statusAnterior = null;
        while (opModeInInit()) {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus st = pinpoint.getDeviceStatus();
            if (st != statusAnterior) {
                registrar("INIT status=" + st);
                statusAnterior = st;
            }
            telemetry.addLine("NAO reseta sozinho: mostra o Pinpoint como esta.");
            telemetry.addData("Status", "%s %s", st, explicarStatus(st));
            telemetry.addData("Versao firmware", pinpoint.getDeviceVersion());
            telemetry.addData("Yaw scalar (normal ~1,0)", "%.4f", pinpoint.getYawScalar());
            telemetry.addData("Heading (graus)", "%.2f", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Vel. de giro (graus/s)", "%.1f",
                    pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());
            telemetry.addLine("De START para os testes (B = marca, X/A = recalibrar).");
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime desdeMarca = new ElapsedTime();
        double headingMarca = headingSemNormalizar();
        int contagemFalhas = 0;
        String ultimaFalha = "nenhuma";
        boolean prevA = false, prevB = false, prevX = false;

        while (opModeIsActive()) {
            pinpoint.update();

            GoBildaPinpointDriver.DeviceStatus st = pinpoint.getDeviceStatus();
            if (st != statusAnterior) {
                registrar(String.format(Locale.US, "status %s -> %s (heading=%.2f, bateria=%.2fV)",
                        statusAnterior, st, pinpoint.getHeading(AngleUnit.DEGREES), bateria.getVoltage()));
                if (st != GoBildaPinpointDriver.DeviceStatus.READY) {
                    contagemFalhas++;
                    ultimaFalha = st.toString();
                }
                statusAnterior = st;
            }

            // B = marca (inicio do teste dos 90 graus ou da deriva)
            if (gamepad1.b && !prevB) {
                registrarResultado("marca nova", headingMarca, desdeMarca.seconds());
                headingMarca = headingSemNormalizar();
                desdeMarca.reset();
            }
            prevB = gamepad1.b;

            // X = recalibra so o IMU (mantem posicao)
            if (gamepad1.x && !prevX) {
                registrarResultado("antes do recalibrateIMU", headingMarca, desdeMarca.seconds());
                pinpoint.recalibrateIMU();
                sleep(300);   // a calibracao do Pinpoint leva ~0,25 s
                pinpoint.update();
                headingMarca = headingSemNormalizar();
                desdeMarca.reset();
            }
            prevX = gamepad1.x;

            // A = reseta posicao e IMU
            if (gamepad1.a && !prevA) {
                registrarResultado("antes do resetPosAndIMU", headingMarca, desdeMarca.seconds());
                pinpoint.resetPosAndIMU();
                sleep(300);
                pinpoint.update();
                headingMarca = headingSemNormalizar();
                desdeMarca.reset();
            }
            prevA = gamepad1.a;

            // Dirigir devagar (mixagem padrao de mecanum, igual a do Pedro)
            double f = -gamepad1.left_stick_y;
            double s = gamepad1.left_stick_x;
            double t = gamepad1.right_stick_x;
            lf.setPower((f + s + t) * DRIVE_POWER);
            lr.setPower((f - s + t) * DRIVE_POWER);
            rf.setPower((f - s - t) * DRIVE_POWER);
            rr.setPower((f + s - t) * DRIVE_POWER);

            double giro = headingSemNormalizar() - headingMarca;
            double minutos = Math.max(desdeMarca.seconds(), 1.0) / 60.0;

            telemetry.addLine("=== ESTADO DO PINPOINT ===");
            telemetry.addData("Status", "%s %s", st, explicarStatus(st));
            telemetry.addData("Falhas vistas (ultima)", "%d (%s)", contagemFalhas, ultimaFalha);
            telemetry.addData("Versao firmware", pinpoint.getDeviceVersion());
            telemetry.addData("Yaw scalar agora / no inicio", "%.4f / %.4f",
                    pinpoint.getYawScalar(), yawScalarInicial);
            telemetry.addData("Loop interno (us) / freq (Hz)", "%d / %.0f",
                    pinpoint.getLoopTime(), pinpoint.getFrequency());
            telemetry.addData("Bateria (V)", "%.2f", bateria.getVoltage());

            telemetry.addLine("=== HEADING (vem do IMU do Pinpoint) ===");
            telemetry.addData("Heading (-180 a 180)", "%.2f", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Heading contando voltas", "%.2f", headingSemNormalizar());
            telemetry.addData("Vel. de giro (graus/s)", "%.1f",
                    pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.addData("GIRO DESDE A MARCA (graus)", "%.1f", giro);
            telemetry.addData("Tempo desde a marca (s)", "%.0f", desdeMarca.seconds());
            telemetry.addData("Taxa desde a marca (graus/min)", "%.2f  (parado: ~0)", giro / minutos);

            telemetry.addLine("=== ODOMETRIA (rodinhas: so X e Y) ===");
            telemetry.addData("Encoder X / Y (ticks)", "%d / %d",
                    pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.addData("Pos X / Y (in)", "%.2f / %.2f",
                    pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH));

            telemetry.addLine("");
            telemetry.addLine("B = marca | X = recalibra IMU | A = reset (PARADO!)");
            telemetry.update();
        }

        registrarResultado("fim", headingMarca, desdeMarca.seconds());
        for (DcMotor m : new DcMotor[]{lf, lr, rf, rr}) m.setPower(0);
    }

    /** Mesma configuracao do pedro/Constants e do TeleOpBiobuzz. Sem reset. */
    private void configurarComoPedro() {
        PinpointConfig cfg = Constants.localizerConfig;
        pinpoint.setOffsets(cfg.xPodOffset.get(), cfg.yPodOffset.get(), cfg.offsetUnits.get());
        OptionalDouble ticks = cfg.ticksPerUnit.get();
        if (ticks != null && ticks.isPresent()) {
            pinpoint.setEncoderResolution(ticks.getAsDouble(), cfg.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(cfg.podType.get());
        }
        pinpoint.setEncoderDirections(cfg.xPodDirection.get(), cfg.yPodDirection.get());
    }

    private double headingSemNormalizar() {
        return pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
    }

    private String explicarStatus(GoBildaPinpointDriver.DeviceStatus st) {
        switch (st) {
            case READY: return "(ok)";
            case CALIBRATING: return "(calibrando: nao mexa no robo)";
            case NOT_READY: return "(ligando)";
            case FAULT_IMU_RUNAWAY: return "(GIROSCOPIO DISPAROU)";
            case FAULT_BAD_READ: return "(leitura I2C ruim)";
            case FAULT_X_POD_NOT_DETECTED: return "(pod X nao detectado)";
            case FAULT_Y_POD_NOT_DETECTED: return "(pod Y nao detectado)";
            case FAULT_NO_PODS_DETECTED: return "(nenhum pod detectado)";
            default: return "";
        }
    }

    private void registrarResultado(String evento, double headingMarca, double segundos) {
        registrar(String.format(Locale.US,
                "%s: giro desde a marca=%.1f graus em %.0f s, yawScalar=%.4f, status=%s, bateria=%.2fV",
                evento, headingSemNormalizar() - headingMarca, segundos,
                pinpoint.getYawScalar(), pinpoint.getDeviceStatus(), bateria.getVoltage()));
    }

    private void registrar(String linha) {
        try {
            FileWriter f = new FileWriter(new File(AppUtil.ROOT_FOLDER, "diagnostico_pinpoint.txt"), true);
            f.write(new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date())
                    + " " + linha + "\n");
            f.close();
        } catch (Exception ignored) { }
    }
}
