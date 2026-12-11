package org.firstinspires.ftc.teamcode.Autonomos.Azul.HiveUp;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mecanismos.Esperas;
import org.firstinspires.ftc.teamcode.Mecanismos.MecanismosTimer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "HiveUp2Tips", group = "Autonomous")
public class HiveUp2Tips extends LinearOpMode {

    private Follower follower;
    private MecanismosTimer mecanismos;
    private Esperas esperas;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==============================
    // POSIÇÕES
    // ==============================

    private final Pose start = poseFactory.of(82.2779, 132.3681, 270);

    private final Pose path1 = poseFactory.of(82.4914, 130.761, 270);

    // Emenda: começa exatamente onde o path anterior termina (path1).
    // Antes era poseFactory.of(82.4914, 123.761, 270).
    private final Pose point2Start = path1;
    private final Pose point2 = poseFactory.of(112.6115, 131.2227, 0);

    // Emenda: começa exatamente onde o path anterior termina (point2).
    // Antes era poseFactory.of(112.6115, 132.2227, 90).
    private final Pose point3Start = point2;
    private final Pose point3 = poseFactory.of(132.2007, 128.5319, 0);

    private final Pose point4Start = poseFactory.of(132.2007, 128.5319, 0);
    private final Pose point4 = poseFactory.of(112.008, 23.1671, 136);
    private final Pose point4Control1 = poseFactory.of(104.3589, 31.45, 0);

    // Emenda: começa exatamente onde o path anterior termina (point4).
    // Antes era poseFactory.of(112.008, 23.1671, 138).
    private final Pose point5Start = point4;
    private final Pose point5 = poseFactory.of(124.2175, 92.3849, 0);
    private final Pose point5Control1 = poseFactory.of(107.5719, 95.753, 0);

    private final Pose point6Start = poseFactory.of(124.2175, 92.3849, 0);
    private final Pose point6 = poseFactory.of(112.3914, 23.1671, 138);
    private final Pose point6Control1 = poseFactory.of(100.5229, 99.0023, 0);

    // Emenda: começa exatamente onde o path anterior termina (point6).
    // Antes era poseFactory.of(112.3914, 20.1671, 136).
    private final Pose point7Start = point6;
    private final Pose point7 = poseFactory.of(127.4962, 45.9327, 180);

    // Tempo do lançamento em segundos
    private static final double TEMPO_LANCAMENTO = 2.2;

    // ==============================
    // TIMEOUTS (em segundos)
    // ==============================
    // Tempo máximo que o autônomo espera em cada etapa antes de seguir em frente.
    // TIMEOUT_PATH: meçam o tempo real de cada path e usem ~50% a mais.
    private static final double TIMEOUT_PATH = 6.0;
    private static final double TIMEOUT_SHOOTER = 1.5;
    private static final double TIMEOUT_LANCAMENTO = TEMPO_LANCAMENTO + 2.5;
    private static final double TIMEOUT_TORRE = 2.5;

    // ==============================
    // PATHS COM MECANISMOS
    // ==============================

    // Liga o shooter, percorre o Path,
    // lança e depois desliga o shooter.
    private Command pathComShooterEFinalizacao(Path path) {

        return sequential(

                instant(() -> mecanismos.shooterLigar()),

                esperas.seguir(path, TIMEOUT_PATH),

                esperas.esperarAte("shooter", () -> mecanismos.shooterNaVelocidade(), TIMEOUT_SHOOTER),

                instant(() -> mecanismos.lancamento(TEMPO_LANCAMENTO)),

                esperas.esperarAte("lancamento", () -> mecanismos.lancamentoFinalizado(), TIMEOUT_LANCAMENTO),

                instant(() -> mecanismos.shooterDesligar())
        );
    }

    private Command pathComFlorEIntake(Path path) {

        return sequential(

                // Abaixa as duas flores
                instant(() -> mecanismos.abaixarFlor()),

                esperas.seguir(path, TIMEOUT_PATH),

                // Liga intake e transfer
                instant(() -> mecanismos.intakeContinuo()),

                waitMs(1500),

                instant(() -> mecanismos.pararIntake())

        );
    }

    private Command pathComIntakeShooterEFinalizacao(Path path) {

        return sequential(

                instant(() -> mecanismos.intakeContinuo()),

                instant(() -> mecanismos.shooterLigar()),

                esperas.seguir(path, TIMEOUT_PATH),

                instant(() -> mecanismos.pararIntake()),

                esperas.esperarAte("shooter", () -> mecanismos.shooterNaVelocidade(), TIMEOUT_SHOOTER),

                instant(() -> mecanismos.lancamento(TEMPO_LANCAMENTO)),

                esperas.esperarAte("lancamento", () -> mecanismos.lancamentoFinalizado(), TIMEOUT_LANCAMENTO),

                instant(() -> mecanismos.shooterDesligar())
        );
    }
    private Command pathComIntake(Path path) {

        return sequential(
                // Liga intake e transfer
                instant(() -> mecanismos.intakeContinuo()),

                // Executa o caminho enquanto os mecanismos funcionam
                esperas.seguir(path, TIMEOUT_PATH),

                // Desliga intake e transfer ao terminar o caminho
                instant(() -> mecanismos.pararIntake())
        );
    }

    private Command pathEstacionar(Path path) {

        return sequential(

                // Levanta as flores
                instant(() -> mecanismos.levantarFlor()),

                // Inicia o retorno da torre para 0 ticks
                instant(() -> mecanismos.torreVoltarZero()),

                // Robô percorre o caminho de estacionamento
                // enquanto a torre retorna ao zero
                esperas.seguir(path, TIMEOUT_PATH),

                // Aguarda a torre terminar o retorno
                esperas.esperarAte("torre", () -> mecanismos.torreFinalizada(), TIMEOUT_TORRE),

                // Para intake e transfer
                instant(() -> mecanismos.pararIntake())
        );
    }

// ==============================
// ROTINA AUTÔNOMA
// ==============================

    public Command autoRoutine() {

        return sequential(

                // PATH 1: SHOOTER + LANÇAMENTO NO FINAL
                pathComShooterEFinalizacao(path1()),

                // PATH 2: SEM MECANISMOS
                esperas.seguir(path2(), TIMEOUT_PATH),

                // PATH 3: INTAKE + TRANSFER
                pathComIntake(path3()),

                // PATH 4: SHOOTER + LANÇAMENTO NO FINAL
                pathComIntakeShooterEFinalizacao(path4()),

                // PATH 5: FLOR
                pathComFlorEIntake(path5()),

                // PATH 6: SHOOTER + LANÇAMENTO NO FINAL
                pathComShooterEFinalizacao(path6()),

                // PATH 7: SEM MECANISMOS
                pathEstacionar(path7())
        );
    }

// ==============================
// EXECUÇÃO DO AUTÔNOMO
// ==============================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        // Inicialização do PedroPathing
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Inicialização dos motores
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        Servo Flower = hardwareMap.get(Servo.class, "Flower");
        Servo Flower1 = hardwareMap.get(Servo.class, "Flower1");
        DcMotorEx torre = hardwareMap.get(DcMotorEx.class, "torre");

        mecanismos = new MecanismosTimer(
                intake,
                transfer,
                shooter,
                Flower,
                Flower1,
                torre
        );

        // Esperas com limite de tempo (timeouts)
        esperas = new Esperas(follower, mecanismos);

        // Sensor de tensão: usado se o encoder do shooter falhar
        mecanismos.setSensorTensao(
                hardwareMap.voltageSensor.iterator().next()
        );

        telemetry.addLine("Autonomo pronto!");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {

            // Atualização do PedroPathing
            follower.update();

            // Atualização do Scheduler
            Scheduler.execute();

            // Atualização dos temporizadores dos mecanismos
            mecanismos.update();

            // Telemetria
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Distancia restante",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path number",
                        follower.pathIndex()
                );
            }

            telemetry.addData(
                    "Encoder shooter falhou",
                    mecanismos.encoderShooterFalhou()
            );

            telemetry.addData(
                    "Shooter finalizado",
                    mecanismos.shooterFinalizado()
            );

            telemetry.addData(
                    "Lancamento finalizado",
                    mecanismos.lancamentoFinalizado()
            );

            telemetry.addData(
                    "Ultimo timeout",
                    mecanismos.ultimoTimeout()
            );

            telemetry.update();
        }

        mecanismos.pararTudo();
        Scheduler.reset();
    }

// ==============================
// CONSTRUÇÃO DOS PATHS
// ==============================

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start,point3)
                .linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4)
                .linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5)
                .linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6)
                .linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7)
                .linear(point7Start, point7);
    }
}