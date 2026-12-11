
package org.firstinspires.ftc.teamcode.Autonomos.Vermelho.HiveUp;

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

@Autonomous(name = "RedAllianceHiveUp1Tip", group = "Autonomous")
public class RedAllianceHiveUp1Tip extends LinearOpMode {

    private Follower follower;
    private MecanismosTimer mecanismos;
    private Esperas esperas;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(72).mirrorY(72);

    // ==============================
    // POSIÇÕES DOS PATHS
    // ==============================

    private final Pose start = poseFactory.of(82.2779, 132.3681, 270);
    private final Pose path1 = poseFactory.of(82.4914, 130.761, 270);

    // Path 2: estacionamento
    // Emenda: começa exatamente onde o path anterior termina (path1).
    // Antes era poseFactory.of(82.4914, 114.761, 270).
    private final Pose point2Start = path1;
    private final Pose point2 = poseFactory.of(126.7063, 52.2956, 0);
    private final Pose point2Control1 = poseFactory.of(118.8885, 128.5813, 180);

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
    // PATH COM SHOOTER
    // ==============================

    private Command pathComShooterEFinalizacao(Path path) {

        return sequential(
                // Liga o shooter
                instant(() -> mecanismos.shooterLigar()),

                // Percorre o Path 1
                esperas.seguir(path, TIMEOUT_PATH),

                // Espera o shooter atingir a velocidade
                esperas.esperarAte("shooter", () -> mecanismos.shooterNaVelocidade(), TIMEOUT_SHOOTER),

                // Realiza o lançamento
                instant(() -> mecanismos.lancamento(TEMPO_LANCAMENTO)),

                // Espera o lançamento terminar
                esperas.esperarAte("lancamento", () -> mecanismos.lancamentoFinalizado(), TIMEOUT_LANCAMENTO),

                // Desliga o shooter
                instant(() -> mecanismos.shooterDesligar())
        );
    }

    // ==============================
    // PATH DE ESTACIONAMENTO
    // ==============================

    private Command pathEstacionar(Path path) {

        return sequential(
                // Garante que intake e transfer estejam desligados
                instant(() -> mecanismos.pararIntake()),

                // Percorre o Path 2 até o estacionamento
                esperas.seguir(path, TIMEOUT_PATH)
        );
    }

    // ==============================
    // ROTINA AUTÔNOMA
    // ==============================

    public Command autoRoutine() {

        return sequential(
                // PATH 1: SHOOTER + LANÇAMENTO
                pathComShooterEFinalizacao(path1()),

                // PATH 2: ESTACIONAMENTO
                pathEstacionar(path2())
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
        DcMotorEx intake =
                hardwareMap.get(DcMotorEx.class, "intake");

        DcMotorEx transfer =
                hardwareMap.get(DcMotorEx.class, "transfer");

        DcMotorEx shooter =
                hardwareMap.get(DcMotorEx.class, "shooter");

        // Inicialização dos servos das flores
        Servo Flower =
                hardwareMap.get(Servo.class, "Flower");

        Servo Flower1 =
                hardwareMap.get(Servo.class, "Flower1");

        mecanismos = new MecanismosTimer(
                intake,
                transfer,
                shooter,
                Flower,
                Flower1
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

            // Atualização dos mecanismos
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

    // Path 1: linha até o ponto de lançamento
    public Path path1() {

        return Paths.line(start, path1)
                .linear(start, path1);
    }

    // Path 2: curva até o estacionamento
    public Path path2() {

        return Paths.curve(
                point2Start,
                point2Control1,
                point2
        ).linear(point2Start, point2);
    }
}
