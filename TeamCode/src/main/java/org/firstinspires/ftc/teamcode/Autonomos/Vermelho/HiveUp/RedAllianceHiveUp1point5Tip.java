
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

@Autonomous(name = "RedAllianceHiveUp1.5Tips", group = "Autonomous")
public class RedAllianceHiveUp1point5Tip extends LinearOpMode {

    private Follower follower;
    private MecanismosTimer mecanismos;
    private Esperas esperas;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==============================
    // POSIÇÕES DOS PATHS
    // ==============================

    private final Pose start = poseFactory.of(61.2779, 9.3681, 270);

    private final Pose path1 = poseFactory.of(61.4914, 9.761, 270);

    private final Pose point2Start = poseFactory.of(61.4914, 9.761, 270);
    private final Pose point2 = poseFactory.of(16.2175, 47.3849, 0);
    private final Pose point2Control1 = poseFactory.of(28.75, 69.753, 0);

    private final Pose point3Start = poseFactory.of(16.2175, 47.3849, 0);
    private final Pose point3 = poseFactory.of(50.2007, 126.1671, 136);

    private final Pose point4Start = poseFactory.of(50.2007, 126.1671, 136);
    private final Pose point4 = poseFactory.of(16.13, 95.34, 180);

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

    // Abaixa as flores, percorre o Path,
    // depois liga o intake e espera 1,5 segundo.
    private Command pathComFlorEIntake(Path path) {

        return sequential(

                // Abaixa as duas flores
                instant(() -> mecanismos.abaixarFlor()),

                // Faz o Path
                esperas.seguir(path, TIMEOUT_PATH),

                // Liga intake e transfer depois do Path
                instant(() -> mecanismos.intakeContinuo()),

                // Espera 1,5 segundo com intake ligado
                waitMs(1500),

                // Desliga intake e transfer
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

                // Executa o caminho
                esperas.seguir(path, TIMEOUT_PATH),

                // Desliga intake e transfer
                instant(() -> mecanismos.pararIntake())
        );
    }

    private Command pathEstacionar(Path path) {

        return sequential(

                // Levanta as duas flores
                instant(() -> mecanismos.levantarFlor()),

                // Executa o caminho de estacionamento
                esperas.seguir(path, TIMEOUT_PATH),

                // Garante que intake e transfer estejam desligados
                instant(() -> mecanismos.pararIntake())
        );
    }

    // ==============================
    // ROTINA AUTÔNOMA
    // ==============================

    public Command autoRoutine() {

        return sequential(

                // PATH 1: SHOOTER + LANÇAMENTO
                pathComShooterEFinalizacao(path1()),

                // PATH 2: SEM MECANISMOS
                pathComFlorEIntake(path2()),

                // PATH 3: INTAKE + TRANSFER
                pathComIntakeShooterEFinalizacao(path3()),

                // PATH 4: INTAKE + SHOOTER + LANÇAMENTO
                pathEstacionar(path4())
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

    public Path path1() {

        return Paths.line(start, path1)
                .linear(start, path1);
    }

    public Path path2() {

        return Paths.curve(point2Start,point2Control1, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {

        return Paths.line(point3Start, point3)
                .linear(point3Start, point3);
    }

    public Path path4() {

        return Paths.line(
                point4Start, point4
        ).linear(point4Start, point4);
    }

}
