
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

@Autonomous(name = "HiveUp1.5Tips", group = "Autonomous")
public class HiveUp1point5Tip extends LinearOpMode {

    private Follower follower;
    private MecanismosTimer mecanismos;
    private Esperas esperas;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==============================
    // POSIÇÕES DOS PATHS
    // ==============================

    private final Pose start = poseFactory.of(82.2779, 132.3681, 270);

    private final Pose path1 = poseFactory.of(82.4914, 130.761, 270);

    private final Pose point2Start = poseFactory.of(82.4914, 130.761, 270);
    private final Pose point2 = poseFactory.of(124.2175, 91.3849, 0);
    private final Pose point2Control1 = poseFactory.of(100.75, 141.753, 0);

    private final Pose point3Start = poseFactory.of(124.2175, 91.3849, 0);
    private final Pose point3 = poseFactory.of(112.2007, 23.1671, 136);
    private final Pose point3Control1 = poseFactory.of(97, 53, 136);

    // Emenda: começa exatamente onde o path anterior termina (point3).
    // Antes era poseFactory.of(112.2007, 20.1671, 136).
    private final Pose point4Start = point3;
    private final Pose point4 = poseFactory.of(128.13, 45.34, 180);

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
                    "path atual:",
                    follower.currentPath()
            );

            telemetry.addData(
                    "velocidade atual",
                    shooter.getVelocity()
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

        return Paths.curve(point3Start, point3Control1, point3)
                .linear(point3Start, point3);
    }

    public Path path4() {

        return Paths.line(
                point4Start, point4
        ).linear(point4Start, point4);
    }

}
