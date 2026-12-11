
package org.firstinspires.ftc.teamcode.Autonomos.Azul.HiveDown;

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
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mecanismos.MecanismosTimer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "HiveDown0.5Tip", group = "Autonomous")
public class HiveDownHalfTip extends LinearOpMode {

    private Follower follower;
    private MecanismosTimer mecanismos;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==============================
    // POSIÇÕES DO HIVE DOWN
    // ==============================

    private final Pose start = poseFactory.of(81.193, 9.4032, 90);

    private final Pose path1 = poseFactory.of(81.193, 9.5032, 90);

    private final Pose point2Start = poseFactory.of(81.193, 9.5032, 90);
    private final Pose point2 = poseFactory.of(81.193, 12.4032, 90);

    private final Pose point3Start = poseFactory.of(81.193, 12.4032, 90);
    private final Pose point3 = poseFactory.of(132.065, 20.4474, 0);
    private final Pose point3Control1 = poseFactory.of(92.1845, 43.3035, 0);

    // Tempo do lançamento em segundos
    private static final double TEMPO_LANCAMENTO = 2.2;

    // ==============================
    // PATHS COM MECANISMOS
    // ==============================

    // Liga o shooter, percorre o Path,
    // lança e depois desliga o shooter.


    private Command pathEsperar(Path path) {
        return sequential(

                follow(follower, path),

                waitMs(10000)

        );
    }

    private Command pathComShooterEFinalizacao(Path path) {

        return sequential(

                instant(() -> mecanismos.shooterLigar()),

                follow(follower, path),

                waitUntil(() -> mecanismos.shooterNaVelocidade()),

                instant(() -> mecanismos.lancamento(TEMPO_LANCAMENTO)),

                waitUntil(() -> mecanismos.lancamentoFinalizado()),

                instant(() -> mecanismos.shooterDesligar())
        );
    }

    private Command pathComFlorEIntake(Path path) {

        return sequential(

                // Abaixa as duas flores
                instant(() -> mecanismos.abaixarFlor()),

                follow(follower, path),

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

                follow(follower, path),

                instant(() -> mecanismos.pararIntake()),

                waitUntil(() -> mecanismos.shooterNaVelocidade()),

                instant(() -> mecanismos.lancamento(TEMPO_LANCAMENTO)),

                waitUntil(() -> mecanismos.lancamentoFinalizado()),

                instant(() -> mecanismos.shooterDesligar())
        );
    }

    private Command pathComIntake(Path path) {

        return sequential(

                // Liga intake e transfer
                instant(() -> mecanismos.intakeContinuo()),

                // Executa o caminho enquanto os mecanismos funcionam
                follow(follower, path),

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
                follow(follower, path),

                // Aguarda a torre terminar o retorno
                waitUntil(() -> mecanismos.torreNoZero()),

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
                pathEsperar(path1()),

                // PATH 2: SEM MECANISMOS
                pathComShooterEFinalizacao(path2()),

                // PATH 3: INTAKE + TRANSFER
                pathEstacionar(path3())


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

        // Inicialização dos servos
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

        // Sensor de tensão: usado se o encoder do shooter falhar
        mecanismos.setSensorTensao(
                hardwareMap.voltageSensor.iterator().next()
        );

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

        return Paths.line(point2Start, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {

        return Paths.curve(point3Start, point3Control1, point3)
                .linear(point3Start, point3);
    }

}
