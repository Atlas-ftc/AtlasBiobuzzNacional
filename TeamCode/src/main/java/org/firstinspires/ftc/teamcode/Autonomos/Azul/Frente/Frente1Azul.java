package org.firstinspires.ftc.teamcode.Autonomos.Azul.Frente;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.*;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.Mecanismos.MecanismosTimer;

import com.pedropathing.util.Timer;

@Autonomous(name = "Frente1Azul", group = "AliançaAzul")
public class Frente1Azul extends OpMode {

    private Follower follower;
    private Paths paths;
    private Timer pathTimer;

    private DcMotorEx shooter, shooter2, mordomo;
    private DcMotorEx intake;
    private Servo angulo;

    private MecanismosTimer mecanismos;
    private int pathState = 0;
    private boolean pathStarted = false;

    // ===============================
    // INIT
    // ===============================
    @Override
    public void init() {

        pathTimer = new Timer();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(23, 126, Math.toRadians(144)));

        paths = new Paths(follower);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotor.class, "intake");
        mordomo = hardwareMap.get(DcMotorEx.class, "mordomo");
        angulo = hardwareMap.get(Servo.class, "angulo");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        mordomo.setDirection(DcMotorSimple.Direction.REVERSE);


        mecanismos = new MecanismosTimer(intake, mordomo, shooter);
    }

    @Override
    public void start() {
        pathState = 0;
        pathStarted = false;
    }

    // ===============================
    // LOOP
    // ===============================
    @Override
    public void loop() {
        mecanismos.update();
        auto();

        follower.update();

        telemetry.addData("State", pathState);
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.update();
    }

    // ===============================
    // AUTO STATE MACHINE
    // ===============================
    private void auto() {

        switch (pathState) {

            case 0:
                follower.followPath(paths.Path1);
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy()) {
                    launcherPerto.setVELOCIDADE_ALVO(990);
                    boolean terminou = launcherPerto.executarLancamento();
                    if (terminou) {
                        launcherPerto.parar();
                        mecanismos.intake(1);
                        mordomo.setPower(0.25);
                        follower.followPath(paths.Path2);
                        setPathState(2);
                    }
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    if (pathTimer.getElapsedTimeSeconds() >= 1) {
                        intake.setPower(0);
                        mordomo.setPower(0);
                        follower.followPath(paths.Path3);
                        setPathState(3);
                    }
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    launcherPerto.setVELOCIDADE_ALVO(990);
                    boolean terminou = launcherPerto.executarLancamento();
                    if (terminou) {
                        launcherPerto.parar();
                        intake.setPower(0);
                        mordomo.setPower(0);
                        follower.followPath(paths.Path4);
                        setPathState(4);
                    }
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    setPathState(-1);
                }
                break;
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    // ===============================
    // CLASSE PATHS (CORRETA E DENTRO DA CLASSE)
    // ===============================
    public static class Paths {

        public PathChain Path1, Path2, Path3, Path4, Path5,
                Path6, Path7, Path8, Path9, Path10;

        public Paths(Follower follower) {

            Path1 = follower.pathBuilder().addPath(
                    new BezierLine(
                            new Pose(23, 126, Math.toRadians(144)),
                            new Pose(41, 101, Math.toRadians(135))
                    )
            ).setLinearHeadingInterpolation(Math.toRadians(144), Math.toRadians(135)).build();

            Path2 = follower.pathBuilder().addPath(
                    new BezierCurve(
                            new Pose(41, 101, Math.toRadians(135)),
                            new Pose(63, 84, Math.toRadians(150)),
                            new Pose(17, 84, Math.toRadians(180))
                    )
            ).setLinearHeadingInterpolation(Math.toRadians(135), Math.toRadians(180)).build();

            Path3 = follower.pathBuilder().addPath(
                    new BezierLine(
                            new Pose(17, 84, Math.toRadians(180)),
                            new Pose(41, 101, Math.toRadians(137))
                    )
            ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(137)).build();

            Path4 = follower.pathBuilder().addPath(
                    new BezierLine(
                            new Pose(41, 101, Math.toRadians(137)),
                            new Pose(21, 84, Math.toRadians(180))
                    )
            ).setLinearHeadingInterpolation(Math.toRadians(137), Math.toRadians(180)).build();
        }
    }
}
