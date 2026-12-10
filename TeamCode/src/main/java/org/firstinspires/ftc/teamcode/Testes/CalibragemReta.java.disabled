package org.firstinspires.ftc.teamcode.Testes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.*;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Config
@Autonomous(name = "CalibragemReta", group = "Teste")
public class CalibragemReta extends OpMode {

    public static double drive_p = 0.0;
    public static double drive_d = 0.0;
    public static double drive_f = 0.0;
    public static double drive_t = 0.6;

    public static double heading_p = 0.9;
    public static double heading_d = 0.08;
    public static double heading_f = 0.03;

    public static double trans_p = 0.06;
    public static double trans_d = 0.008;
    public static double trans_f = 0.03;

    private Follower follower;
    private Paths paths;

    private FtcDashboard dashboard;

    private int state = 0;
    private boolean pathStarted = false;
    private int voltas = 0;

    // ===============================
    // INIT
    // ===============================
    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        // Pose inicial do retângulo
        follower.setStartingPose(new Pose(60.000, 36.000, Math.toRadians(90)));

        paths = new Paths(follower);

        // BRAKE em todos motores
        for (DcMotor m : hardwareMap.getAll(DcMotor.class)) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        dashboard = FtcDashboard.getInstance();
    }

    @Override
    public void start() {
        state = 0;
        pathStarted = false;
        voltas = 0;
    }

    // ===============================
    // LOOP
    // ===============================
    @Override
    public void loop() {

        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        auto();
        follower.update();

        telemetry.addData("State", state);
        telemetry.addData("Voltas", voltas);
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();

        packet.put("State", state);
        packet.put("Voltas", voltas);
        packet.put("X", follower.getPose().getX());
        packet.put("Y", follower.getPose().getY());
        packet.put("Heading", Math.toDegrees(follower.getPose().getHeading()));

        dashboard.sendTelemetryPacket(packet);
    }


    // ===============================
    // STATE MACHINE
    // ===============================
    private void auto() {

        switch (state) {

            case 0:
                runPath(paths.Path1);
                break;

            case 1:
                runPath(paths.Path2);
                break;
            /**
             case 2:
             runPath(paths.Path3);
             break;

             case 3:
             runPath(paths.Path4);
             break;
             **/
        }
    }

    private void runPath(PathChain path) {

        if (!pathStarted) {
            follower.followPath(path);
            pathStarted = true;
            return;
        }

        if (!follower.isBusy()) {

            pathStarted = false;

            state++;

            if (state > 1) {
                state = 0;
                voltas++; // Conta quantas voltas completas fez
            }
        }
    }

    // ===============================
    // PATHS DO RETÂNGULO
    // ===============================
    public static class Paths {

        public PathChain Path1, Path2, Path3, Path4;

        public Paths(Follower follower) {

            // Sobe
            Path1 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(60.000, 36.000),
                                    new Pose(60.000, 108.000)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
                    .build();

            // Direita
            Path2 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(60.000, 108.000),
                                    new Pose(60.000, 36.000)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
                    .build();

            // Desce
            /**
             Path3 = follower.pathBuilder().addPath(
             new BezierLine(
             new Pose(84.000, 108.000),
             new Pose(84.000, 36.000)
             )
             ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
             .build();

             // Esquerda
             Path4 = follower.pathBuilder().addPath(
             new BezierLine(
             new Pose(84.000, 36.000),
             new Pose(60.000, 36.000)
             )
             ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(90))
             .build();
             **/
        }
    }
}