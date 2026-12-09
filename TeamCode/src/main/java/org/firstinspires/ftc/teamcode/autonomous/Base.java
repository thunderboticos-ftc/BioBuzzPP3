package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.RobotMemory;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.hardware.RobotHub;
import org.firstinspires.ftc.teamcode.subsystem.Mapx;

import static com.pedropathing.api.Paths.line;


@Autonomous(name = "Auto Base - Ultimos 5s", group = "Competition")
public class Base extends OpMode {

    private Follower follower;
    private RobotHub robotHub;
    private RobotMemory robotMemory;
    private Mapx mapx;

    private final PoseFactory p = PoseFactory.degrees();

    // Mesmas poses do AutoTeste original
    private final Pose startPose =
            p.of(12, 132, -90);

    private final Pose basePose =
            p.of(7.83, 95.49, 180);

    // Período autônomo FTC: 30 segundos.
    // Inicia o trajeto quando faltarem aproximadamente 5 segundos.
    private static final double AUTO_DURATION = 30.0;
    private static final double BASE_DEPARTURE_TIME = AUTO_DURATION - 5.0;

    private final ElapsedTime autoTimer = new ElapsedTime();

    private enum AutoState {
        WAITING,
        GOING_TO_BASE,
        FINISHED
    }

    private AutoState state = AutoState.WAITING;

    private Path startToBase() {
        return line(startPose, basePose)
                .linear(startPose, basePose);
    }

    @Override
    public void init() {

        RobotHub.reset();

        robotHub = RobotHub.getInstance(hardwareMap);
        robotMemory = RobotMemory.INSTANCE;

        follower = Constants.create(hardwareMap);
        mapx = new Mapx(hardwareMap);

        follower.setPose(startPose);
        follower.update();

        // Mantém os mecanismos seguros durante a espera.
        RobotHub.launcherLQR.disable();
        RobotHub.intake.runIntake(false);
        RobotHub.midtake.runMidtake(0.0);
        RobotHub.intake.upFlower();

        telemetry.addLine("AUTO BASE - ULTIMOS 5 SEGUNDOS");
        telemetry.addData("Departure time", "%.1f s", BASE_DEPARTURE_TIME);
        telemetry.addData("Start X", startPose.x());
        telemetry.addData("Start Y", startPose.y());
        telemetry.addData("Base X", basePose.x());
        telemetry.addData("Base Y", basePose.y());
        telemetry.addLine("Ready to start");
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        state = AutoState.WAITING;
    }

    @Override
    public void loop() {

        follower.update();
        robotMemory.autoFinalPose = follower.pose();
        mapx.update();

        switch (state) {

            case WAITING:
                if (autoTimer.seconds() >= BASE_DEPARTURE_TIME) {
                    follower.follow(startToBase());
                    state = AutoState.GOING_TO_BASE;
                }
                break;

            case GOING_TO_BASE:
                if (!follower.following()) {
                    follower.stop();
                    state = AutoState.FINISHED;
                }
                break;

            case FINISHED:
                follower.stop();
                break;
        }

        telemetry.addLine("=== AUTO BASE ===");
        telemetry.addData("State", state);
        telemetry.addData("Auto time", "%.2f s", autoTimer.seconds());
        telemetry.addData("Time until departure", "%.2f s",
                Math.max(0.0, BASE_DEPARTURE_TIME - autoTimer.seconds()));
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.2f",
                Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Following", follower.following());
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
        RobotHub.launcherLQR.disable();
        RobotHub.intake.runIntake(false);
        RobotHub.midtake.runMidtake(0.0);
    }
}
