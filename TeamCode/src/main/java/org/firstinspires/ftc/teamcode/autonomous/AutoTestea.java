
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
import org.firstinspires.ftc.teamcode.subsystem.LauncherLQR;
import org.firstinspires.ftc.teamcode.subsystem.Mapx;

import static com.pedropathing.api.Paths.line;


@Autonomous(name = "Flower Launch Autoa", group = "Competition")
public class AutoTestea extends OpMode {

    private Follower follower;
    private RobotHub robotHub;
    private RobotMemory robotMemory;
    private Mapx mapx;

    private final PoseFactory p = PoseFactory.degrees();

    // =========================================
    // POSES
    // =========================================

    private final Pose startPose =
            p.of(59.5, 133.6, -90);

    private final Pose launchPose =
            p.of(59.54, 129.35, -90);

    private final Pose flowerStart =
            p.of(46.78, 116.91, 90);

    private final Pose flowerEnd =
            p.of(46.78, 121.97, 90);

    private final Pose basePose =
            p.of(7.83, 116.49, 180);


    // =========================================
    // SHOOTER CONFIGURATION
    // =========================================

    private static final double SHOOTER_VELOCITY = 14.2;

    private static final double FILTER_TAU = 0.5;

    private static final double TIME_BETWEEN_PIECES = 0.1;
    private static final double PIECE_WAIT_TIME = 0.5;

    private static final int PIECES_PER_LAUNCH = 4;

    private static final double SPINUP_TIMEOUT = 4.0;

    private static final double SPEED_TOLERANCE = 0.35;


    // =========================================
    // TIMERS
    // =========================================

    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();

    private boolean readyTiming = false;


    // =========================================
    // AUTONOMOUS STATES
    // =========================================

    private enum AutoState {

        TO_FIRST_LAUNCH,

        SPINUP_FIRST,
        FEED_FIRST,

        TO_FLOWER_START,
        COLLECT_FLOWER,

        TO_SECOND_LAUNCH,

        SPINUP_SECOND,
        FEED_SECOND,

        TO_BASE,

        FINISHED,
        ERROR
    }

    private AutoState state = AutoState.FINISHED;


    // =========================================
    // PATHS
    // =========================================

    private Path startToLaunch() {
        return line(startPose, launchPose)
                .linear(startPose, launchPose);
    }

    private Path launchToFlower() {
        return line(launchPose, flowerStart)
                .linear(launchPose, flowerStart);
    }

    private Path collectFlower() {
        return line(flowerStart, flowerEnd)
                .linear(flowerStart, flowerEnd);
    }

    private Path flowerToLaunch() {
        return line(flowerEnd, launchPose)
                .linear(flowerEnd, launchPose);
    }

    private Path launchToBase() {
        return line(launchPose, basePose)
                .linear(launchPose, basePose);
    }


    // =========================================
    // SHOOTER CONTROL
    // =========================================

    private LauncherLQR.State updateShooter() {

        // Same reference used in Main
        RobotHub.launcherLQR.setTargetSpeed(
                RobotHub.launcherLQR.getMainRealSpeed(
                        SHOOTER_VELOCITY
                )
        );

        // LQI update
        LauncherLQR.State shooterState =
                RobotHub.launcherLQR.update();

        // Original FOP Filter
        RobotHub.launcher.tau = FILTER_TAU;
        RobotHub.launcher.valueFilter();

        return shooterState;
    }


    private void enableShooter() {

        RobotHub.launcherLQR.enable();

        RobotHub.launcherLQR.setTargetSpeed(
                RobotHub.launcherLQR.getMainRealSpeed(
                        SHOOTER_VELOCITY
                )
        );

        readyTiming = false;
    }


    private void disableShooter() {

        RobotHub.launcherLQR.disable();
    }


    // =========================================
    // SHOOTER READY CHECK
    // =========================================

    private boolean shooterReady(LauncherLQR.State s) {

        double targetMain =
                RobotHub.launcherLQR.getMainRealSpeed(
                        SHOOTER_VELOCITY
                );

        double targetJunior =
                targetMain * RobotHub.launcherLQR.getRatio();

        boolean mainReady =
                Math.abs(s.mainSpeedMps - targetMain)
                        <= SPEED_TOLERANCE;

        boolean juniorReady =
                Math.abs(s.juniorSpeedMps - targetJunior)
                        <= SPEED_TOLERANCE;

        if (mainReady && juniorReady) {

            if (!readyTiming) {
                readyTimer.reset();
                readyTiming = true;
            }

            return readyTimer.seconds() >= 0.2;

        } else {

            readyTiming = false;
            return false;
        }
    }


    // =========================================
    // FEED CONTROL
    // =========================================

    private void startFeeding() {

        feedTimer.reset();
        phaseTimer.reset();
    }


    private void feedGamePieces() {

        double cycleTime =
                TIME_BETWEEN_PIECES + PIECE_WAIT_TIME;

        // Preserve the original GamepadController timing
        if (feedTimer.seconds() >= cycleTime) {
            feedTimer.reset();
        }

        if (feedTimer.seconds() < TIME_BETWEEN_PIECES) {

            RobotHub.midtake.runMidtake(1.0);

        } else {

            RobotHub.midtake.runMidtake(-0.3);
        }

        RobotHub.intake.runIntake(true);
    }


    private double totalFeedTime() {

        return PIECES_PER_LAUNCH *
                (TIME_BETWEEN_PIECES + PIECE_WAIT_TIME);
    }


    private void stopFeeding() {

        RobotHub.intake.runIntake(false);
        RobotHub.midtake.runMidtake(0.0);
    }


    // =========================================
    // PATH CONTROL
    // =========================================

    private void startPath(Path path, AutoState nextState) {

        follower.follow(path);
        state = nextState;
    }


    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void init() {

        RobotHub.reset();

        robotHub = RobotHub.getInstance(hardwareMap);
        robotMemory = RobotMemory.INSTANCE;

        follower = Constants.create(hardwareMap);

        mapx = new Mapx(hardwareMap);

        follower.setPose(startPose);

        follower.update();

        disableShooter();

        stopFeeding();

        telemetry.addLine("FLOWER LAUNCH AUTO");
        telemetry.addLine("Pedro Pathing 3");
        telemetry.addData("Target Shooter", SHOOTER_VELOCITY);
        telemetry.addData("Pieces per launch", PIECES_PER_LAUNCH);
        telemetry.addLine("Ready to start");

        telemetry.update();
    }


    // =========================================
    // START
    // =========================================

    @Override
    public void start() {

        startPath(
                startToLaunch(),
                AutoState.TO_FIRST_LAUNCH
        );

    }


    // =========================================
    // MAIN LOOP
    // =========================================

    @Override
    public void loop() {

        follower.update();
        robotMemory.autoFinalPose = follower.pose();
        mapx.update();

        // Always update the controller.
        // When disabled, it commands zero motor power.
        LauncherLQR.State shooterState =
                updateShooter();

        switch (state) {

            // ---------------------------------
            // FIRST LAUNCH POSITION
            // ---------------------------------

            case TO_FIRST_LAUNCH:

                if (!follower.following()) {

                    enableShooter();

                    phaseTimer.reset();

                    state = AutoState.SPINUP_FIRST;
                }

                break;


            // ---------------------------------
            // FIRST SHOOTER SPINUP
            // ---------------------------------

            case SPINUP_FIRST:

                if (shooterReady(shooterState)) {

                    startFeeding();

                    state = AutoState.FEED_FIRST;

                } else if (phaseTimer.seconds() >= SPINUP_TIMEOUT) {

                    state = AutoState.ERROR;
                }

                break;


            // ---------------------------------
            // FIRST FEED
            // ---------------------------------

            case FEED_FIRST:

                feedGamePieces();

                if (phaseTimer.seconds() >= totalFeedTime()) {

                    stopFeeding();
                    disableShooter();

                    startPath(
                            launchToFlower(),
                            AutoState.TO_FLOWER_START
                    );
                }

                break;


            // ---------------------------------
            // GO TO FLOWER START
            // ---------------------------------

            case TO_FLOWER_START:

                if (!follower.following()) {

                    // Start collecting
                    RobotHub.intake.runIntake(true);
                    RobotHub.midtake.runMidtake(-0.3);

                    startPath(
                            collectFlower(),
                            AutoState.COLLECT_FLOWER
                    );
                }

                break;


            // ---------------------------------
            // COLLECT FLOWER
            // ---------------------------------

            case COLLECT_FLOWER:

                // Keep intake active during collection
                RobotHub.intake.runIntake(true);
                RobotHub.midtake.runMidtake(-0.3);

                if (!follower.following()) {

                    stopFeeding();

                    startPath(
                            flowerToLaunch(),
                            AutoState.TO_SECOND_LAUNCH
                    );
                }

                break;


            // ---------------------------------
            // RETURN TO LAUNCH POSITION
            // ---------------------------------

            case TO_SECOND_LAUNCH:

                if (!follower.following()) {

                    enableShooter();

                    phaseTimer.reset();

                    state = AutoState.SPINUP_SECOND;
                }

                break;


            // ---------------------------------
            // SECOND SHOOTER SPINUP
            // ---------------------------------

            case SPINUP_SECOND:

                if (shooterReady(shooterState)) {

                    startFeeding();

                    state = AutoState.FEED_SECOND;

                } else if (phaseTimer.seconds() >= SPINUP_TIMEOUT) {

                    state = AutoState.ERROR;
                }

                break;


            // ---------------------------------
            // SECOND FEED
            // ---------------------------------

            case FEED_SECOND:

                feedGamePieces();

                if (phaseTimer.seconds() >= totalFeedTime()) {

                    stopFeeding();
                    disableShooter();

                    startPath(
                            launchToBase(),
                            AutoState.TO_BASE
                    );
                }

                break;


            // ---------------------------------
            // FINAL BASE
            // ---------------------------------

            case TO_BASE:

                if (!follower.following()) {

                    follower.stop();

                    disableShooter();
                    stopFeeding();

                    state = AutoState.FINISHED;
                }

                break;


            // ---------------------------------
            // FINISHED
            // ---------------------------------

            case FINISHED:

                follower.stop();
                disableShooter();
                stopFeeding();

                break;


            // ---------------------------------
            // ERROR
            // ---------------------------------

            case ERROR:

                follower.stop();

                disableShooter();
                stopFeeding();

                break;
        }


        // =====================================
        // TELEMETRY
        // =====================================

        telemetry.addLine("=== FLOWER LAUNCH AUTO ===");

        telemetry.addData("State", state);

        telemetry.addLine("--- PEDRO ---");

        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());

        telemetry.addData(
                "Heading",
                "%.2f",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Following", follower.following());

        telemetry.addLine("--- SHOOTER ---");

        telemetry.addData(
                "Main speed",
                "%.2f m/s",
                shooterState.mainSpeedMps
        );

        telemetry.addData(
                "Junior speed",
                "%.2f m/s",
                shooterState.juniorSpeedMps
        );

        telemetry.addData(
                "Main target",
                "%.2f m/s",
                shooterState.targetMainSpeedMps
        );

        telemetry.addData(
                "Shooter enabled",
                shooterState.enabled
        );

        telemetry.addData(
                "Main power",
                "%.3f",
                shooterState.mainPower
        );

        telemetry.addData(
                "Junior power",
                "%.3f",
                shooterState.juniorPower
        );

        telemetry.addData("Phase timer", "%.2f s", phaseTimer.seconds());

        telemetry.update();
    }


    // =========================================
    // STOP
    // =========================================

    @Override
    public void stop() {

        follower.stop();

        disableShooter();

        stopFeeding();
    }
}
