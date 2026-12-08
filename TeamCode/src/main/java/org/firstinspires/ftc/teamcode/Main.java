package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.control.GamepadController;
import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.core.RobotMemory;
import org.firstinspires.ftc.teamcode.core.TelemetryData;
import org.firstinspires.ftc.teamcode.hardware.RobotHub;
import org.firstinspires.ftc.teamcode.subsystem.LauncherLQR;
import org.firstinspires.ftc.teamcode.subsystem.Mapx;

@TeleOp

public class Main extends LinearOpMode {
    Mapx mapx;
    
    double[] initialPos;
    double initialAngle;

    int allianceSide;
    
    RobotHub robotHub;
    RobotMemory robotMemory;

    GamepadController gamepadController;
    TelemetryData telemetryData;


    @Override   
    public void runOpMode() {

        initialPos = new double[] {0, 0, 0};
        initialAngle = 0;

        RobotHub.reset();
        robotHub = RobotHub.getInstance(hardwareMap);

        mapx = new Mapx(hardwareMap);
        robotMemory = RobotMemory.INSTANCE;
        allianceSide = robotMemory.allianceSide;
        robotMemory.allianceSide = 0;
        robotMemory.autoFinalPose = null;

        gamepadController = new GamepadController(gamepad1, gamepad2, RobotHub.movement, RobotHub.launcher, RobotHub.intake, RobotHub.midtake, RobotHub.limelightCam, RobotHub.launcherLQR);
        // telemetryData = new TelemetryData(telemetry, RobotHub.limelightCam);
        
        // Wait for the game to start (driver presses PLAY)
        waitForStart();  
        
        // run until the end of the match (driver presses STOP)

        double velocity = 0;
        double mk = 1;

        while(opModeIsActive()) {
            gamepadController.moveUsingGamepad(mapx.heading, mapx);
            gamepadController.changeVelocityUsingGamepad();
            gamepadController.launch();
            gamepadController.absorb();
            gamepadController.shooterActive(telemetry);
            gamepadController.flowerState();
            gamepadController.eject();
            gamepadController.movementStateChange();
            gamepadController.lockPosition();


            telemetry.addData("tx:", RobotHub.limelightCam.getAprilTagResults()[0]);
            telemetry.addData("ty:", RobotHub.limelightCam.getAprilTagResults()[1]);
            telemetry.addData("ta:", RobotHub.limelightCam.getAprilTagResults()[2]);
            double[] hive = new double[] {57.42, 87.11};


            double deltaX = Math.abs(hive[0] / 39.37 - mapx.positionMeters[0]);
            double deltaY = Math.abs(hive[1] / 39.37 - mapx.positionMeters[1]);

            double distance = Math.sqrt(Math.pow(deltaX, 2) + Math.pow(deltaY, 2));

            telemetry.addData("pp Distance:", distance);
            telemetry.addData("ll Distance:", RobotHub.limelightCam.getTargetDistance());

            telemetry.addData("ll Distance:", RobotHub.limelightCam.getAprilTagDistance());

            telemetry.addData("pp velocity", RobotHub.launcher.getLauncherNeededAngleAndVelocity(distance)[0]);

            RobotHub.limelightCam.fixLimelight(telemetry);

            RobotHub.pinpoint.update();
            mapx.update();

            LauncherLQR.State state = RobotHub.launcherLQR.update();

            RobotHub.launcherLQR.setTargetSpeed(
                    RobotHub.launcherLQR.getMainRealSpeed(RobotConstants.staticLauncherVelocity)
            );


            RobotHub.launcher.tau = 0.5;
            RobotHub.launcher.valueFilter();


            RobotHub.launcherLQR.addTelemetry(telemetry, state);
            telemetry.addData("Launcher Velocity:", RobotHub.launcher.valueFiltered);
            telemetry.addData("Launcher Velocity:", RobotHub.launcher.launcherLinearVelocity);
            telemetry.addData("Launcher Velocity:", robotHub.launcherJuniorMotor.getVelocity());
            telemetry.addData("MovementState:", gamepadController.movementState);
            telemetry.addData("MovementState:", velocity);
            telemetry.addData("MovementState:", mapx.heading);
            telemetry.update();

        }
    }
}
