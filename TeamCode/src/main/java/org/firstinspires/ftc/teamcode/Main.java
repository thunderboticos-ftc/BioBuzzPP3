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
            telemetry.update();

        }
    }
}
