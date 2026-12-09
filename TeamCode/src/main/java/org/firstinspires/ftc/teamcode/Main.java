package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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
        telemetryData = new TelemetryData(telemetry, RobotHub.limelightCam, mapx, gamepadController);
        
        // Wait for the game to start (driver presses PLAY)
        waitForStart();  
        
        // run until the end of the match (driver presses STOP)


        while(opModeIsActive()) {
            // Gamepad Controllers

            gamepadController.moveUsingGamepad(mapx.heading, mapx);
            gamepadController.changeVelocityUsingGamepad();
            gamepadController.launch();
            gamepadController.absorb();
            gamepadController.shooterActive(telemetry);
            gamepadController.flowerStateChange();
            gamepadController.eject();
            gamepadController.movementStateChange();
            gamepadController.lockPosition();
            gamepadController.updateShooterReference(mapx, telemetry);
            gamepadController.changeShooterReference();
            gamepadController.changeFixedVelocity();
            gamepadController.autoPark(mapx);


            // Updates

            RobotHub.pinpoint.update();
            mapx.update();


            RobotHub.limelightCam.fixLimelight();
            RobotHub.limelightCam.valueFilter();
            RobotHub.limelightCam.tau = 0.35;


            // Telemetry

            telemetryData.addDatas();
            telemetry.addData("Voltage Sensor", RobotHub.voltageSensor.getVoltage());
            telemetry.update();

        }
    }
}
