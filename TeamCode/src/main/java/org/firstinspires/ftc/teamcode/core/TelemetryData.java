package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.GamepadController;
import org.firstinspires.ftc.teamcode.hardware.RobotHub;
import org.firstinspires.ftc.teamcode.subsystem.Cam;
import org.firstinspires.ftc.teamcode.subsystem.LauncherLQR;
import org.firstinspires.ftc.teamcode.subsystem.Mapx;

public class TelemetryData {
    private final Telemetry telemetry;
    private final Cam cam;
    private final Mapx mapx;
    private final GamepadController gamepadController;

    
    public TelemetryData(Telemetry telemetry, Cam cam, Mapx mapx, GamepadController gamepadController) {
        this.telemetry = telemetry;
        this.cam = cam;
        this.mapx = mapx;
        this.gamepadController = gamepadController;
        
        telemetry.setMsTransmissionInterval(11);
    }

    public void addDatas() {

        LauncherLQR.State state = RobotHub.launcherLQR.update();

        telemetry.addData("Shooter Dynamic Reference", gamepadController.shooterDynamicReference);

        telemetry.addData("Shooter Velocity", gamepadController.launcherVelocity);


        telemetry.addData("Absolute Position Distance", mapx.getHiveDistance());
        telemetry.addData("LimeLight Distance", cam.getTargetDistance());

        RobotHub.launcherLQR.addTelemetry(telemetry, state);

    }
}
