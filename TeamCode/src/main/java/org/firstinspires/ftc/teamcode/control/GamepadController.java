package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.ControlHub;
import org.firstinspires.ftc.teamcode.subsystem.Cam;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Launcher;
import org.firstinspires.ftc.teamcode.subsystem.LauncherLQR;
import org.firstinspires.ftc.teamcode.subsystem.Mapx;
import org.firstinspires.ftc.teamcode.subsystem.Midtake;
import org.firstinspires.ftc.teamcode.subsystem.Movement;


public class GamepadController {
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;
    private final Movement movement;
    private final Launcher launcher;
    private final Intake intake;
    private final Midtake midtake;
    private final Cam cam;
    private final LauncherLQR launcherLQR;

    private final ElapsedTime launchFlowTimer;

    private static double timeBetweenGamePieces = 0.1;
    private static double gamePiecesWaitTime = 0.1;


    
    // Movement variables
    private double movementVelocity; // 0 - 1
    private final double velocityStep; // 0 - 1

    private boolean isShooterActive;
    private boolean isAbsorbing;
    private boolean isLaunching;
    private boolean isEjecting;
    private boolean isGate;




    public double velocityUsing;


    private enum MovementState {

        ROBOT_RELATIVE,
        ARENA_RELATIVE,
        HIVE_LOCK

    }


    // [0] -> Top
    // [1] -> Bottom

    private double[][] hivePositions = new double[][] {
        new double[] {57.42, 87.11},
        new double[] {57.42, 54.68}
    };

    public MovementState movementState = MovementState.ROBOT_RELATIVE;

    public GamepadController(Gamepad gamepad1, Gamepad gamepad2, Movement movement, Launcher launcher, Intake intake, Midtake midtake, Cam cam, LauncherLQR launcherLQR) {
        // Hardware map
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.movement = movement;
        this.launcher = launcher;
        this.intake = intake;
        this.midtake = midtake;
        this.cam = cam;
        this.launcherLQR = launcherLQR;


        
        
        // Movement variables
        this.movementVelocity = 1;
        this.velocityStep = 0.2;

        this.isShooterActive = false;
        this.isLaunching = false;
        this.isAbsorbing = false;
        this.isEjecting = false;
        this.isGate = false;


        this.velocityUsing = 0;



        this.launchFlowTimer = new ElapsedTime();

        launchFlowTimer.reset();
        launchFlowTimer.startTime();

    }


    public void moveUsingGamepad(double heading, Mapx mapx) {
        // Get the gamepad values
        double x = gamepad1.left_stick_x;
        double y = gamepad1.left_stick_y;
        double turn = gamepad1.right_stick_x;
        double power = movementVelocity;

        // Normalize to make the y goes up when the stick is going up
        y *= -1;


        if(movementState == MovementState.ARENA_RELATIVE) {
            moveArenaRelative(x, y, turn, power, heading);

        } else if(movementState == MovementState.HIVE_LOCK) {
            moveHiveLock(x, y, power, heading, mapx);

        } else {
            moveRobotRelative(x, y, turn, power);

        }
    }


    public void movementStateChange() {
        // Get the gamepad buttons
        boolean y = gamepad1.yWasPressed();
        boolean leftStick = gamepad1.left_stick_button;

        // If y button pressed
        if(y) {
            // Change the states between ROBOT_RELATIVE and ARENA_RELATIVE
            if(movementState == MovementState.ROBOT_RELATIVE) {
                movementState = MovementState.ARENA_RELATIVE;

            } else {
                movementState = MovementState.ROBOT_RELATIVE;

            }

        }

        // If ARENA_RELATIVE and the stick is pressed, he automatically changes to hive lock

        if(leftStick) {
            if(movementState == MovementState.ARENA_RELATIVE) {
                movementState = MovementState.HIVE_LOCK;
            }
        } else {
            if(movementState == MovementState.HIVE_LOCK) {
                movementState = MovementState.ARENA_RELATIVE;
            }
        }

    }


    public void moveRobotRelative(double x, double y, double turn, double power) {
        if(gamepad1.a || gamepad1.b)
            return;

        movement.moveByVector(new double[] {x, y}, turn, power);
    }

    public void moveArenaRelative(double xField, double yField, double turn, double power, double heading) {

        // heading = Math.toRadians(Math.toDegrees(heading) + 180);

        double xRobot = yField * Math.sin(heading) + xField * Math.cos(heading);
        double yRobot = yField * Math.cos(heading) - xField * Math.sin(heading);

        movement.moveByVector(new double[] {xRobot, yRobot}, turn, power);
    }

    public void moveHiveLock(double xField, double yField, double power, double heading, Mapx mapx) {

        double[] currentHivePosition;

        if(mapx.positionInches[1] > 70) {
            currentHivePosition = hivePositions[0];
        } else {
            currentHivePosition = hivePositions[1];
        }

        double distX = currentHivePosition[0] - mapx.positionInches[0];
        double distY = currentHivePosition[1] - mapx.positionInches[1];

        double targetHeading = ControlHub.normalizeAngle(
                (-Math.toDegrees(
                        Math.atan2(distX, distY)
                )) + 90
        );

        double headingNormalized = ControlHub.normalizeAngle((
                Math.toDegrees(
                        heading
                )
        ));

        targetHeading = Math.toRadians(targetHeading);
        headingNormalized = Math.toRadians(headingNormalized);

        // heading = Math.toRadians(Math.toDegrees(heading) + 180);

        double xRobot = yField * Math.sin(heading) + xField * Math.cos(heading);
        double yRobot = yField * Math.cos(heading) - xField * Math.sin(heading);


        movement.moveHiveLock(new double[] { xRobot, yRobot }, power, headingNormalized, targetHeading);

    }


    public void changeVelocityUsingGamepad() {
        // Get the current state of the bumpers
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;
        
        // Do nothing if both bumpers being pressed
        if(leftBumper && rightBumper)
            return;
        
        // Verify if want a "turbo" velocity jump or a normal
        if(gamepad1.y) {
            // "Turbo" velocity jump
            
            // Decreases velocity
            if(leftBumper && movementVelocity - velocityStep >= 0) {
                movementVelocity -= velocityStep;
            }
            
            // Increases velocity
            if(rightBumper && movementVelocity + velocityStep <= 1) {
                movementVelocity += velocityStep;
            }
        } else {
            // Normal velocity jump
            
            // Decreases velocity
            if(gamepad1.leftBumperWasPressed() && movementVelocity - velocityStep >= 0) {
                movementVelocity -= velocityStep;
            }
            
            // Increases velocity
            if(gamepad1.rightBumperWasPressed() && movementVelocity + velocityStep <= 1) {
                movementVelocity += velocityStep;
            }
        }
    }

    public void lockPosition() {
        // Lock robot position if a is pressed
        movement.PIDLockInOp(gamepad1.a);
    }


    public void flowerState() {

        if(gamepad2.dpad_down) {
            intake.downFlower();
        } else {
            intake.upFlower();
        }

    }


    public void shooterActive(Telemetry telemetry) {

        if(gamepad2.right_trigger > 0) {

            //launcher.setVelocityPIDFOp(RobotConstants.staticLauncherVelocity, telemetry);

            launcherLQR.enable();
            isShooterActive = true;

        } else {

            //launcher.runLauncher(false);
            launcherLQR.disable();

            isShooterActive = false;
        }

    }

    public void eject() {

        isEjecting = gamepad2.b || gamepad1.x;

        if(isAbsorbing || isLaunching)
            return;

        midtake.ejectMidtake(isEjecting);
        intake.ejectIntake(isEjecting);

    }

    public void launch() {

        isLaunching = gamepad2.x && isShooterActive;

        if(isAbsorbing || isEjecting)
            return;

        if(!isLaunching) {
            intake.runIntake(false);
            midtake.runMidtake(false);

            return;
        }

        if(launchFlowTimer.seconds() >= timeBetweenGamePieces) {
            midtake.runMidtake(-0.3);
            if(launchFlowTimer.seconds() >= timeBetweenGamePieces + gamePiecesWaitTime) {
                launchFlowTimer.reset();

            }
        } else {
            midtake.runMidtake(1);
        }

        intake.runIntake(isLaunching);


    }



    public void absorb() {

        isAbsorbing = gamepad2.a;

        if(isLaunching || isEjecting)
            return;

        intake.runIntake(isAbsorbing);
        if(isAbsorbing) {
            midtake.runMidtake(-0.3);
        }

    }


}
