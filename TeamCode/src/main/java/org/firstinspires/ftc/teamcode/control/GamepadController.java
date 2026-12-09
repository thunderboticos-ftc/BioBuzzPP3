package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.ControlHub;
import org.firstinspires.ftc.teamcode.hardware.RobotHub;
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
    private static double gamePiecesWaitTime = 0.2;


    
    // Movement variables
    private double movementVelocity; // 0 - 1
    private final double velocityStep; // 0 - 1


    private double launcherVelocityFixed;
    private final double launcherVelocityFixedStep;

    public double launcherVelocity;


    private boolean isShooterActive;
    private boolean isAbsorbing;
    private boolean isLaunching;
    private boolean isEjecting;
    private boolean isGate;




    public double velocityUsing;


    private enum MovementState {

        ROBOT_RELATIVE,
        HIVE_LOCK

    }

    private enum FlowerState {
        UP,
        DOWN
    }


    public enum ShooterDynamicReference {
        ABSOLUTE_POSITION,
        LIMELIGHT
    }


    public MovementState movementState = MovementState.ROBOT_RELATIVE;
    private FlowerState flowerState = FlowerState.UP;


    public ShooterDynamicReference shooterDynamicReference = ShooterDynamicReference.ABSOLUTE_POSITION;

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



        this.launcherVelocityFixed = 13.3;
        this.launcherVelocityFixedStep = 0.2;

        this.launcherVelocity = launcherVelocityFixed;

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

        if(gamepad1.dpad_down) {
            return;
        }

        if(movementState == MovementState.HIVE_LOCK) {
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
                movementState = MovementState.HIVE_LOCK;

            } else {
                movementState = MovementState.ROBOT_RELATIVE;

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
            currentHivePosition = RobotConstants.hivePositions[0];
        } else {
            currentHivePosition = RobotConstants.hivePositions[1];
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
        if(gamepad1.dpad_down) {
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
















    public void flowerStateChange() {

        if(gamepad2.yWasPressed()) {

            if(flowerState == FlowerState.UP) {
                flowerState = FlowerState.DOWN;
            } else {
                flowerState = FlowerState.UP;
            }

        }

        if(flowerState == FlowerState.DOWN) {
            intake.downFlower();
        } else {
            intake.upFlower();
        }

    }


    public void shooterActive(Telemetry telemetry) {

        if(gamepad2.right_trigger_pressed || gamepad2.left_trigger_pressed) {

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

        isEjecting = gamepad2.b;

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



    public void updateShooterReference(Mapx mapx, Telemetry telemetry) {


        if(gamepad2.left_trigger_pressed) {
            this.launcherVelocity = this.launcherVelocityFixed;

        } else if(gamepad2.right_trigger_pressed) {

            if (shooterDynamicReference == ShooterDynamicReference.LIMELIGHT) {
                // Limelight

                this.launcherVelocity = launcher.getLauncherNeededAngleAndVelocity(Math.abs(cam.getTargetDistance()))[0];


            } else {
                // Absolute Position

                double distance = mapx.getHiveDistance();

                this.launcherVelocity = launcher.getLauncherNeededAngleAndVelocity(distance)[0];

            }
        }


        RobotHub.launcherLQR.setTargetSpeed(
                RobotHub.launcherLQR.getMainRealSpeed(
                        this.launcherVelocity
                )
        );

    }


    public void changeShooterReference() {

        if(gamepad1.xWasPressed()) {

            if(shooterDynamicReference == ShooterDynamicReference.LIMELIGHT) {
                shooterDynamicReference = ShooterDynamicReference.ABSOLUTE_POSITION;
            } else {
                shooterDynamicReference = ShooterDynamicReference.LIMELIGHT;
            }

        }

    }

    public void changeFixedVelocity() {

        // Get the current state of the bumpers
        boolean leftBumper = gamepad2.left_bumper;
        boolean rightBumper = gamepad2.right_bumper;

        // Do nothing if both bumpers being pressed
        if(leftBumper && rightBumper)
            return;


        // Normal velocity jump

        // Decreases velocity
        if(gamepad2.leftBumperWasPressed() && launcherVelocityFixed - launcherVelocityFixedStep >= 10) {
            launcherVelocityFixed -= launcherVelocityFixedStep;
        }

        // Increases velocity
        if(gamepad2.rightBumperWasPressed() && launcherVelocityFixed + launcherVelocityFixedStep <= 17.6) {
            launcherVelocityFixed += launcherVelocityFixedStep;
        }
    }


    public void autoPark(Mapx mapx) {

        boolean dpad = gamepad1.dpad_down;

        mapx.goToGoal(new double[] {4.83, 116.5}, 0, false, dpad);

    }

}
