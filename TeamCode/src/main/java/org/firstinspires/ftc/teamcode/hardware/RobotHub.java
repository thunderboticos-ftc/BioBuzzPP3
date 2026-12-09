package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystem.Cam;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Launcher;
import org.firstinspires.ftc.teamcode.subsystem.LauncherLQR;
import org.firstinspires.ftc.teamcode.subsystem.Midtake;
import org.firstinspires.ftc.teamcode.subsystem.Movement;
import org.firstinspires.ftc.teamcode.subsystem.Odometry;


public class RobotHub {
    // Variable initialization

    // Hardware
    public static RobotHub instance;
    
    public IMU imu;
    public DcMotorEx motorLeftFront;
    public DcMotorEx motorRightFront;
    public DcMotorEx motorLeftBack;
    public DcMotorEx motorRightBack;
    public DcMotorEx launcherMotor;
    public DcMotorEx launcherJuniorMotor;
    public DcMotor intakeMotor;
    public DcMotor midtakeMotor;

    public Servo camWrapperServo;
    public Servo turretServo;
    public Servo flowerServo;




    public Limelight3A limelight;
    public static GoBildaPinpointDriver pinpoint;



    // Classes
    public static Cam limelightCam;
    public static Movement movement;
    public static Intake intake;
    public static Midtake midtake;
    public static ControlHub controlHub;
    public Odometry odometry;
    public static Launcher launcher;
    public static LauncherLQR launcherLQR;

    public static VoltageSensor voltageSensor;


    // Constants
    private final double X_POD_OFFSET_MM, Y_POD_OFFSET_MM;


    public RobotHub(HardwareMap hardwareMap) {
        // Pinpoint settings
        X_POD_OFFSET_MM = 142;
        Y_POD_OFFSET_MM = 90.427;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();

        // Defining motors and sensors
        imu = hardwareMap.get(IMU.class, "imu");
        
        motorLeftFront = hardwareMap.get(DcMotorEx.class, "motorLeftFront");
        motorRightFront = hardwareMap.get(DcMotorEx.class, "motorRightFront");
        motorLeftBack = hardwareMap.get(DcMotorEx.class, "motorLeftBack");
        motorRightBack = hardwareMap.get(DcMotorEx.class, "motorRightBack");

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcherMotor");
        launcherJuniorMotor = hardwareMap.get(DcMotorEx.class, "launcherJuniorMotor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        midtakeMotor = hardwareMap.get(DcMotor.class, "midtakeMotor");


        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        camWrapperServo = hardwareMap.get(Servo.class, "camWrapper");
        turretServo = hardwareMap.get(Servo.class, "turretServo");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        // Initializing util classes
        limelightCam = new Cam(limelight, camWrapperServo);
        controlHub = new ControlHub(imu);
        
        odometry = new Odometry(pinpoint);
        movement = new Movement(motorLeftFront, motorRightFront, motorLeftBack, motorRightBack, odometry, controlHub, pinpoint);
        launcher = new Launcher(launcherMotor, launcherJuniorMotor, RobotHub.voltageSensor);
        intake = new Intake(intakeMotor, flowerServo);
        midtake = new Midtake(midtakeMotor);

        instance = this;


        LauncherLQR.Config config = new LauncherLQR.Config();

        config.mainEncoderTicksPerRev = 8192;
        config.juniorTicksPerMotorRev = 28;

        config.mainWheelCircumferenceMeters = 0.286;
        config.juniorWheelCircumferenceMeters = 0.1602;

        config.mainMotorToWheelRatio = 1.0;
        config.juniorMotorToWheelRatio = 1.0;

        config.ratio = 0.50;

        config.mainMotorFreeSpeedRpm = 6000;
        config.juniorMotorFreeSpeedRpm = 6000;

        launcherLQR = new LauncherLQR(
                launcherMotor,
                launcherJuniorMotor,
                launcherMotor,
                config
        );


    }

    public static RobotHub getInstance(HardwareMap hardwareMap) {
        // getInstance
        if(instance == null) {
            return new RobotHub(hardwareMap);
        } else {
            return instance;
        }
    }

    public static void reset() {
        // Reset the instance

        instance = null;
    }
}
