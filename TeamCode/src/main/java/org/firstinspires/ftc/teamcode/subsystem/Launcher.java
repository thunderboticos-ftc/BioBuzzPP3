package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Launcher {

    private double lastTick;
    private ElapsedTime timerVelocityT;



    // Initialize Variables
    private final DcMotorEx launcherMotor;
    private final DcMotorEx launcherJuniorMotor;
    
    // Launching constants
    private final double gravity;
    private final double objectiveHeight;
    private final double launcherHeight;

    // 0.25 - 0.055
    public static double CKP = 0.007;
    public static double CKD = 0.0007;
    public static double CKP2 = 0.007;
    public static double CKD2 = 0.0007;
    public static double t2 = 0.0007;
    
    // Launcher variables
    public double launcherRps;
    public double launcherLinearVelocity;
    
    // Launcher constants
    private final double launcherWheelCircumference;
    private final double encoderTicksPerRotation;

    // PIDF
    private double lastError;
    private double lastI;
    private final ElapsedTime timer;

    
    // Launcher artefacts counter
    public double launchCounter;
    
    private final ElapsedTime timerPIDUpdate;
        
    private final ElapsedTime launchCounterTimer;
    private final ElapsedTime launchCounterProcessTimer;

    public double valueFiltered;

    private final ElapsedTime filterTimer;
    public double tau;
    private boolean filterInit;

    // Servo
    private final ElapsedTime servoTimer;

    public boolean blockLed;
    private final ElapsedTime shootTimer;
    public int shootsPerTime;
    private double lastFilter;








    private double correctionJunior;
    private double lastErrorJunior;
    private double lastIJunior;



    public Launcher(DcMotorEx launcherMotor, DcMotorEx launcherJuniorMotor) {

        lastTick = 0;
        timerVelocityT = new ElapsedTime();

        timerVelocityT.startTime();
        timerVelocityT.reset();



        // Defines Variables and Constants Values
        this.launcherMotor = launcherMotor;
        this.launcherJuniorMotor = launcherJuniorMotor;

        // Launching constants
        this.gravity = 9.81;
        this.objectiveHeight = 1.5165;
        this.launcherHeight = 0.34;


        // Launcher constants
        this.launcherWheelCircumference = 28.6;
        this.encoderTicksPerRotation = 8192;

        // Launcher variables
        this.launcherRps = 0;

        this.launcherLinearVelocity = 0;

        this.lastError = 0;
        this.lastI = 0;

        // PIDF
        this.timerPIDUpdate = new ElapsedTime();

        // Launchers counter
        this.launchCounter = 0;

        this.timer = new ElapsedTime();

        this.launchCounterTimer = new ElapsedTime();
        this.launchCounterProcessTimer = new ElapsedTime();

        // Filter
        this.valueFiltered = 0;
        this.filterInit = false;
        this.tau = 0.02;
        this.filterTimer = new ElapsedTime();
        filterTimer.startTime();

        // Servo
        this.servoTimer = new ElapsedTime();

        this.blockLed = false;
        this.shootTimer = new ElapsedTime();
        shootTimer.startTime();


        this.shootsPerTime = 0;

        this.lastFilter = 0;

        // Set motors direction
        //launcherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcherMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        launcherMotor.setDirection(DcMotor.Direction.REVERSE);

        timer.startTime();
        timerPIDUpdate.startTime();
        launchCounterTimer.startTime();
        launchCounterProcessTimer.startTime();
        servoTimer.startTime();
    }

    public double[] getLauncherNeededAngleAndVelocity(double objectiveDistance) {
        // This function is for 50.52º angled launcher
        // Ignores friction and air resistance
        
        if(objectiveDistance < 0) {
            return new double[] {0, 0};
        }

        double angle = 65;
        double angleRadians = Math.toRadians(angle);
        
        
        // Formula
        // v = d * sqrt((g) / (d - (1 - y0)))
        
        //double launcherVelocity = objectiveDistance * Math.sqrt(12.1334944706 / ((1.2139601223 * objectiveDistance) + this.launcherHeight - this.objectiveHeight));

        // Formula
        // v = sqrt((gravity * d²) / ((2cos²(ang)) * (d * tan(ang) - (objHeight - y0))))
        double idealVelocity = Math.sqrt((this.gravity * Math.pow(objectiveDistance, 2)) / ((2 * Math.pow(Math.cos(angleRadians), 2)) * (objectiveDistance * Math.tan(angleRadians) - (this.objectiveHeight - this.launcherHeight))));


        double vBase = (0.1 + 2.51 * idealVelocity) * 1.04;

        double k = 0.0370 * objectiveDistance * objectiveDistance - 0.2175 * objectiveDistance + 1.2425;

        double launcherVelocity = (vBase * k) * 1.01715;

        return new double[] {idealVelocity, angle};
    
    }
    
    public void updateLauncherVelocityAndRps() {
        // Updates every second the variables
        
        launcherLinearVelocity = getVelocity();
    }
    
    public double getVelocityM() {
        // Returns the launcher linear velocity
        return launcherLinearVelocity;
    }

    public double getVelocity() {

        double currentTick = launcherMotor.getCurrentPosition();

        double dTicks = currentTick - lastTick;

        double dt = timerVelocityT.seconds();

        timerVelocityT.reset();
        lastTick = currentTick;


        double velocity = dTicks / dt;

        return velocity / encoderTicksPerRotation * launcherWheelCircumference / 100;

    }

    public double goldenWeightedAverage(double lighter, double heavier) {
        double phi = (1 + Math.sqrt(5)) / 2;

        double wHeavier = 1 / phi;
        double wLighter = 1 - wHeavier;


        return wLighter * lighter + wHeavier * heavier;
    }

    public void adaptFilter(double error, double tauMin, double tauMax, double errorMax) {
        double e;
        double k;

        e = Math.abs(error);
        k = Math.min(e / errorMax, 1.0);

        this.tau = tauMax - k * (tauMax - tauMin);

        valueFilter();
    }

    public void valueFilter() {
        // Resets the filter with a velocityValue
        if(!this.filterInit) {
            valueFiltered = getVelocity();
            this.filterInit = true;
            return;
        }

        // Gets the delta time
        double dt = filterTimer.time();
        filterTimer.reset();

        updateLauncherVelocityAndRps();

        // Gets alpha based on the natural exponential for a
        double alpha = 1 - Math.exp(-(dt / this.tau));
        this.valueFiltered = valueFiltered + alpha * (getVelocity() - valueFiltered);
        if(Double.isNaN(this.valueFiltered)) {
            this.valueFiltered = lastFilter;
        }
        lastFilter = valueFiltered;
    }

    public double[] PIDUpdate(double value, double target, double KP, double KD, double lastError, double lastI) {
        // Base variables
        double KI = 0.00001;
        KI = 0;

        double IMax = 50;

        double dt = timerPIDUpdate.seconds();
        timerPIDUpdate.reset();

        double dtMin = 0.005;
        double dtMax = 0.1;

        dt = Math.max(dtMin, Math.min(dtMax, dt));


        // Manipulates the values and get the respective correction
        double error = target - value;

        double integral;

        if(Math.abs(error) < .25)
            integral = lastI;
        else
            integral = 0;

        double proportional = error * KP;
        integral = integral + error;

        integral = Math.max(-IMax, Math.min(IMax, integral));

        double ki = integral * KI;
        double derivative = error - lastError;
        double kd = derivative * KD;
        kd = kd / dt;
        double correction = proportional + ki + kd;
        
        return new double[] {correction, error, integral};
    }

    public void setVelocityPIDFOp(double targetVelocity, Telemetry telemetry) {
        // Base variables
        double currentVelocity, correction, feedforward, error;
        double[] pidValues;
        double[] pidJuniorValues;

        final double tauMax = 0.25;
        final double tauMin = 0.03;
        final double errorMax = 0.5;

        // Feedforward
        // P = 0.128 * v - 0.002
        feedforward = 0.04203 * targetVelocity - 0.00474;

        double vFast = getVelocity();
        double vStable = this.valueFiltered;

        currentVelocity = goldenWeightedAverage(vFast, vStable);

        error = Math.abs(targetVelocity - currentVelocity);

        adaptFilter(error, tauMin, tauMax, errorMax);

        updateLauncherVelocityAndRps();


        // PID values based on the launcher velocity
        pidValues = PIDUpdate(currentVelocity, targetVelocity, CKP, CKD, lastError, lastI);
        correction = pidValues[0];
        lastError = pidValues[1];
        lastI = pidValues[2];

        launcherJuniorMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        pidJuniorValues = PIDUpdate(launcherJuniorMotor.getVelocity(), t2, CKP2, CKD2, lastErrorJunior, lastIJunior);
        correctionJunior = pidJuniorValues[0];
        lastErrorJunior = pidJuniorValues[1];
        lastIJunior = pidJuniorValues[2];


        // Motor correction
        launcherMotor.setPower(feedforward + correction);
        launcherJuniorMotor.setPower(correctionJunior);

        telemetry.addData("ff", launcherJuniorMotor.getVelocity());
        telemetry.addData("cor", correctionJunior);
        telemetry.addData("vel", lastErrorJunior);
        telemetry.addData("vfast", lastIJunior);
        telemetry.addData("vstable", vStable);
        telemetry.addData("tar", targetVelocity);
    }

    public void setVelocityBasedOnCam(boolean start, Cam cam) {

        // Gets the target distance and needed velocity
        cam.tau = 0.1;

        double targetDistance = cam.valueFiltered / 100;
        double neededVelocity = getLauncherNeededAngleAndVelocity(targetDistance)[0];
        double realVelocity = neededVelocity;

        // Sets the launcher to the correct amount of power
        if(start) {
           // setVelocityPIDFOp(realVelocity);
        } else {
            runLauncher(false);
        }
    }


    public void setVelocityBasedOnMapx(int side, Mapx mapx, boolean start) {

        // Gets the target distance and needed velocity
        double targetDistance = mapx.getGoalDistance(side);
        double neededVelocity = getLauncherNeededAngleAndVelocity(targetDistance)[0];
        double realVelocity = neededVelocity;

        // Sets the launcher to the correct amount of power
        if(start) {
            //setVelocityPIDFOp(realVelocity);
        } else {
            runLauncher(false);
        }
    }


    public void runLauncher(boolean start, double power) {
        // Run launcher with variable power
        if(start)
            launcherMotor.setPower(power);
        else
            launcherMotor.setPower(0);
    }
    
    public void runLauncher(boolean start) {
        // Run launcher with static power
        if(start)
            launcherMotor.setPower(1);
        else
            launcherMotor.setPower(0);
    }
}