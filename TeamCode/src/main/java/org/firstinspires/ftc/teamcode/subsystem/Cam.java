package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Cam {
    private final Limelight3A cam;
    private final Servo camWrapper;

    private final double launcherDistanceFromCam;

    private ElapsedTime timerPIDUpdate;
    private double lastError;
    private double lastI;


    // Filter Variables

    boolean filterInit;
    double valueFiltered;
    double lastFilter;
    ElapsedTime filterTimer;
    double tau;






    private enum LimelightState {
        SEARCHING,
        TRACKING
    }

    private LimelightState limelightState = LimelightState.SEARCHING;

    private double lastLLPosition = 0.2;

    private double searchDirection = 1.0;

    private static final double LL_CENTER = 0.5;
    private static final double LL_MIN = 0.45;
    private static final double LL_MAX = 0.82;

    private static final double LL_KP = 0.00045;
    private static final double LL_MAX_SPEED = 0.06;

    private static final double SEARCH_SPEED = 0.12;
    private static final double LL_DEADBAND = 0.4;

    private ElapsedTime timerLL = new ElapsedTime();


    public Cam(Limelight3A cam, Servo camWrapper) {
        filterTimer = new ElapsedTime();

        filterTimer.startTime();

        this.camWrapper = camWrapper;

        this.cam = cam;
        this.launcherDistanceFromCam = 30;
        cam.pipelineSwitch(0);

        cam.start();


        this.timerPIDUpdate = new ElapsedTime();

        this.timerPIDUpdate.startTime();
        this.timerPIDUpdate.reset();

        this.lastError = 0;
        this.lastI = 0;

    }


    public double goldenWeightedAverage(double lighter, double heavier) {
        double phi = (1 + Math.sqrt(5)) / 2;

        double wHeavier = 1 / phi;
        double wLighter = 1 - wHeavier;


        return wLighter * lighter + wHeavier * heavier;
    }

    public void valueFilter() {
        // Resets the filter with a velocityValue
        if (!this.filterInit) {
            valueFiltered = getAprilTagDistance();
            this.filterInit = true;
            return;
        }
        if(getAprilTagDistance() < 0)
            return;

        // Gets the delta time
        double dt = filterTimer.time();
        filterTimer.reset();

        // Gets alpha based on the natural exponential for a
        double alpha = 1 - Math.exp(-(dt / this.tau));
        this.valueFiltered = valueFiltered + alpha * (getAprilTagDistance() - valueFiltered);
        if(Double.isNaN(this.valueFiltered)) {
            this.valueFiltered = lastFilter;
        }
        lastFilter = valueFiltered;
    }



    public double[] PIDUpdate(double value, double target, double KP, double KD, double lastError, double lastI) {
        // Base variables
        double KI = 0.00001;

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
    public void fixLimelight(Telemetry telemetry) {

        double dt = timerLL.seconds();
        timerLL.reset();

        dt = Math.max(0.001, Math.min(dt, 0.05));

        double ty = -getAprilTagResults()[1];

        boolean targetFound = ty != 100 && Double.isFinite(ty);

        // SEARCH MODE
        if (!targetFound) {

            limelightState = LimelightState.SEARCHING;

            double correction = searchDirection * SEARCH_SPEED * dt;

            lastLLPosition += correction;

            if (lastLLPosition >= LL_MAX) {
                lastLLPosition = LL_MAX;
                searchDirection = -1.0;
            }

            if (lastLLPosition <= LL_MIN) {
                lastLLPosition = LL_MIN;
                searchDirection = 1.0;
            }

            camWrapper.setPosition(lastLLPosition);

            telemetry.addData("LL State", "SEARCHING");
            telemetry.addData("LL Position", lastLLPosition);
            telemetry.addData("LL Direction", searchDirection);

            return;
        }

        // TRACKING MODE
        limelightState = LimelightState.TRACKING;

        double error = -ty;

        if (Math.abs(error) < LL_DEADBAND) {
            error = 0;
        }

        double correction = error * LL_KP;

        double maxStep = LL_MAX_SPEED * dt;

        correction = Math.max(
                -maxStep,
                Math.min(maxStep, correction)
        );

        lastLLPosition += correction;

        lastLLPosition = Math.max(
                LL_MIN,
                Math.min(LL_MAX, lastLLPosition)
        );

        camWrapper.setPosition(lastLLPosition);

        telemetry.addData("LL State", "TRACKING");
        telemetry.addData("LL TY", ty);
        telemetry.addData("LL Error", error);
        telemetry.addData("LL Position", lastLLPosition);
        telemetry.addData("LL Correction", correction);
    }
    public double getAprilTagDistance() {
        double ta = getAprilTagResults()[2];
        double distanceCalibrator = 68.01;
        
        // Confirm if the april tag is in the camera FOV
        if(ta == -1)
            return -1;
        
        // Get the distance by using april tag area on the screen and the calibrator
        // d = k * (1 / sqrt(ta))

        // Variables being set
        // A constant for calibrate the distance
        return (distanceCalibrator * (1 / Math.sqrt(ta))) + launcherDistanceFromCam;
    }

    public double getTargetDistance() {
        double directDistance = getAprilTagDistance();

        if (directDistance < 0) {
            return -1;
        }

        // 300 is the max angle of camera, this can transform the normalized position in real angle
        double angle = 300 * (0.92 - camWrapper.getPosition());

        // Return the horizontal distance based in diagonal distance
        return Math.cos(Math.toRadians(angle)) * directDistance;
    }

    public double[] getAprilTagResults() {
        LLResult results = cam.getLatestResult();
        double tx = results.getTx();
        double ty = results.getTy();
        double ta = results.getTa();
        
        if(!results.isValid())
            return new double[] {-100, -100, -100};
            
        return new double[] {tx, ty, ta};
    }
}
