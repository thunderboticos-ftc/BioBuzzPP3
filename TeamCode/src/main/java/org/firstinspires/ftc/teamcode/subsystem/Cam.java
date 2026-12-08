package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Cam {
    private final Limelight3A cam;
    private final Servo camWrapper;

    private final double launcherDistanceFromCam;


    // Filter Variables

    boolean filterInit;
    double valueFiltered;
    double lastFilter;
    ElapsedTime filterTimer;
    double tau;


    public Cam(Limelight3A cam, Servo camWrapper) {
        filterTimer = new ElapsedTime();

        filterTimer.startTime();

        this.camWrapper = camWrapper;

        this.cam = cam;
        this.launcherDistanceFromCam = 30;
        cam.pipelineSwitch(0);
        cam.start();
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

    public double getAprilTagDistance() {
        double ta = getAprilTagResults()[2];
        double distanceCalibrator = 175.9266;
        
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
        double angle = 300 *  camWrapper.getPosition();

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
