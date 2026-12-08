package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Turret {

    private final Servo turretServo;
    private final Cam cam;

    private boolean tracking;

    private double initialPosition;
    private double currentPosition;

    private ElapsedTime timerPIDUpdate;
    private double lastError;
    private double lastI;


    public Turret(Servo turretServo, Cam cam) {

        this.turretServo = turretServo;
        this.cam = cam;

        this.tracking = false;

        this.initialPosition = 0;

        timerPIDUpdate = new ElapsedTime();

        timerPIDUpdate.reset();
        timerPIDUpdate.startTime();

    }



    public double[] PIDUpdate(double value, double target, double KP, double KD, double lastError, double lastI) {
        // Base variables
        double KI = 0.0001;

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


    public void Update() {

        this.currentPosition = turretServo.getPosition();

        if(this.tracking) {

            double tx = cam.getAprilTagResults()[0];

            double[] pidValues = PIDUpdate(tx, 0, 0, 0, lastError, lastI);

            double correction = pidValues[0];
            lastError = pidValues[1];
            lastI = pidValues[2];


            double newPosition = currentPosition + correction;
            newPosition = Math.max(0.0, Math.min(1.0, newPosition));


            turretServo.setPosition(newPosition);

        }

    }

    public void EnableTracking() {

        this.tracking = true;

    }

    public void DisableTracking() {

        this.tracking = false;

    }

}
