package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHub;
import org.firstinspires.ftc.teamcode.core.RobotMemory;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.opencv.core.Mat;

public class Mapx {

    RobotMemory robotMemory = RobotMemory.INSTANCE;

    Follower follower;

    public double[] positionMeters;
    public double[] positionInches;
    public double heading;

    RobotHub robotHub;


    // goToGoal

    double lastErrorYGoingTo;
    double lastIYGoingTo;
    double lastErrorXGoingTo;
    double lastIXGoingTo;
    double lastErrorAngleGoingTo;
    double lastIAngleGoingTo;


    boolean goingTo;


    public Mapx(HardwareMap hardwareMap) {

        goingTo = false;


        robotHub = RobotHub.getInstance(hardwareMap);
        follower = Constants.create(hardwareMap);

        if(robotMemory.autoFinalPose != null) {
            follower.setPose(robotMemory.autoFinalPose);

        } else {
            follower.setPose(new Pose(72, 72, Math.toRadians(90)));
        }

        this.positionInches = new double[] {follower.pose().x(), follower.pose().y()};
        this.positionMeters = new double[] {follower.pose().x() / 39.37, follower.pose().y() / 39.37}; // Converts to meters
        this.heading = follower.pose().heading();
    }

    public void update() {
        follower.update();

        Pose pose = follower.pose(); // Inches

        this.positionInches = new double[] {pose.x(), pose.y()};
        this.positionMeters = new double[] {pose.x() / 39.37, pose.y() / 39.37}; // Converts to meters

        this.heading = pose.heading();
    }

    public void goToGoal(double[] newPosition, double newHeading, boolean inMeters, boolean started) {
        // Verify if its needed to go
        if(!started) {
            goingTo = false;
            return;
        }

        double heading = this.heading;

        // Base variable values
        double[] pidValuesY;
        double[] pidValuesX;
        double[] pidValuesAngle;

        double correctionY;
        double correctionX;
        double correctionAngle;

        double angle = 0;

        double[] relativePos = new double[2];

        double[] posTargetGoingTo = new double[2];

        // Gets the target position
        double headingOffset = newHeading;
        double goingToAngle = 0;

        posTargetGoingTo[0] = newPosition[0];
        posTargetGoingTo[1] = newPosition[1];


        angle = AngleUnit.normalizeDegrees(Math.toDegrees(heading) - headingOffset);

        // Updates the relative position
        if(inMeters) {
            relativePos[0] = positionMeters[0];
            relativePos[1] = positionMeters[1];
        } else {
            relativePos[0] = positionInches[0];
            relativePos[1] = positionInches[1];
        }


        // PID values for the y axis
        // P -> 0.1
        // D -> 0.03
        pidValuesY = RobotHub.movement.PIDUpdate(relativePos[1], posTargetGoingTo[1], 0.1, 0.03, lastErrorYGoingTo, lastIYGoingTo);
        correctionY = pidValuesY[0];
        lastErrorYGoingTo = pidValuesY[1];
        lastIYGoingTo = pidValuesY[2];

        // PID values for the X axis
        // P -> 0.2
        // D -> 0.004
        pidValuesX = RobotHub.movement.PIDUpdate(relativePos[0], posTargetGoingTo[0], 0.2, 0.004, lastErrorXGoingTo, lastIXGoingTo);
        correctionX = pidValuesX[0];
        lastErrorXGoingTo = pidValuesX[1];
        lastIXGoingTo = pidValuesY[2];


        // PID values for the angle
        // P -> 0.02
        // D -> 0.0005
        pidValuesAngle = RobotHub.movement.PIDUpdate(angle, goingToAngle, 0.02, 0.0005, lastErrorAngleGoingTo, lastIAngleGoingTo);
        correctionAngle = pidValuesAngle[0];
        lastErrorAngleGoingTo = pidValuesAngle[1];
        lastIAngleGoingTo = pidValuesY[2];

        double vxField, vyField, vxRobot, vyRobot;

        vxField = correctionX;
        vyField = correctionY;

        // heading - 90
        vxRobot = vyField * Math.sin(heading) + vxField * Math.cos(heading);
        vyRobot = vyField * Math.cos(heading) - vxField * Math.sin(heading);

        // Correct the motors
        RobotHub.movement.runMotors(-correctionAngle + vxRobot - vyRobot,
                +correctionAngle + vxRobot + vyRobot,
                -correctionAngle + vxRobot + vyRobot,
                +correctionAngle + vxRobot - vyRobot);
    }

    public double getGoalDistance(int side) {
        // BLUE -> 0
        // RED -> 1

        double[] goalPositionInches;
        double[] goalPositionMeters;

        if(side == 0) {
            goalPositionInches = new double[]{6, 136};
        } else if (side == 1) {
            goalPositionInches = new double[]{138, 136};
        } else {
            goalPositionInches = new double[]{0, 0};
        }

        goalPositionMeters = new double[] {goalPositionInches[0] / 39.37, goalPositionInches[1] / 39.37};

        double xRobotMeters = positionMeters[0];
        double yRobotMeters = positionMeters[1];

        double deltaX = Math.abs(goalPositionMeters[0] - xRobotMeters);
        double deltaY = Math.abs(goalPositionMeters[1] - yRobotMeters);

        double distance = Math.sqrt(Math.pow(deltaX, 2) + Math.pow(deltaY, 2));

        return distance;
    }
}

