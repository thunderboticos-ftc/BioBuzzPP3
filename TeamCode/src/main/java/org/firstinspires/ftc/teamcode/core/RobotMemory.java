package org.firstinspires.ftc.teamcode.core;


import com.pedropathing.math.Pose;

public final class RobotMemory {

    public static RobotMemory INSTANCE = new RobotMemory();

    // Variables with a default value
    public Pose autoFinalPose = new Pose(12, 132, -90);
    public int allianceSide = 0;


    private RobotMemory() {}
}
