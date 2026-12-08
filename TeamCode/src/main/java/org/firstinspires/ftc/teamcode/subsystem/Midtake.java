package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.core.RobotConstants;

public class Midtake {

    private final DcMotor midtakeMotor;


    public Midtake(DcMotor midtakeMotor) {

        this.midtakeMotor = midtakeMotor;

        this.midtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

    }


    public void runMidtake(boolean run) {

        if(run) {
            midtakeMotor.setPower(RobotConstants.intakePower);
        } else {
            midtakeMotor.setPower(0);
        }

    }

    public void runMidtake(double power) {

        midtakeMotor.setPower(power);

    }

    public void ejectMidtake(boolean eject) {

        if(eject) {
            midtakeMotor.setPower(-RobotConstants.intakePower);
        } else {
            midtakeMotor.setPower(0);
        }

    }

}
