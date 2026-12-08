package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.core.RobotConstants;

public class Intake {

    private final DcMotor intakeMotor;
    private final Servo flowerServo;


    public Intake(DcMotor intakeMotor, Servo flowerServo) {

        this.intakeMotor = intakeMotor;
        this.flowerServo = flowerServo;

    }



    public void runIntake(boolean run) {

        if(run) {
            intakeMotor.setPower(RobotConstants.intakePower);
        } else {
            intakeMotor.setPower(0);
        }

    }

    public void ejectIntake(boolean eject) {

        if(eject) {
            intakeMotor.setPower(-RobotConstants.intakePower);
        } else {
            intakeMotor.setPower(0);
        }

    }


    public void upFlower() {

        flowerServo.setPosition(0);

    }

    public void downFlower() {

        flowerServo.setPosition(0.25);

    }

}
