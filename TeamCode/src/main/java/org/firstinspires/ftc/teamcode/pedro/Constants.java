package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorLeftFront");
        c.frontRightName.set("motorRightFront");
        c.backLeftName.set("motorLeftBack");
        c.backRightName.set("motorRightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-6.237843430887057);
        c.yPodOffset.set(-5.897369985505352);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(3.274425002532305);
                Controller secondaryTranslationalForward = Controller.proportional(1.2098125441882146);
                Controller primaryTranslationalLateral = Controller.proportional(1.4574324016990292);
                Controller secondaryTranslationalLateral = Controller.proportional(0.5384823291167887);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.03256312841818958));
                c.brake.set(Controller.proportionalFeedforward(0.02767865915546114));

                // c.headingFeedback.set(Controller.proportional(6.543194637757581));
                c.headingFeedback.set(Controller.proportional(1));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07737512604492615, 0.004138196329181534));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06316808422767325, 0.12758868455212846));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0030034358157150737, -2.0458315134522267E-4));

                c.maxAchievableForwardVelocity.set(44.06781563185948);
                c.maxAchievableStrafeVelocity.set(34.84172492702754);
                c.naturalForwardDeceleration.set(59.925829542498086);
                c.naturalStrafeDeceleration.set(83.79836402151888);
            }
    );
}