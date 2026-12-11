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
        c.frontLeftName.set("lf");
        c.frontRightName.set("rb");
        c.backLeftName.set("lb");
        c.backRightName.set("rf");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.49712017389733);
        c.yPodOffset.set(-1.9254451661598027);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3215567437331551);
                Controller secondaryTranslationalForward = Controller.proportional(0.11880662465496429);
                Controller primaryTranslationalLateral = Controller.proportional(0.4308890382018475);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1592019860484335);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011721054566724008));
                c.brake.set(Controller.proportionalFeedforward(0.009962896381715406));

                c.headingFeedback.set(Controller.proportional(4.471760193942119));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056249613205795704, 0.0049178236402503146));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11908011628024116, 0.0783086769029241));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010624382163563493, 0.0016669027674416825));

                c.maxAchievableForwardVelocity.set(67.9910201233166);
                c.maxAchievableStrafeVelocity.set(61.48332647470143);
                c.naturalForwardDeceleration.set(24.642923789985993);
                c.naturalStrafeDeceleration.set(49.11477658833137);
            }
    );



}