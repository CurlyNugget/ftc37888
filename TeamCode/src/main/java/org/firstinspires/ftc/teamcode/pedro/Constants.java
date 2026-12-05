package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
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

    /** Stores the robot's last known field pose at the end of Autonomous for TeleOp handoff. */
    public static Pose lastAutoPose = null;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left");
        c.frontRightName.set("front_right");
        c.backLeftName.set("back_left");
        c.backRightName.set("back_right");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    private static PinpointConfig createLocalizerConfig(PinpointLocalizer.ResetMode resetMode) {
        return new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            c.xPodOffset.set(8.179105623500554);
            c.yPodOffset.set(-7.203879168653113);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.resetMode.set(resetMode);
        });
    }

    public static PinpointConfig localizerConfig =
            createLocalizerConfig(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);

    public static PinpointConfig teleOpLocalizerConfig =
            createLocalizerConfig(PinpointLocalizer.ResetMode.NONE);

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.19739182077971298);
                Controller secondaryTranslationalForward = Controller.proportional(0.07293100337151256);
                Controller primaryTranslationalLateral = Controller.proportional(0.2573685995522516);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09509082051892115);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01691536795087137));
                c.brake.set(Controller.proportionalFeedforward(0.014378062758240663));

                c.headingFeedback.set(Controller.proportional(3.1036106414978044));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.044611969297290374, 0.008077993516169429));

                c.linearBrakeCoefficients.set(Matrix.diag(0.056887297179520624, 0.0521358181079906));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015291996180716344, 0.0015214901605772977));

                c.maxAchievableForwardVelocity.set(63.01626911245613);
                c.maxAchievableStrafeVelocity.set(53.45362324635509);
                c.naturalForwardDeceleration.set(33.24937912188539);
                c.naturalStrafeDeceleration.set(59.91427712383642);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static Follower createTeleOp(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, teleOpLocalizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}