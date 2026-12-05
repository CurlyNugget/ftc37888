package org.firstinspires.ftc.teamcode.meet1shi;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOp Movement (Red)", group = "TeleOp")
public class TeleOpMovement extends LinearOpMode {

    // Speed presets
    private static final double FAST_SPEED = 1.0;
    private static final double SLOW_SPEED = 0.5;
    private static final double STICK_DEADBAND = 0.08;

    // Auto-move target coordinates (inches, degrees)
    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();
    private static final Pose AUTO_TARGET_POSE = POSE_FACTORY.of(12.8, 90.7, 0.0);
    private static final double HOLD_THRESHOLD_INCHES = 1.0;

    // PedroPathing Follower (manages drive motors without encoders + Pinpoint localizer)
    private Follower follower;

    // Control Hub IMU for field-centric driving
    private IMU imu;

    // Drive state
    private double maxSpeed = FAST_SPEED;
    private boolean fieldCentric = false;
    private boolean wasAutoMoveHeld = false;

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("TeleOp Movement (Red) Initialized");
        telemetry.addData("Starting Pose", Constants.lastAutoPose != null
                ? "Restored from Auto"
                : "Fresh Start (No Auto Pose)");
        telemetry.addLine("Left Stick: Drive/Strafe | Right Stick: Turn");
        telemetry.addLine("Cross (X): Fast Mode | Square: Slow Mode");
        telemetry.addLine("D-Pad Right: Toggle Robot/Field-Centric");
        telemetry.addLine("Triangle: Reset Field-Centric Heading");
        telemetry.addLine("Hold M1 (Circle): Auto-Move to (12.8, 90.7, 0 deg)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Speed mode selection (REV USB PS4 Compatible Gamepad)
            if (gamepad1.cross) {
                maxSpeed = FAST_SPEED;
            } else if (gamepad1.square) {
                maxSpeed = SLOW_SPEED;
            }

            // Toggle between Robot-Centric and Field-Centric with D-Pad Right
            if (gamepad1.dpadRightWasPressed()) {
                fieldCentric = !fieldCentric;
            }

            // Reset IMU yaw to 0 for Field-Centric mode with Triangle
            if (gamepad1.triangleWasPressed()) {
                imu.resetYaw();
            }

            // M1 back paddle on REV-31-2983 PS4 gamepad maps to Circle by default
            boolean autoMoveHeld = gamepad1.circle;

            if (autoMoveHeld) {
                if (!wasAutoMoveHeld) {
                    startAutoMove();
                }
            } else {
                // Manual driving
                double forward = shapeInput(-gamepad1.left_stick_y);
                double right = shapeInput(gamepad1.left_stick_x);
                double rotate = shapeInput(gamepad1.right_stick_x);

                driveManual(forward, right, rotate);
            }

            wasAutoMoveHeld = autoMoveHeld;

            follower.update();
            updateTelemetry(autoMoveHeld);
        }

        follower.stop();
        follower.update();
    }

    private void initializeHardware() {
        // Restore Auto pose with ResetMode.NONE when Auto ran first; otherwise recalibrate for standalone testing
        if (Constants.lastAutoPose != null) {
            follower = Constants.createTeleOp(hardwareMap);
            follower.setPose(Constants.lastAutoPose);
        } else {
            follower = Constants.create(hardwareMap);
        }
        follower.update();

        // Control Hub mounted flat: logo facing UP, USB ports FORWARD (servo ports toward bottom/back)
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(orientationOnRobot));
    }

    private void startAutoMove() {
        Pose currentPose = follower.pose();
        if (currentPose.distance(AUTO_TARGET_POSE) > HOLD_THRESHOLD_INCHES) {
            Path autoPath = Paths.line(currentPose, AUTO_TARGET_POSE)
                    .constant(AUTO_TARGET_POSE);
            follower.follow(autoPath);
        } else {
            follower.hold(AUTO_TARGET_POSE);
        }
    }

    private double shapeInput(double input) {
        if (Math.abs(input) < STICK_DEADBAND) {
            return 0.0;
        }
        return Math.signum(input) * input * input;
    }

    private void driveManual(double forward, double right, double rotate) {
        final double driveForward;
        final double driveRight;

        if (fieldCentric) {
            double theta = Math.atan2(forward, right);
            double r = Math.hypot(right, forward);

            double adjustedTheta = AngleUnit.normalizeRadians(
                    theta - imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)
            );

            driveForward = r * Math.sin(adjustedTheta);
            driveRight = r * Math.cos(adjustedTheta);
        } else {
            driveForward = forward;
            driveRight = right;
        }

        // Normalize before applying maxSpeed so slow mode caps every wheel at 50%
        double maxSum = Math.max(1.0, Math.abs(driveForward) + Math.abs(driveRight) + Math.abs(rotate));
        double scale = maxSpeed / maxSum;

        // PedroPathing manual() uses +forward, +lateral=LEFT, +heading=CCW
        follower.manual(driveForward * scale, -driveRight * scale, -rotate * scale);
    }

    private void updateTelemetry(boolean autoMoveHeld) {
        Pose pose = follower.pose();
        double imuHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        telemetry.addData("Mode", autoMoveHeld
                ? "AUTO MOVE (M1 Held)"
                : (fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC"));
        telemetry.addData("Speed Mode (X=Fast / Sq=Slow)", maxSpeed == FAST_SPEED ? "FAST (100%)" : "SLOW (50%)");
        telemetry.addData("Pinpoint Pose", "X: %.2f in, Y: %.2f in, H: %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Dist to Target", "%.2f in", pose.distance(AUTO_TARGET_POSE));
        telemetry.addData("IMU Heading (Triangle=Reset)", "%.1f deg", imuHeadingDeg);
        telemetry.update();
    }
}
