package org.firstinspires.ftc.teamcode.meet1shi.TestingTogether;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Intake & Shooter Combined (with Drive)", group = "TeleOp")
public class intakeShoot extends LinearOpMode {

    // Drive Speed presets
    private static final double FAST_SPEED = 1.0;
    private static final double SLOW_SPEED = 0.5;
    private static final double STICK_DEADBAND = 0.08;

    // Auto-move target coordinates (inches, degrees)
    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();
    private static final Pose AUTO_TARGET_POSE = POSE_FACTORY.of(12.8, 90.7, 0.0);
    private static final double HOLD_THRESHOLD_INCHES = 1.0;

    // PedroPathing Follower & IMU
    private Follower follower;
    private IMU imu;
    private double maxSpeed = FAST_SPEED;
    private boolean fieldCentric = false;
    private boolean wasAutoMoveHeld = false;

    // Intake Motor Constants
    private static final double INTAKE_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.1;

    // Intake Servo Constants
    private static final double INTAKE_SERVO_FORWARD = 1.0;
    private static final double INTAKE_SERVO_STOP = 0.5;

    // Feed Thru CRServo Constants (CR Servos use power: -1.0 to 1.0, 0.0 stops)
    private static final double FEED_SERVO_ACTIVE = -1.0;
    private static final double FEED_SERVO_STOP = 0.0;

    // Shooter Constants & Tuning
    private static final double DEFAULT_TARGET_RPM = 2850.0;
    private static final double RPM_STEP = 50.0;
    private static final double READY_TOLERANCE_RPM = 40.0;
    private static final double TICKS_PER_REV = 28.0;

    private static final double SHOOTER_KP = 220.0;
    private static final double SHOOTER_KI = 0.1;
    private static final double SHOOTER_KD = 1.0;
    private static final double SHOOTER_KF = 20.5;

    @Override
    public void runOpMode() {
        initializeHardware();

        // Hardware initialization for Intake, Shooter & Servos
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Servo intakeServo = hardwareMap.get(Servo.class, "left_servo_flower");
        CRServo feedServo = hardwareMap.get(CRServo.class, "feed_servo");

        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);

        // State variables
        boolean intakeServoActive = false;
        double intakeServoPosition = INTAKE_SERVO_STOP;
        String intakeServoState = "STOPPED";

        boolean feedingActive = false;

        boolean shooterOn = false;
        double targetRpm = DEFAULT_TARGET_RPM;

        telemetry.addLine("Intake & Shooter Combined (with Drive) Initialized");
        telemetry.addLine("--- GAMEPAD 1 (DRIVE & INTAKE) ---");
        telemetry.addLine("Left Stick: Drive/Strafe | Right Stick: Turn");
        telemetry.addLine("Left Bumper: Toggle Fast/Slow Speed");
        telemetry.addLine("D-Pad Right: Toggle Robot/Field-Centric | Triangle: Reset Heading");
        telemetry.addLine("Hold Right Bumper: Intake In | Hold Right Trigger: Outtake");
        telemetry.addLine("--- GAMEPAD 2 (OPERATOR) ---");
        telemetry.addLine("Triangle: Toggle Flower Servo (Forward/Stop)");
        telemetry.addLine("D-Pad Up (or Right Bumper): Toggle Feed-Thru CRServo (Active/Stop)");
        telemetry.addLine("Left Bumper: Toggle Shooter ON/OFF | D-Pad Right/Down: +/- 50 RPM");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ==================== GAMEPAD 1: Drive ====================
            if (gamepad1.leftBumperWasPressed()) {
                maxSpeed = (maxSpeed == FAST_SPEED) ? SLOW_SPEED : FAST_SPEED;
            }

            if (gamepad1.dpadRightWasPressed()) {
                fieldCentric = !fieldCentric;
            }

            if (gamepad1.triangleWasPressed()) {
                imu.resetYaw();
            }

            boolean autoMoveHeld = gamepad1.circle;
            if (autoMoveHeld) {
                if (!wasAutoMoveHeld) {
                    startAutoMove();
                }
            } else {
                double forward = shapeInput(-gamepad1.left_stick_y);
                double right = shapeInput(gamepad1.left_stick_x);
                double rotate = shapeInput(gamepad1.right_stick_x);
                driveManual(forward, right, rotate);
            }
            wasAutoMoveHeld = autoMoveHeld;

            // ==================== GAMEPAD 1: Intake Motor ====================
            final String intakeMotorState;
            if (gamepad1.right_bumper) {
                intakeMotor.setPower(INTAKE_POWER);
                intakeMotorState = "INTAKING (IN)";
            } else if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                intakeMotor.setPower(-INTAKE_POWER);
                intakeMotorState = "OUTTAKING (OUT)";
            } else {
                intakeMotor.setPower(0.0);
                intakeMotorState = "STOPPED";
            }

            // ==================== GAMEPAD 2: Intake Servo (Flower) Toggle ====================
            if (gamepad2.triangleWasPressed()) {
                intakeServoActive = !intakeServoActive;
            }

            if (intakeServoActive) {
                intakeServoPosition = INTAKE_SERVO_FORWARD;
                intakeServoState = "FORWARD (1.0)";
            } else {
                intakeServoPosition = INTAKE_SERVO_STOP;
                intakeServoState = "STOPPED (0.5)";
            }
            intakeServo.setPosition(intakeServoPosition);

            // ==================== GAMEPAD 2: Shooter & Feed Thru CRServo ====================
            if (gamepad2.leftBumperWasPressed()) {
                shooterOn = !shooterOn;
            }

            // Shooter RPM adjustments using D-Pad Right (+50) and D-Pad Down (-50)
            if (gamepad2.dpadRightWasPressed()) {
                targetRpm += RPM_STEP;
            } else if (gamepad2.dpadDownWasPressed()) {
                targetRpm = Math.max(0.0, targetRpm - RPM_STEP);
            }

            if (gamepad2.circleWasPressed()) {
                targetRpm = DEFAULT_TARGET_RPM;
            }

            double targetTicksPerSec = rpmToTicksPerSec(targetRpm);
            if (shooterOn) {
                shooterMotor.setVelocity(targetTicksPerSec);
            } else {
                shooterMotor.setPower(0.0);
            }

            // Feed-Thru CRServo Toggle using D-Pad Up or Right Bumper (0.0 stops a CR servo)
            if (gamepad2.dpadUpWasPressed() || gamepad2.rightBumperWasPressed()) {
                feedingActive = !feedingActive;
            }

            if (feedingActive) {
                feedServo.setPower(FEED_SERVO_ACTIVE);
            } else {
                feedServo.setPower(FEED_SERVO_STOP);
            }

            follower.update();

            // ==================== Telemetry ====================
            Pose pose = follower.pose();
            double actualTicksPerSec = shooterMotor.getVelocity();
            double actualRpm = ticksPerSecToRpm(actualTicksPerSec);
            double errorRpm = targetRpm - actualRpm;

            final String shooterStatus;
            if (!shooterOn) {
                shooterStatus = "OFF";
            } else if (Math.abs(errorRpm) <= READY_TOLERANCE_RPM) {
                shooterStatus = "AT SPEED (READY)";
            } else {
                shooterStatus = "RAMPING / RECOVERING";
            }

            telemetry.addData("=== DRIVE ===", autoMoveHeld ? "AUTO MOVE" : (fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC"));
            telemetry.addData("Speed Mode", maxSpeed == FAST_SPEED ? "FAST (100%)" : "SLOW (50%)");
            telemetry.addData("Pinpoint Pose", "X: %.2f, Y: %.2f, H: %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));

            telemetry.addData("=== INTAKE ===", intakeMotorState);
            telemetry.addData("Intake Servo", "%s (%.2f)", intakeServoState, intakeServo.getPosition());

            telemetry.addData("=== SHOOTER & FEED ===", shooterStatus);
            telemetry.addData("Target / Actual RPM", "%.0f / %.1f", targetRpm, actualRpm);
            telemetry.addData("Shooter Current (A)", "%.2f", shooterMotor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Feed CRServo Power", "%.2f", feedServo.getPower());
            telemetry.update();
        }

        // Safe shutdown on stop
        follower.stop();
        follower.update();
        intakeMotor.setPower(0.0);
        intakeServo.setPosition(INTAKE_SERVO_STOP);
        feedServo.setPower(FEED_SERVO_STOP);
        shooterMotor.setPower(0.0);
    }

    private void initializeHardware() {
        if (Constants.lastAutoPose != null) {
            follower = Constants.createTeleOp(hardwareMap);
            follower.setPose(Constants.lastAutoPose);
        } else {
            follower = Constants.create(hardwareMap);
        }
        follower.update();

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

        double maxSum = Math.max(1.0, Math.abs(driveForward) + Math.abs(driveRight) + Math.abs(rotate));
        double scale = maxSpeed / maxSum;

        follower.manual(driveForward * scale, -right * scale, -rotate * scale);
    }

    private static double rpmToTicksPerSec(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / TICKS_PER_REV;
    }
}
