package org.firstinspires.ftc.teamcode.meet1shi.AutoRuns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "SimpleAuto", group = "Autonomous")
public class SimpleAuto extends LinearOpMode {

    // Drivetrain Motors
    private DcMotorEx frontLeft = null;
    private DcMotorEx frontRight = null;
    private DcMotorEx backLeft = null;
    private DcMotorEx backRight = null;

    // Shooter Constants & Tuning (matches ShooterTesting / intakeShoot)
    private static final double TARGET_RPM = 2900.0;
    private static final double READY_TOLERANCE_RPM = 40.0;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private static final double SHOOTER_KP = 180.0;
    private static final double SHOOTER_KI = 0.1;
    private static final double SHOOTER_KD = 1.0;
    private static final double SHOOTER_KF = 19.1;

    // Feed Thru CRServo Constants
    private static final double FEED_SERVO_ACTIVE = -1.0;
    private static final double FEED_SERVO_STOP = 0.0;
    private static final double FEED_DURATION_SECONDS = 15.0;

    // Time-based movement durations (adjust these during practice to hit ~10in strafe and ~30in forward)
    private static final double STRAFE_TIME_SECONDS = 1.5;
    private static final double FORWARD_TIME_SECONDS = 2.5;
    private static final double DRIVE_POWER = 0.5;

    @Override
    public void runOpMode() {
        // Initialize Drivetrain Motors (RUN_WITHOUT_ENCODER for time-based driving)
        frontLeft = hardwareMap.get(DcMotorEx.class, "front_left");
        frontRight = hardwareMap.get(DcMotorEx.class, "front_right");
        backLeft = hardwareMap.get(DcMotorEx.class, "back_left");
        backRight = hardwareMap.get(DcMotorEx.class, "back_right");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize Shooter Motor (Shooter uses encoder for velocity PIDF)
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);

        // Initialize Feed Servo
        CRServo feedServo = hardwareMap.get(CRServo.class, "feed_servo");
        feedServo.setPower(FEED_SERVO_STOP);

        telemetry.addLine("SimpleAuto (Time-Based) Initialized");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) return;

        // Phase 1: Ramp up shooter to TARGET_RPM (2900 RPM) and wait until ready
        telemetry.addData("Status", "Ramping up shooter to 2900 RPM...");
        telemetry.update();

        double targetTicksPerSec = shooterRpmToTicksPerSec(TARGET_RPM);
        shooterMotor.setVelocity(targetTicksPerSec);

        while (opModeIsActive()) {
            double actualRpm = shooterTicksPerSecToRpm(shooterMotor.getVelocity());
            double errorRpm = TARGET_RPM - actualRpm;

            telemetry.addData("Shooter Status", Math.abs(errorRpm) <= READY_TOLERANCE_RPM ? "READY (AT SPEED)" : "RAMPING");
            telemetry.addData("Target RPM", "%.0f", TARGET_RPM);
            telemetry.addData("Actual RPM", "%.1f", actualRpm);
            telemetry.update();

            if (Math.abs(errorRpm) <= READY_TOLERANCE_RPM) {
                break;
            }
        }

        // Phase 2: Run feedThruServo for 15 seconds while maintaining shooter speed
        telemetry.addLine("Shooter at speed! Running feedThruServo for 15 seconds...");
        telemetry.update();

        feedServo.setPower(FEED_SERVO_ACTIVE);
        ElapsedTime feedTimer = new ElapsedTime();
        feedTimer.reset();

        while (opModeIsActive() && feedTimer.seconds() < FEED_DURATION_SECONDS) {
            shooterMotor.setVelocity(targetTicksPerSec);
            double actualRpm = shooterTicksPerSecToRpm(shooterMotor.getVelocity());
            telemetry.addData("Feed Phase", "Time remaining: %.1f s", FEED_DURATION_SECONDS - feedTimer.seconds());
            telemetry.addData("Actual RPM", "%.1f", actualRpm);
            telemetry.update();
        }

        // Stop feed servo and shooter motor
        feedServo.setPower(FEED_SERVO_STOP);
        shooterMotor.setPower(0.0);

        // Phase 3: Strafe left using timer
        telemetry.addLine("Strafing left...");
        telemetry.update();
        strafeLeft(DRIVE_POWER, STRAFE_TIME_SECONDS);

        // Phase 4: Drive forward using timer
        telemetry.addLine("Driving forward...");
        telemetry.update();
        driveForward(DRIVE_POWER, FORWARD_TIME_SECONDS);

        // Run completed
        telemetry.addLine("Autonomous completed!");
        telemetry.update();
    }

    private void driveForward(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        frontLeft.setPower(power);
        frontRight.setPower(power);
        backLeft.setPower(power);
        backRight.setPower(power);

        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Driving Forward", "Time: %.2f / %.2f s", timer.seconds(), seconds);
            telemetry.update();
        }

        setDrivePower(0.0);
    }

    private void strafeLeft(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        // Mecanum strafe left power distribution:
        // FL: negative, BL: positive, FR: positive, BR: negative
        frontLeft.setPower(-power);
        backLeft.setPower(power);
        frontRight.setPower(power);
        backRight.setPower(-power);

        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Strafing Left", "Time: %.2f / %.2f s", timer.seconds(), seconds);
            telemetry.update();
        }

        setDrivePower(0.0);
    }

    private void setDrivePower(double power) {
        frontLeft.setPower(power);
        frontRight.setPower(power);
        backLeft.setPower(power);
        backRight.setPower(power);
    }

    private static double shooterRpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private static double shooterTicksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / SHOOTER_TICKS_PER_REV;
    }
}
