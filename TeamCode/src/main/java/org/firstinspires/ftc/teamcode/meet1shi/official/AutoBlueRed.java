package org.firstinspires.ftc.teamcode.meet1shi.official;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "MEET 1: Auto (3 Balls, 1 DIH)", group = "0")
public class AutoBlueRed extends LinearOpMode {

    // Drivetrain Motors
    private DcMotorEx frontLeft = null;
    private DcMotorEx frontRight = null;
    private DcMotorEx backLeft = null;
    private DcMotorEx backRight = null;

    // Shooter Constants & Tuning (matches ShooterTesting / intakeShoot)
    private static final double INTAKE_POWER = 1.0;
    private static final double TARGET_RPM = 2950.0;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private static final double SHOOTER_KP = 280.0;
    private static final double SHOOTER_KI = 0.1;
    private static final double SHOOTER_KD = 2.0;
    private static final double SHOOTER_KF = 21.0;

    // Feed Thru CRServo Constants
    private static final double FEED_SERVO_ACTIVE = -1.0;
    private static final double FEED_SERVO_STOP = 0.0;
    private static final double FEED_DURATION_SECONDS = 15.0;

    // Movement & Ramp durations
    private static final double STRAFE_TIME_SECONDS = 1.55; // ~9 inches left strafe
    private static final double RAMP_UP_TIME_SECONDS = 6.0; // 5 seconds for flywheel to charge / ramp up
    private static final double BACKWARD_TIME_SECONDS = 2.72; // ~32 inches backward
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

        // Initialize Intake Motor
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0.0);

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

        // Phase 1: Charge first for 5 secs (Flywheel ramp up)
        telemetry.addData("Status", "Charging flywheel to 2850 RPM for 5 seconds...");
        telemetry.update();

        double targetTicksPerSec = shooterRpmToTicksPerSec(TARGET_RPM);
        shooterMotor.setVelocity(targetTicksPerSec);

        ElapsedTime rampTimer = new ElapsedTime();
        rampTimer.reset();

        while (opModeIsActive() && rampTimer.seconds() < RAMP_UP_TIME_SECONDS) {
            shooterMotor.setVelocity(targetTicksPerSec);
            double actualRpm = shooterTicksPerSecToRpm(shooterMotor.getVelocity());
            telemetry.addData("Flywheel Charging", "Time remaining: %.1f s", RAMP_UP_TIME_SECONDS - rampTimer.seconds());
            telemetry.addData("Target RPM", "%.0f", TARGET_RPM);
            telemetry.addData("Actual RPM", "%.1f", actualRpm);
            telemetry.update();
        }

        // Phase 2: Intaking starts working + feed thru servo runs for 15 secs
        telemetry.addLine("Charging complete! Starting intake and feed servo for 15 seconds...");
        telemetry.update();

        intakeMotor.setPower(INTAKE_POWER);
        feedServo.setPower(FEED_SERVO_ACTIVE);

        ElapsedTime feedTimer = new ElapsedTime();
        feedTimer.reset();

        while (opModeIsActive() && feedTimer.seconds() < FEED_DURATION_SECONDS) {
            shooterMotor.setVelocity(targetTicksPerSec);
            intakeMotor.setPower(INTAKE_POWER);
            double actualRpm = shooterTicksPerSecToRpm(shooterMotor.getVelocity());
            telemetry.addData("Intake & Shooting", "Time remaining: %.1f s", FEED_DURATION_SECONDS - feedTimer.seconds());
            telemetry.addData("Actual RPM", "%.1f", actualRpm);
            telemetry.update();
        }

        // Stop intake, feed servo, and shooter motor
        intakeMotor.setPower(0.0);
        feedServo.setPower(FEED_SERVO_STOP);
        shooterMotor.setPower(0.0);

        // Phase 3: Move left 9 inches
        telemetry.addLine("Moving left 9 inches...");
        telemetry.update();
        strafeLeft(DRIVE_POWER, STRAFE_TIME_SECONDS);

        // Phase 4: Move backward 32 inches
        telemetry.addLine("Moving backward 32 inches...");
        telemetry.update();
        driveBackward(DRIVE_POWER, BACKWARD_TIME_SECONDS);

        // Run completed
        telemetry.addLine("Autonomous completed!");
        telemetry.update();
    }

    private void driveBackward(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        frontLeft.setPower(-power);
        frontRight.setPower(-power);
        backLeft.setPower(-power);
        backRight.setPower(-power);

        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Driving Backward", "Time: %.2f / %.2f s", timer.seconds(), seconds);
            telemetry.update();
        }

        setDrivePower(0.0);
    }

    private void strafeLeft(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        // Corrected strafe left power distribution (ensures robot goes left instead of right)
        frontLeft.setPower(power);
        backLeft.setPower(-power);
        frontRight.setPower(-power);
        backRight.setPower(power);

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