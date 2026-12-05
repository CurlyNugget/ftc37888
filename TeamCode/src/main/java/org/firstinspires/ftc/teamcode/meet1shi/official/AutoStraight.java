package org.firstinspires.ftc.teamcode.meet1shi.official;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "MEET 1: ONLY Straight Auto", group = "0")
public class AutoStraight extends LinearOpMode {

    // Drivetrain Motors
    private DcMotorEx frontLeft = null;
    private DcMotorEx frontRight = null;
    private DcMotorEx backLeft = null;
    private DcMotorEx backRight = null;

    // Movement duration for ~3 inches forward
    private static final double FORWARD_TIME_SECONDS = 0.25;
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

        telemetry.addLine("OnlyStraight Initialized");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) return;

        // Drive forward ~3 inches
        telemetry.addLine("Driving forward ~3 inches...");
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

    private void setDrivePower(double power) {
        frontLeft.setPower(power);
        frontRight.setPower(power);
        backLeft.setPower(power);
        backRight.setPower(power);
    }
}
