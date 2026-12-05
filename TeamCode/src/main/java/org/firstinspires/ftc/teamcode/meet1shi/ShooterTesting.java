package org.firstinspires.ftc.teamcode.meet1shi;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Shooter Testing", group = "Testing")
public class ShooterTesting extends LinearOpMode {

    // Target speed & tuning constants
    private static final double DEFAULT_TARGET_RPM = 2850.0;
    private static final double RPM_STEP = 50.0;
    private static final double READY_TOLERANCE_RPM = 40.0;

    // 28 ticks/rev = bare 6000 RPM / REV HD Hex motor encoder (matches Regionals HeronTeleOp).
    // If using a geared motor directly on the flywheel, update to its encoder CPR (e.g., 103.8 for 3.7:1).
    private static final double TICKS_PER_REV = 28.0;

    // Velocity PIDF coefficients (Control Hub hardware PIDF loop in RUN_USING_ENCODER)
    // High kP snaps RPM back quickly after a ball shoots; kD damps overshoot; kF holds steady 1400 RPM; kI = 0 avoids spin-up windup.
    private static final double SHOOTER_KP = 280.0;
    private static final double SHOOTER_KI = 0.0;
    private static final double SHOOTER_KD = 2.0;
    private static final double SHOOTER_KF = 21.0;

    @Override
    public void runOpMode() {
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        // Flip FORWARD <-> REVERSE if the flywheel spins the wrong direction
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // FLOAT lets the flywheel coast down smoothly instead of braking hard
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);

        boolean shooterOn = false;
        double targetRpm = DEFAULT_TARGET_RPM;

        telemetry.addLine("Shooter Testing Initialized");
        telemetry.addLine("Cross (X): Toggle Shooter ON/OFF (1400 RPM)");
        telemetry.addLine("D-Pad Up/Down: +/- 50 RPM | Circle: Reset 1400 RPM");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad2.leftBumperWasPressed()) {
                shooterOn = !shooterOn;
            }

            if (gamepad2.dpadUpWasPressed()) {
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

            double actualTicksPerSec = shooterMotor.getVelocity();
            double actualRpm = ticksPerSecToRpm(actualTicksPerSec);
            double errorRpm = targetRpm - actualRpm;

            final String status;
            if (!shooterOn) {
                status = "OFF";
            } else if (Math.abs(errorRpm) <= READY_TOLERANCE_RPM) {
                status = "AT SPEED (READY)";
            } else {
                status = "RAMPING / RECOVERING";
            }

            telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
            telemetry.addData("Status", status);
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Actual RPM", "%.1f", actualRpm);
            telemetry.addData("RPM Error", "%+.1f", errorRpm);
            telemetry.addData("Velocity (ticks/s)", "%.1f / %.1f", actualTicksPerSec, shooterOn ? targetTicksPerSec : 0.0);
            telemetry.addData("Motor Power", "%.2f", shooterMotor.getPower());
            telemetry.addData("Current (A)", "%.2f", shooterMotor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("PIDF", "P=%.1f I=%.1f D=%.1f F=%.1f", SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
            telemetry.update();
        }

        shooterMotor.setPower(0.0);
    }

    private static double rpmToTicksPerSec(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / TICKS_PER_REV;
    }
}
