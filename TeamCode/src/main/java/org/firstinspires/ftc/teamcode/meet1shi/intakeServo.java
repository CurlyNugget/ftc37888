package org.firstinspires.ftc.teamcode.meet1shi;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Intake Servo", group = "Testing")
public class intakeServo extends LinearOpMode {

    private static final double FORWARD_POSITION = 1.0;
    private static final double REVERSE_POSITION = 0.0;
    private static final double STOP_POSITION = 0.5;

    @Override
    public void runOpMode() {
        Servo intakeServo = hardwareMap.get(Servo.class, "left_servo_flower");

        double currentPosition = STOP_POSITION;
        String intakeState = "STOPPED";

        telemetry.addLine("Intake Servo Initialized (Regular Servo)");
        telemetry.addLine("Gamepad 1 X (Cross): Move to Forward Position (1.0)");
        telemetry.addLine("Gamepad 1 Circle: Move to Reverse Position (0.0)");
        telemetry.addLine("Gamepad 1 Square: Move to Neutral/Stop Position (0.5)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed()) {
                currentPosition = FORWARD_POSITION;
                intakeState = "FORWARD (1.0)";
            } else if (gamepad1.circleWasPressed()) {
                currentPosition = REVERSE_POSITION;
                intakeState = "REVERSE (0.0)";
            } else if (gamepad1.squareWasPressed()) {
                currentPosition = STOP_POSITION;
                intakeState = "STOPPED (0.5)";
            }

            intakeServo.setPosition(currentPosition);

            telemetry.addData("Intake State", intakeState);
            telemetry.addData("Servo Position", "%.2f", intakeServo.getPosition());
            telemetry.update();
        }

        intakeServo.setPosition(STOP_POSITION);
    }
}
