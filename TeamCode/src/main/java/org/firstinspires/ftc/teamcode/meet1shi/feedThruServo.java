package org.firstinspires.ftc.teamcode.meet1shi;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "Feed Thru CRServo", group = "Testing")
public class feedThruServo extends LinearOpMode {

    private static final double ACTIVE_POWER = -1.0;
    private static final double STOP_POWER = 0.0;

    @Override
    public void runOpMode() {
        CRServo feedServo = hardwareMap.get(CRServo.class, "feed_servo");

        boolean feedingActive = false;

        telemetry.addLine("Feed Thru Servo Initialized (CR Servo)");
        telemetry.addLine("Gamepad 2 Right Bumper: Toggle Feed Thru CRServo Power");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Toggle state when right bumper is pressed
            if (gamepad2.rightBumperWasPressed()) {
                feedingActive = !feedingActive;
            }

            // Set CRServo power based on toggle state (0.0 stops a CR servo)
            if (feedingActive) {
                feedServo.setPower(ACTIVE_POWER);
            } else {
                feedServo.setPower(STOP_POWER);
            }

            telemetry.addData("Feed CRServo State", feedingActive ? "ACTIVE (1.0)" : "STOPPED (0.0)");
            telemetry.addData("CRServo Power", "%.2f", feedServo.getPower());
            telemetry.update();
        }

        // Stop servo when OpMode ends
        feedServo.setPower(STOP_POWER);
    }
}
