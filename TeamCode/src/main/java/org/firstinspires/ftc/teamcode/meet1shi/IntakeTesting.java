package org.firstinspires.ftc.teamcode.meet1shi;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Intake Testing", group = "Testing")
public class IntakeTesting extends LinearOpMode {

    private static final double INTAKE_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.1;

    @Override
    public void runOpMode() {
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        // Flip FORWARD <-> REVERSE if R1 pushes balls out instead of pulling them in
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Intake Testing Initialized");
        telemetry.addLine("Hold R1 (Right Bumper): Intake In");
        telemetry.addLine("Hold R2 (Right Trigger): Outtake / Reverse");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            final String intakeState;

            if (gamepad1.right_bumper) {
                intakeMotor.setPower(INTAKE_POWER);
                intakeState = "INTAKING (IN)";
            } else if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                intakeMotor.setPower(-INTAKE_POWER);
                intakeState = "OUTTAKING (OUT)";
            } else {
                intakeMotor.setPower(0.0);
                intakeState = "STOPPED";
            }

            telemetry.addData("Intake State", intakeState);
            telemetry.addData("Motor Power", "%.2f", intakeMotor.getPower());
            telemetry.addData("R1 (Right Bumper)", gamepad1.right_bumper);
            telemetry.addData("R2 (Right Trigger)", "%.2f", gamepad1.right_trigger);
            telemetry.update();
        }

        intakeMotor.setPower(0.0);
    }
}
