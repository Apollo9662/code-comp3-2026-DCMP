package comp3_code_folder.org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "In_test", group = "TeleOp")
public class in_test extends OpMode {

    private DcMotor intake;

    private static final double INTAKE_SPEED = 1.0;
    private static final double OUTTAKE_SPEED = -1.0;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setPower(0);

        telemetry.addData("Status", "Ready to start");
    }

    @Override
    public void loop() {
        double intakePower = 0.0;

        if (gamepad1.a) {
            intakePower = INTAKE_SPEED;
        } else if (gamepad1.b) {
            intakePower = OUTTAKE_SPEED;
        }

        intake.setPower(intakePower);

        telemetry.addData("Intake Power", intakePower);
    }
}