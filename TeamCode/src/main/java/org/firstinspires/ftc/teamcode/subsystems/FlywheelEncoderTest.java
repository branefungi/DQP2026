package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.*;

@TeleOp(name = "Flywheel Encoder Test", group = "Test")
public class FlywheelEncoderTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx fw1 = hardwareMap.get(DcMotorEx.class, FLYWHEEL1);
        DcMotorEx fw2 = hardwareMap.get(DcMotorEx.class, FLYWHEEL2);
        fw1.setDirection(DcMotorEx.Direction.FORWARD);
        fw2.setDirection(DcMotorEx.Direction.REVERSE);
        fw1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fw2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        waitForStart();

        while (opModeIsActive()) {
            fw1.setPower(gamepad1.a ? 0.3 : 0); // hold A: motor 1
            fw2.setPower(gamepad1.b ? 0.3 : 0); // hold B: motor 2
            telemetry.addData("FW1 velocity", fw1.getVelocity());
            telemetry.addData("FW2 velocity", fw2.getVelocity());
            telemetry.update();
        }
    }
}
