package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

//import org.firstinspires.ftc.teamcode.subsystems.GoalPos;


@TeleOp(name = "Pinpoint Test", group = "TeleOp")
public class PinpointTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Drivetrain drivetrain = new Drivetrain(hardwareMap, gamepad1, telemetry, false, false);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(3.0, -5.25, DistanceUnit.INCH); //these are tuned for 3110-0002-0001 Product Insight #1
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();

        waitForStart();

        while (opModeIsActive()) {

            drivetrain.Teleop(0);
            double xInches = pinpoint.getEncoderX() / 505.31;
            double yInches = pinpoint.getEncoderY() / 505.31;
            pinpoint.update();
            telemetry.addData("X Pod Inches", pinpoint.getEncoderX());
            telemetry.addData("Y Pod Inches", pinpoint.getEncoderY());
            telemetry.addData("heading", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.update();


        }
    }

}
