package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.ApriltagPos;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.STOPPER_CLOSED;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.STOPPER_OPEN;

import org.firstinspires.ftc.teamcode.subsystems.RobotConstants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.firstinspires.ftc.teamcode.subsystems.GoalPos;

import java.util.List;
import java.util.Collections;
import java.util.concurrent.TimeUnit;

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
