package org.firstinspires.ftc.teamcode.Teleops;

import android.util.Size;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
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

@TeleOp(name = "Red Teleop", group = "TeleOp")
public class RedTeleop extends LinearOpMode {
    private Drivetrain drivetrain;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private AnalogInput[] transferSensors;
    private Servo turret;
    private DcMotorEx flyWheel1;
    private DcMotorEx flyWheel2;
    private Servo stopper;
    private Servo flowerThing;
    private Servo flap;

    //protected GoalPos goal;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    boolean fieldCentric = false;
    private ElapsedTime opModeTimer = new ElapsedTime();
    private boolean streamStarted = false;
    private double camStreamingTime;
    private boolean cameraSettingsApplied = false;
    boolean transferFull = false;
    double feedPower = 1;
    double flapPos = 0.5;
    double flowerThingPos = FLOWER_UP;
    boolean useWebcam = true;
    boolean isStalled = false;
    boolean isDeadzone = false;
    double intakePower = 0;
    double transferPower = 0;
    double FWTarget1 = 0;
    double fwPower1 = 0;
    double fwPower2 = 0;
    double FWVal1 = 1450;
    double FWVal2 = 1000;
    boolean flowerDown = false;
    boolean lbDown = false;
    boolean FWPressed = false;
    double turretTarget = TURRET_CENTER;
    int head = 0;
    //front left = 0
    //front right = 1
    //back left = 2
    //back right = 3

    //forward = 0, 2
    //backwards = 1, 3
    double stopperPos = STOPPER_OPEN;
    double turretPos;
    double FWV1;
    double FWV2;
    boolean idle = false;
    double camRange = 0;
    double bearing = 0;
    double elevation = 0;
    double range = 30;
    double distance = 30;
    protected ApriltagPos tagA;
    protected ApriltagPos tagS;
    private Follower follower;
    private Pose pose;
    private Velocity velocity;
    private boolean auto = false;
    private boolean a2Press = false;
    private double rangeRA = 30;
    private double rangeRS = 30;
    private double height;
    private double xPos = 0, yPos = 0, heading = 0;
    private double xVel = 0, yVel = 0, headingVel = 0;
    private double leadK, shootXPos, shootYPos;
    private double headingOffset = 0;
    private final double startingAngle = TURRET_STARTING_ANGLE; // angle from straight forward (counterclockwise in degrees)
    private final double lowLimit = TURRET_MIN_TICKS;
    private final double highLimit = TURRET_MAX_TICKS;
    private ElapsedTime rumbleTimer = new ElapsedTime();
    private ElapsedTime transferFullTimer = new ElapsedTime();
    private double lastSignificantTarget = TURRET_CENTER;
    private static final double TURRET_SETTLE_MS = 200.0;
    private static final double TURRET_MOVE_THRESHOLD = 0.015;
    private static final boolean shotTuning = true; //true for pidf, false for shooting

    private static final boolean useReg = true;
    private ElapsedTime clickCD = new ElapsedTime();
    PIDFCoefficients fwPID = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
       // ticks/s

    protected String[] targetTagId() {
        return new String[]{TAG_RA, TAG_RS};
    }

    @Override
    public void runOpMode() {
        tagA = new ApriltagPos(-23, -38, 54);
        tagS = new ApriltagPos(3.5, -35, 28);

        // initializes movement motors
        drivetrain = new Drivetrain(hardwareMap, gamepad1, telemetry, false, fieldCentric);
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0,0,Math.toRadians(0)));

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        transfer = hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR);
        transfer.setDirection(DcMotorEx.Direction.REVERSE);

        transferSensors = new AnalogInput[]{
                hardwareMap.get(AnalogInput.class, "ds1"),
                hardwareMap.get(AnalogInput.class, "ds2"),
                hardwareMap.get(AnalogInput.class, "ds3"),
                hardwareMap.get(AnalogInput.class, "ds4"),
        };

        flyWheel1 = hardwareMap.get(DcMotorEx.class, FLYWHEEL1);
        flyWheel1.setDirection(DcMotorEx.Direction.FORWARD);
        flyWheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, fwPID);

        flyWheel2 = hardwareMap.get(DcMotorEx.class, FLYWHEEL2);
        flyWheel2.setDirection(DcMotorEx.Direction.REVERSE);
        flyWheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, fwPID);

        turret = hardwareMap.get(Servo.class, TURRET_MOTOR);
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(TURRET_CENTER);

        stopper = hardwareMap.get(Servo.class, STOPPER_SERVO);
        stopper.setDirection(Servo.Direction.FORWARD);

        flowerThing = hardwareMap.get(Servo.class, FLOWER_THING);
        flowerThing.setDirection(Servo.Direction.REVERSE);
        flowerThing.setPosition(FLOWER_UP);

        flap = hardwareMap.get(Servo.class, FLAP_SERVO);
        flap.setDirection(Servo.Direction.FORWARD);
        flap.setPosition(0.5);



        initWebcam();
        waitForStart();
        opModeTimer.reset();
        clickCD.reset();
        rumbleTimer.reset();
        transferFullTimer.reset();

        while (opModeIsActive()) {
            if (!streamStarted && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                camStreamingTime = opModeTimer.milliseconds();
                streamStarted = true;
            }
            if (streamStarted && !cameraSettingsApplied && opModeTimer.milliseconds() > camStreamingTime + 500) {
                cameraSettingsApplied = true;
                cameraControls();
            }

            follower.update();
            pose = follower.pose();
            velocity = follower.velocity();
            xPos = pose.x();
            yPos = pose.y();
            heading = pose.heading();
            xVel = velocity.vx;
            yVel = velocity.vy;
            headingVel = velocity.omega;
            if(!transferFull()){
                transferFullTimer.reset();
            }
            transferFull = transferFullTimer.milliseconds() > 100;

            leadK = 0.002 * range + 0.2; //0.0033
            shootXPos = xVel * leadK + xPos;
            shootYPos = yVel * leadK + yPos;
            Range.clip(leadK, 0, 0.4);

            turretPos = turret.getPosition();

            FWV1 = flyWheel1.getVelocity();
            FWV2 = flyWheel2.getVelocity();
            // set initial values
            if(!auto && !gamepad1.x){
                intakePower = 0;
                transferPower = 0;
            }

            // all the movement controls.
            if(!auto){
                drivetrain.Teleop(heading);
            }


            //aiming
            if(visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING){
                List<AprilTagDetection> detectedTags = aprilTag.getFreshDetections();
                aiming(detectedTags);
                if(!tagA.isFound() && !tagS.isFound() || gamepad2.left_trigger > 0.2){
                    turretTarget = TURRET_CENTER;
                }
            }

            turretTarget = Range.clip(turretTarget, lowLimit, highLimit);
            turret.setPosition(turretTarget);

            // intake controls
            if(!gamepad1.x) {
                setIntakePower();
            }
            //flower thing
            setFlowerThing();

            // outtake controls
            setIdlePower();
            if(!(gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.2)){ // disable if manual intake
                firing();
            }


            // apply final values
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
            flyWheel1.setVelocity(FWTarget1);
            flyWheel2.setVelocity(FWTarget1);
            stopper.setPosition(stopperPos);
            flap.setPosition(flapPos);
            flowerThing.setPosition(flowerThingPos);

            botTelemetry();




        }
    }






    private void initWebcam() {

        // Create AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(448.64, 539.04, 320.0, 240.0)
                .build();

        aprilTag.setDecimation(1);

        // Create VisionPortal
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Connect ThriftyCam
        builder.setCamera(hardwareMap.get(WebcamName.class, WEBCAM));

        // Camera resolution
        builder.setCameraResolution(new Size(640, 480));

        // Use MJPEG for reduced USB bandwidth
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        // Disable preview to reduce processing overhead
        builder.enableLiveView(false);

        // Add AprilTag processor
        builder.addProcessor(aprilTag);


        // Initialize camera
        visionPortal = builder.build();
    }




    public void cameraControls() {

        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);

        // Configure exposure
        if (exposureControl != null && exposureControl.isModeSupported(ExposureControl.Mode.Manual)) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
            exposureControl.setExposure(CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
    }


    public boolean transferFull(){
        for(AnalogInput sensor : transferSensors){
            double volts = sensor.getVoltage();

            double distanceMM = (volts / 3.30) * 1000.0;
            if(distanceMM > 90.0) return false;
        }
        return true;
    }






    public void setIntakePower(){
        if (gamepad1.left_trigger > 0.1) {
            stopperPos = STOPPER_CLOSED;
            if(transferFull){
                rumble();
                transferPower = 0;
                intakePower = -0.5;
            }else{
                transferPower = 1;
                intakePower = 1;
            }
        } else if(gamepad2.left_trigger > 0.2){
            stopperPos = STOPPER_OPEN;
            transferPower = 0;
            intakePower = -0.5;
        }
    }

    public void setFlowerThing(){
        if(gamepad1.left_bumper && !lbDown){
            flowerDown = !flowerDown;
            lbDown = true;
        }
        if(!gamepad1.left_bumper){
            lbDown = false;
        }


        if(flowerDown) {
            flowerThingPos = FLOWER_DOWN;
        }else{
            flowerThingPos = FLOWER_UP;
        }
    }


    public void aiming(List<AprilTagDetection> detectedTags){
        if(detectedTags != null) {
            for (AprilTagDetection detection : detectedTags) {
                if (detection instanceof AprilTagClusterDetection) {
                    camRange = detection.ftcPose.range - 4.31319 - CAMERA_FORWARD_OFFSET_IN;
                    bearing = -detection.ftcPose.bearing;
                    elevation = -detection.ftcPose.elevation + CAMERA_ANGLE;

                    bearing += startingAngle + Math.toDegrees(heading) + (turretPos - TURRET_CENTER) * (1 / TURRET_TICKS_PER_DEGREE);   // in degrees
                    bearing = Math.toRadians(bearing);
                    elevation = Math.toRadians(elevation);
                    // update if close tag found
                    if (((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[0])) {
                        if (tagA.isFound() && !gamepad2.x) {
                            tagA.update(0.2, xPos, yPos, bearing, elevation, camRange);
                        } else {
                            tagA.update(1, xPos, yPos, bearing, elevation, camRange);
                        }
                        if (tagA.status() == ApriltagPos.Status.ACTIVE) {
                            tagS.setZ(28);
                            tagS.setStatus(ApriltagPos.Status.INACTIVE);
                        }
                        if (tagA.status() == ApriltagPos.Status.INACTIVE) {
                            tagS.setZ(54);
                            tagS.setStatus(ApriltagPos.Status.ACTIVE);
                        }
                        telemetry.addData("Bearing to goal", detection.ftcPose.bearing);

                        continue;
                    }

                    // update if far tag found
                    if (((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[1])) {
                        if (tagS.isFound() && !gamepad2.x) {
                            tagS.update(0.2, xPos, yPos, bearing, elevation, camRange);
                        } else {
                            tagS.update(1, xPos, yPos, bearing, elevation, camRange);
                        }
                        if (tagS.status() == ApriltagPos.Status.ACTIVE) {
                            tagA.setZ(28);
                            tagA.setStatus(ApriltagPos.Status.INACTIVE);
                        }
                        if (tagS.status() == ApriltagPos.Status.INACTIVE) {
                            tagA.setZ(54);
                            tagA.setStatus(ApriltagPos.Status.ACTIVE);
                        }
                        telemetry.addData("Bearing to goal", detection.ftcPose.bearing);
                        continue;
                    }
                }
            }
        }
        if(gamepad2.x){
            tagS.setZ(28);
            tagS.setStatus(ApriltagPos.Status.INACTIVE);
            tagA.setZ(54);
            tagA.setStatus(ApriltagPos.Status.ACTIVE);
        }
        if(gamepad2.y){
            tagS.setZ(54);
            tagS.setStatus(ApriltagPos.Status.ACTIVE);
            tagA.setZ(28);
            tagA.setStatus(ApriltagPos.Status.INACTIVE);
        }
        if(tagS.status() == ApriltagPos.Status.ACTIVE){
            turretTarget = tagS.findAngle(xPos, yPos);
            range = tagS.findRange(xPos, yPos);
        }else {
            turretTarget = tagA.findAngle(xPos, yPos);
            range = tagA.findRange(xPos, yPos);
        }

        turretTarget = turretTarget - startingAngle - Math.toDegrees(heading) - 0.1 * headingVel;
        turretTarget = TURRET_TICKS_PER_DEGREE * (turretTarget) + TURRET_CENTER;

        if (turretTarget > highLimit + (TURRET_TICKS_PER_DEGREE) * 30.0) { //wrap angle
            turretTarget -= 360 * TURRET_TICKS_PER_DEGREE;
        } else if (turretTarget < lowLimit - (TURRET_TICKS_PER_DEGREE) * 30.0) {
            turretTarget += 360 * TURRET_TICKS_PER_DEGREE;

        }

        // hardware limit
        isDeadzone = turretTarget > highLimit || turretTarget < lowLimit;
        turretTarget = Range.clip(turretTarget, lowLimit, highLimit); //(Math.toDegrees(Math.atan(3.5 / range)));
    }

    public void setIdlePower(){
        if(gamepad2.dpad_up){
            idle = true;
        }else if(gamepad2.dpad_down){
            idle = false;
        }
    }

    public void firing(){
        if(clickCD.seconds() > 0.2){
            if(!useReg) {
                if (shotTuning) {
                    if (gamepad1.dpad_up) {
                        FWVal1 += 10;
                        clickCD.reset();
                    } else if (gamepad1.dpad_down) {
                        FWVal1 -= 10;
                        clickCD.reset();
                    }
                    if (gamepad1.dpad_left) {
                        flapPos -= 0.05;
                        clickCD.reset();
                    } else if (gamepad1.dpad_right) {
                        flapPos += 0.05;
                        clickCD.reset();
                    }
                }
            }
        }
        FWTarget1 = FWVal1;

  //    regression
        if(useReg) {

            FWTarget1 = toFWV(range)[0];
            flapPos = toFWV(range)[1];

//            if (gamepad2.left_bumper && gamepad2.right_bumper) {
//                FWTarget1 = 700;
//            }

            feedPower = 1;
        }

        if (gamepad1.x) {
            stopperPos = STOPPER_OPEN;  // open 0.42
            if(isDeadzone){
                rumble();
            }

            //setting target velocity
            if(Math.abs(FWV1 - FWTarget1) <= FW_TOLERANCE && Math.abs(FWV2 - FWTarget1) <= FW_TOLERANCE) {
                intakePower = feedPower;
                transferPower = feedPower;
            }
        } else {
            stopperPos = STOPPER_CLOSED; // closed 0.61
            if(idle) {
                FWTarget1 *= 0.70;
            } else{
                FWTarget1 = 0;
            }
        }
    }

    public void rumble(){
        if(rumbleTimer.milliseconds() > 500){
            rumbleTimer.reset();
            gamepad1.rumble(200);
        }
    }

    public void botTelemetry(){
        telemetry.addData("flap pos: ", flapPos);

        telemetry.addData("range", range);
        telemetry.addData("targetVel1", FWTarget1);
        telemetry.addData("speed 1", FWV1);
        telemetry.addData("speed 2", FWV2);
        telemetry.addData("turretPos", turretPos);

        telemetry.addData("xPos", xPos);
        telemetry.addData("yPos", yPos);
        telemetry.addData("xVel", xVel);
        telemetry.addData("yVel", yVel);
        telemetry.addData("omega", headingVel);

        telemetry.addData("Range RA", rangeRA);
        telemetry.addData("Range RS", rangeRS);
        telemetry.addData("Audience", tagA);
        telemetry.addData("audience status", tagA.status());
        telemetry.addData("Scoring", tagS);
        telemetry.addData("scoring status", tagS.status());

        telemetry.addData("FWVal 1", FWVal1);


        telemetry.addData("is Deadzone", isDeadzone);
        telemetry.addData("transferFull", transferFull);

        telemetry.addData("Camera State", visionPortal.getCameraState());
        telemetry.addData("Camera Settings Applied", cameraSettingsApplied);

        telemetry.update();



    }
}
