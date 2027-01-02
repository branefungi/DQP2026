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
import org.firstinspires.ftc.teamcode.subsystems.PoseHistory;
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
    double transferTarget = 0.85;
    boolean flowerDown = false;
    boolean lbDown = false;
    boolean FWPressed = false;
    boolean firstIntake = true;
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
    private double shootXPos, shootYPos; // where the shot effectively comes from, including robot motion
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
    private static boolean qorl = true;
    private static final boolean useReg = true;
    private static final boolean moveShoot = true; // lead shots using robot velocity
    private ElapsedTime clickCD = new ElapsedTime();
    private ElapsedTime stillTimer = new ElapsedTime(); // time since the robot last moved
    private double offAxis = 0;
    private boolean leadTooBig = false;
    private boolean aimReady = false;
    private boolean speedReady = false;
    private double turretEstimate = TURRET_CENTER; // where the turret probably is, since the servo can't report it
    private ElapsedTime turretLoopTimer = new ElapsedTime();
    private final PoseHistory history = new PoseHistory();
    private double cameraDelayMs = 0;

    PIDFCoefficients fwPID = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
       // ticks/s

    protected String[] targetTagId() {
        return new String[]{TAG_RA, TAG_RS};
    }

    @Override
    public void runOpMode() {
        tagA = new ApriltagPos(-23, -38, 54, HIVE_A_INTO_DEG);
        tagS = new ApriltagPos(3.5, -35, 28, HIVE_S_INTO_DEG);
        tagA.setRangeCorrection(CAMERA_RANGE_CORRECTION);
        tagS.setRangeCorrection(CAMERA_RANGE_CORRECTION);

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
        flap.setPosition(0);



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
            if(gamepad2.y){
                resetOdometry();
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
            transferFull = transferFullTimer.milliseconds() > 150;

            turretPos = turret.getPosition();

            FWV1 = flyWheel1.getVelocity();
            FWV2 = flyWheel2.getVelocity();
            // set initial values
            if(!auto && !(gamepad1.x||gamepad1.right_trigger>0.2)){
                intakePower = 0;
                transferPower = 0;
            }

            // all the movement controls.
            if(!auto){
                drivetrain.setShooting(gamepad1.x||gamepad1.right_trigger>0.2);
                drivetrain.Teleop(heading);
            }


            //aiming
            // keep aiming from odometry when the camera drops out
            List<AprilTagDetection> detectedTags = null;
            if(visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING){
                detectedTags = aprilTag.getFreshDetections();
            }
            aiming(detectedTags);
            if(!tagA.isFound() && !tagS.isFound() || gamepad2.left_trigger > 0.2){
                turretTarget = TURRET_CENTER;
            }

            turretTarget = Range.clip(turretTarget, lowLimit, highLimit);
            turret.setPosition(turretTarget);
            updateAimReady();

            // intake controls
            if(!(gamepad1.x||gamepad1.right_trigger>0.2)) {
                setIntakePower();
            }
            //flower thing
            setFlowerThing();

            // outtake controls
            setIdlePower();
            if(!(gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.2)){ // disable if manual intake
                firing();
            } else if(!(gamepad1.x||gamepad1.right_trigger>0.2)){
                FWTarget1 = idleSpeed(); // keep following the distance while intaking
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

    public void resetOdometry(){
        // must be in bottom left corner facing forward (from driver pov)
        follower.setPose(new Pose(0,0,Math.toRadians(90)));
        tagA.setPose(76, 51, Double.NaN);
        tagS.setPose(50, 51, Double.NaN);
        tagA.setFound(true);
        tagS.setFound(true);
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
            if(firstIntake){
                transferFullTimer.reset();
            }
            firstIntake = false;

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
        }else{
            firstIntake = true;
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
        // readings taken while parked are the most accurate, so track how long the robot has been still
        if(Math.hypot(xVel, yVel) > 3 || Math.abs(headingVel) > 0.1){ // in/s, rad/s
            stillTimer.reset();
        }
        boolean still = stillTimer.milliseconds() > 300;

        if(detectedTags != null) {
            for (AprilTagDetection detection : detectedTags) {
                if (detection instanceof AprilTagClusterDetection) {
                    // the frame is slightly old, so use where the robot and turret were when it was taken
                    PoseHistory.Entry then = history.at(detection.frameAcquisitionNanoTime);
                    if(then == null) continue;
                    cameraDelayMs = (System.nanoTime() - detection.frameAcquisitionNanoTime) / 1e6;

                    camRange = detection.ftcPose.range - 4.31319 - CAMERA_FORWARD_OFFSET_IN;
                    double tilt = Math.toRadians(CAMERA_ANGLE);
                    bearing = Math.toDegrees(Math.atan2(detection.ftcPose.x, detection.ftcPose.y * Math.cos(tilt) + detection.ftcPose.z * Math.sin(tilt)));
                    elevation = -detection.ftcPose.elevation + CAMERA_ANGLE;

                    bearing += startingAngle + Math.toDegrees(then.heading) + (then.turret - TURRET_CENTER) * (1 / TURRET_TICKS_PER_DEGREE);   // in degrees
                    bearing = Math.toRadians(bearing);
                    elevation = Math.toRadians(elevation);
                    // update if close tag found
                    if (((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[0])) {
                        updateTag(tagA, then, still);
                        if (tagA.status() == ApriltagPos.Status.ACTIVE) {
                            tagS.setZ(28);
                            tagS.setStatus(ApriltagPos.Status.INACTIVE);
                        }
                        if (tagA.status() == ApriltagPos.Status.INACTIVE) {
                            tagS.setZ(54);
                            tagS.setStatus(ApriltagPos.Status.ACTIVE);
                        }
                        //telemetry.addData("Bearing to goal", detection.ftcPose.bearing);

                        continue;
                    }

                    // update if far tag found
                    if (((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[1])) {
                        updateTag(tagS, then, still);
                        if (tagS.status() == ApriltagPos.Status.ACTIVE) {
                            tagA.setZ(28);
                            tagA.setStatus(ApriltagPos.Status.INACTIVE);
                        }
                        if (tagS.status() == ApriltagPos.Status.INACTIVE) {
                            tagA.setZ(54);
                            tagA.setStatus(ApriltagPos.Status.ACTIVE);
                        }
                        //telemetry.addData("Bearing to goal", detection.ftcPose.bearing);
                        continue;
                    }
                }
            }
        }
        if(gamepad2.dpad_right){
            tagS.setZ(28);
            tagS.setStatus(ApriltagPos.Status.INACTIVE);
            tagA.setZ(54);
            tagA.setStatus(ApriltagPos.Status.ACTIVE);
        }
        if(gamepad2.dpad_left){
            tagS.setZ(54);
            tagS.setStatus(ApriltagPos.Status.ACTIVE);
            tagA.setZ(28);
            tagA.setStatus(ApriltagPos.Status.INACTIVE);
        }
        boolean useS = tagS.status() == ApriltagPos.Status.ACTIVE;
        ApriltagPos goal = useS ? tagS : tagA;
        double intoDeg = useS ? HIVE_S_INTO_DEG : HIVE_A_INTO_DEG;


        shootXPos = xPos;
        shootYPos = yPos;
        if(moveShoot){
            for(int i = 0; i < 4; i++){
                double leadTime = airTime(goal.findRange(shootXPos, shootYPos)) + SHOT_DELAY;
                shootXPos = xPos + xVel * leadTime;
                shootYPos = yPos + yVel * leadTime;
            }
        }

        turretTarget = goal.findAngle(shootXPos, shootYPos);
        range = goal.findRange(shootXPos, shootYPos);
        offAxis = Math.abs(Math.IEEEremainder(turretTarget - intoDeg, 360));

        // up close, or with a big lead, small speed errors turn into big misses
        double leadAngle = Math.abs(Math.IEEEremainder(turretTarget - goal.findAngle(xPos, yPos), 360));
        leadTooBig = Math.hypot(xVel, yVel) > 3 && (leadAngle > MAX_LEAD_DEG || range < MIN_MOVING_RANGE);

        turretTarget = turretTarget - startingAngle - Math.toDegrees(heading) - Math.toDegrees(headingVel) * TURRET_DELAY;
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

    public void updateTag(ApriltagPos tag, PoseHistory.Entry then, boolean still){
        boolean usable = still || then.steady;
        if(!tag.isFound() || gamepad2.x){
            // first sighting: take it in full, but wait for the next frame if this one is unreliable
            if(usable) tag.update(1, then.x, then.y, bearing, elevation, camRange);
            return;
        }
        // keep correcting x/y while moving until there is a good parked fix, then only correct it when parked
        double alphaXY = still || (usable && !tag.isConfirmed()) ? 0.2 : 0;
        tag.update(alphaXY, 0.2, then.x, then.y, bearing, elevation, camRange);
        if(still) tag.countStillReading();
    }

    public void updateAimReady(){
        double dt = turretLoopTimer.seconds();
        turretLoopTimer.reset();
        turretEstimate += (turretTarget - turretEstimate) * Math.min(1, dt / TURRET_SETTLE_TIME);
        double turretError = Math.abs(turretTarget - turretEstimate) / TURRET_TICKS_PER_DEGREE;

        // with no goal found the turret is centered and the driver aims, so don't block the shot
        boolean goalFound = tagA.isFound() || tagS.isFound();
        boolean slowEnough = Math.hypot(xVel, yVel) <= MAX_SHOOT_SPEED;
        aimReady = !goalFound || (!isDeadzone && !leadTooBig && slowEnough && turretError <= AIM_TOLERANCE_DEG);

        boolean steady = turretError <= AIM_TOLERANCE_DEG && Math.abs(headingVel) <= MAX_CAMERA_TURN;
        history.add(new PoseHistory.Entry(System.nanoTime(), xPos, yPos, heading, turretEstimate, steady));
    }

    /** true if any transfer sensor sees a ball */
    public boolean hasBall(){
        for(AnalogInput sensor : transferSensors){
            if(sensor.getVoltage() / 3.30 * 1000.0 <= 90.0) return true;
        }
        return false;
    }

    /** wheel speed when not shooting: full shooting speed if holding balls, slower if empty, 0 if idle is off */
    public double idleSpeed(){
        if(!idle) return 0;
        double shotSpeed = useReg ? toShot(range, offAxis)[0] : FWVal1;
        return hasBall() ? shotSpeed : shotSpeed * IDLE_SCALE;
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
                        FWVal1 += 5;
                        clickCD.reset();
                    } else if (gamepad1.dpad_down) {
                        FWVal1 -= 5;
                        clickCD.reset();
                    }
                    if (gamepad1.dpad_left) {
                        flapPos -= 0.01;
                        clickCD.reset();
                    } else if (gamepad1.dpad_right) {
                        flapPos += 0.01;
                        clickCD.reset();
                    }
                }
            }
        }
        FWTarget1 = FWVal1;

  //    regression
        if(useReg) {

            double[] shot = toShot(range, offAxis);
            FWTarget1 = shot[0];
            flapPos = shot[1];
            transferTarget = shot[2];
            /*
            if (gamepad1.dpad_up) {
                qorl = true;
            } else if (gamepad1.dpad_down) {
                qorl = false;
            }
            if(qorl){
                FWTarget1 = toFWVQ(range)[0];
                flapPos = toFWVQ(range)[1];
            }else{
                FWTarget1 = toFWV(range)[0];
                flapPos = toFWV(range)[1];
            }*/

//            if (gamepad2.left_bumper && gamepad2.right_bumper) {
//                FWTarget1 = 700;
//            }

            feedPower = 1;
        }

        if (gamepad1.x || gamepad1.right_trigger>0.2) {

            if(isDeadzone || leadTooBig){
                rumble();
            }

            // checked every loop, so feeding pauses between balls until the wheel and aim are ready again
            //speedReady = Math.abs(FWV1 - FWTarget1) <= FW_TOLERANCE && Math.abs(FWV2 - FWTarget1) <= FW_TOLERANCE;
            if(speedReady || Math.abs(FWV1 - FWTarget1) <= FW_TOLERANCE && Math.abs(FWV2 - FWTarget1) <= FW_TOLERANCE) {
                speedReady = true;
                intakePower = feedPower;
                transferPower = transferTarget;
                stopperPos = STOPPER_OPEN;
            }
        } else {
            stopperPos = STOPPER_CLOSED; // closed 0.61
            speedReady = false;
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
        telemetry.addLine();
        telemetry.addData("range", range);
        telemetry.addData("offAxis", offAxis);
        telemetry.addData("    flap pos:    ", flapPos);
        if(useReg){
            telemetry.addData("    Reg FWVal 1: ", FWTarget1);
        }else{
            telemetry.addData("    FWVal 1:     ", FWVal1);
        }
        telemetry.addLine();

        telemetry.addData("speed ready", speedReady);
        telemetry.addData("aim ready", aimReady);
        telemetry.addData("lead too big", leadTooBig);
        telemetry.addData("camera delay ms", cameraDelayMs);
        telemetry.addData("parked fix A / S", tagA.isConfirmed() + " / " + tagS.isConfirmed());
        telemetry.addData("idle", idle);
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




        telemetry.addData("is Deadzone", isDeadzone);
        telemetry.addData("transferFull", transferFull);

        telemetry.addData("Camera State", visionPortal.getCameraState());
        telemetry.addData("Camera Settings Applied", cameraSettingsApplied);
        telemetry.addData("qorl: ", qorl);
        telemetry.update();



    }
}
