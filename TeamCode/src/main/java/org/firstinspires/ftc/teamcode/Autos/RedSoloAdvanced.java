package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.branch;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ApriltagPos;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.*;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;

@Autonomous(name = "RED Solo Advanced", group = "Autos")
public class RedSoloAdvanced extends LinearOpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();


    private Drivetrain drivetrain;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private Servo turret;
    private DcMotorEx flyWheel1;
    private DcMotorEx flyWheel2;
    private Servo stopper;
    private Servo flowerThing;
    private boolean isStalled;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    boolean fieldCentric = false;
    private ElapsedTime opModeTimer = new ElapsedTime();
    private boolean streamStarted = false;
    private double camStreamingTime;
    private boolean cameraSettingsApplied = false;
    protected ApriltagPos tagA;
    protected ApriltagPos tagS;
    double bearing = 0;
    double elevation = 0;
    double range = 30;
    double idlePower1 = 0;
    double idlePower2 = 0;
    private ElapsedTime shootingTimer = new ElapsedTime();

    Pose pose;
    double xPos;
    double yPos;
    double heading;
    double rangeRA;
    double rangeRS;
    double turretPos;
    double FWV1;
    double FWV2;

    double turretTarget = 0.54;
    double flowerThingPos = 0.45;
    double intakePower = 0;
    double transferPower = 0;
    double FWTarget1 = 0;
    double FWTarget2 = 0;
    double stopperPos = 0.61;
    PIDFCoefficients fwPID = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);

    protected String[] targetTagId() {
        return new String[]{TAG_RA, TAG_RS};
    }


    protected Pose start = p.of(30.8, 7, 180);
    protected Pose garden = p.of(8, 7, 180);
    protected Pose gardenTurn = p.of(15.34, 20.49, 90);

    protected Pose gardenTurnC = p.of(15.91, 12.36, 90);
    protected Pose farFlower = p.of(47,120,90);
    protected Pose farFlowerC = p.of(28, 100.5,90);
    protected Pose farFlowerIntake = p.of(47, 125, 90);
    protected Pose farFlowerTurn = p.of(35.4, 110.2,-110);
    protected Pose nearFlower = p.of(20, 46, 180);
    protected Pose nearFlowerC = p.of(26.7, 46.5, -90);
    protected Pose nearFlowerIntake = p.of(13,46,180);
    protected Pose nearShoot = p.of(25, 13.9, 90);
    protected Pose nearShootC = p.of(23.8, 39.74, 90);
    protected Pose park = p.of(11.1, 97.1, 90);
    protected Pose parkC1 = p.of(24.65, 22.83, 90);
    protected Pose parkC2 = p.of(10.87, 90, 90);


    protected Path moveGarden(){
        Pose currentPose = follower.pose();
        return line(currentPose, garden).linear(currentPose, garden);
    }
    protected Path gardenTurn(){
        Pose currentPose = follower.pose();
        return curve(currentPose, gardenTurnC, gardenTurn).linear(currentPose, gardenTurn);
    }
    protected Path moveFarFlower(){
        Pose currentPose = follower.pose();
        return curve(gardenTurn, farFlowerC, farFlower).constant(90);
    }
    protected Path moveFarFlowerIntake(){
        Pose currentPose = follower.pose();
        return line(farFlower, farFlowerIntake).constant(90);
    }
    protected Path exitFarFlowerIntake(){
        Pose currentPose = follower.pose();
        return line(farFlowerIntake, farFlower).constant(90);
    }
    protected Path farFlowerTurn(){
        Pose currentPose = follower.pose();
        return line(farFlower, farFlowerTurn).linear(farFlower, farFlowerTurn);
    }
    protected Path moveNearFlower(){
        Pose currentPose = follower.pose();
        return curve(farFlower, nearFlowerC, nearFlower).tangent();
    }
    protected Path moveNearFlowerIntake(){
        Pose currentPose = follower.pose();
        return line(currentPose, nearFlowerIntake).constant(180);
    }
    protected Path exitNearFlowerIntake(){
        Pose currentPose = follower.pose();
        return line(currentPose, nearFlower).constant(180);
    }
    protected Path moveNearShoot(){
        Pose currentPose = follower.pose();
        return curve(currentPose, nearShootC, nearShoot).reverseTangent();
    }
    protected Path movePark(){
        Pose currentPose = follower.pose();
        return curve(currentPose, parkC1, parkC2, park).tangent();
    }


    protected void createAutoCommands() {
        schedule(
                parallel(
                        sequential(SetupCamera(), Aim()),
                        sequential( // START MAIN SEQUENCE
                                waitUntil(() -> tagA.status() == ApriltagPos.Status.ACTIVE || tagS.status() == ApriltagPos.Status.ACTIVE),
                                Fire(2000),
                                IntakeOn(),
                                follow(follower, moveGarden()),
                                waitMs(1000),
                                IntakeOff(),
                                waitMs(2000), //debug
                                follow(follower, gardenTurn()),
                                waitMs(2000), //debug
                                follow(follower, moveFarFlower()),
                                Fire(2000),
                                FlowerOn(),
                                IntakeOn(),
                                follow(follower, moveFarFlowerIntake()),
                                Fire(2000),
                                IntakeOff(),
                                follow(follower, exitFarFlowerIntake()),
                                FlowerOff(),
                                waitMs(2000), //debug
                                follow(follower, farFlowerTurn()),
                                waitMs(2000), //debug
                                follow(follower, moveNearFlower()),
                                FlowerOn(),
                                IntakeOn(),
                                waitMs(2000), //debug
                                follow(follower, moveNearFlowerIntake()),
                                waitMs(1000),
                                IntakeOff(),
                                follow(follower, exitNearFlowerIntake()),
                                FlowerOff(),
                                waitMs(2000), //debug
                                follow(follower, moveNearShoot()),
                                Fire(3000),
                                follow(follower, movePark())
                        )
                )
        );
    }



    public void runOpMode() throws InterruptedException {
        tagA = new ApriltagPos(30, 0, 54);
        tagS = new ApriltagPos(56, 0, 28);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        
        follower.update();

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        transfer = hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR);
        transfer.setDirection(DcMotorEx.Direction.REVERSE);

        flyWheel1 = hardwareMap.get(DcMotorEx.class, FLYWHEEL1);
        flyWheel1.setDirection(DcMotorEx.Direction.FORWARD);
        flyWheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,fwPID);

        flyWheel2 = hardwareMap.get(DcMotorEx.class, FLYWHEEL2);
        flyWheel2.setDirection(DcMotorEx.Direction.FORWARD);
        flyWheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,fwPID);

        turret = hardwareMap.get(Servo.class, TURRET_MOTOR);
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(turretTarget);

        stopper = hardwareMap.get(Servo.class, STOPPER_SERVO);
        stopper.setDirection(Servo.Direction.FORWARD);

        flowerThing = hardwareMap.get(Servo.class, FLOWER_THING);
        flowerThing.setDirection(Servo.Direction.REVERSE);
        flowerThing.setPosition(0.45);
        initWebcam();
        waitForStart();

        createAutoCommands();
        while (opModeIsActive()) {
            follower.update();
            pose = follower.pose();
            xPos = pose.x();
            yPos = pose.y();
            heading = pose.heading();
            rangeRA = tagA.findRange(xPos, yPos);
            rangeRS = tagS.findRange(xPos, yPos);
            turretPos = turret.getPosition();
            FWV1 = flyWheel1.getVelocity();
            FWV2 = flyWheel2.getVelocity();


            turret.setPosition(turretTarget);
            flowerThing.setPosition(flowerThingPos);
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
            flyWheel1.setVelocity(FWTarget1);
            flyWheel2.setVelocity(FWTarget2);
            stopper.setPosition(stopperPos);

            botTelemetry();


            follower.update();
            Scheduler.execute();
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
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));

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

    private Command SetupCamera() {
        return Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    if (!streamStarted && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                        camStreamingTime = opModeTimer.milliseconds();
                        streamStarted = true;
                    }
                    if (opModeTimer.milliseconds() > camStreamingTime + 500 && streamStarted) {
                        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
                        telemetry.addData("Camera state: ", visionPortal.getCameraState());
                        // Configure exposure
                        if (exposureControl != null && exposureControl.isModeSupported(ExposureControl.Mode.Manual)) {
                            exposureControl.setMode(ExposureControl.Mode.Manual);
                            exposureControl.setExposure(CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS);
                            cameraSettingsApplied = true;
                        }
                    }
                })
                .setDone(() -> streamStarted && cameraSettingsApplied);
    }
    private Command Aim(){
        return Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    List<AprilTagDetection> detectedTags = aprilTag.getDetections();
                    for (AprilTagDetection detection : detectedTags) {
                        if (detection instanceof AprilTagClusterDetection) {
                            double camRange =  detection.ftcPose.range - 4.31319 - CAMERA_FORWARD_OFFSET_IN;
                            double bearing = -detection.ftcPose.bearing; //temp change
                            double elevation =  -detection.ftcPose.elevation + CAMERA_ANGLE;

                            bearing += TURRET_STARTING_ANGLE + Math.toDegrees(heading) + (turretPos - TURRET_CENTER) * (1/TURRET_TICKS_PER_DEGREE);   // in degrees
                            bearing = Math.toRadians(bearing);
                            elevation = Math.toRadians(elevation);

                            if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[0])){
                                if(tagA.isFound() && !gamepad2.a){
                                    tagA.update(0.1, xPos, yPos, bearing, elevation, camRange);
                                }else{
                                    tagA.update(1, xPos, yPos, bearing, elevation, camRange);
                                }
                                if(tagA.status() == ApriltagPos.Status.ACTIVE){
                                    tagS.setZ(29);
                                    tagS.setStatus(ApriltagPos.Status.INACTIVE);
                                }
                                if(tagA.status() == ApriltagPos.Status.INACTIVE){
                                    tagS.setZ(48);
                                    tagS.setStatus(ApriltagPos.Status.ACTIVE);
                                }
                                telemetry.addData("Bearing to goal", detection.ftcPose.bearing);

                                continue;
                            }
                            if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[1])){
                                if(tagS.isFound() && !gamepad2.a){
                                    tagS.update(0.1, xPos, yPos, bearing, elevation, camRange);
                                }else{
                                    tagS.update(1, xPos, yPos, bearing, elevation, camRange);
                                }
                                if(tagS.status() == ApriltagPos.Status.ACTIVE){
                                    tagA.setZ(29);
                                    tagA.setStatus(ApriltagPos.Status.INACTIVE);
                                }
                                if(tagS.status() == ApriltagPos.Status.INACTIVE){
                                    tagA.setZ(48);
                                    tagA.setStatus(ApriltagPos.Status.ACTIVE);
                                }
                                continue;
                            }
                        }
                    }

                    if(tagS.status() == ApriltagPos.Status.ACTIVE){
                        turretTarget = tagS.findAngle(xPos, yPos);
                        range = tagS.findRange(xPos, yPos);
                    }else {
                        turretTarget = tagA.findAngle(xPos, yPos);
                        range = tagA.findRange(xPos, yPos);
                    }

                    turretTarget = turretTarget - TURRET_STARTING_ANGLE - Math.toDegrees(heading);

                    turretTarget = TURRET_TICKS_PER_DEGREE * (turretTarget) + TURRET_CENTER; // convert to encoder ticks + test
                    if (turretTarget > TURRET_MAX_TICKS + (TURRET_TICKS_PER_DEGREE) * 30.0) { //wrap angle
                        turretTarget -= 360 * TURRET_TICKS_PER_DEGREE;
                    } else if (turretTarget < TURRET_MIN_TICKS - (TURRET_TICKS_PER_DEGREE) * 30.0) {
                        turretTarget += 360 * TURRET_TICKS_PER_DEGREE;
                    }

                    // Hold the starting direction until a tag has been found.
                    if (!tagA.isFound() && !tagS.isFound()) {
                        turretTarget = 0.54;
                    }

                    // hardware limit
                    turretTarget = Range.clip(turretTarget, TURRET_MIN_TICKS, TURRET_MAX_TICKS); //(Math.toDegrees(Math.atan(3.5 / range)));


                })
                .setDone(() -> opModeTimer.seconds() > 29.5 || isStopRequested())
                .setEnd(endCondition -> {
                    turretTarget = TURRET_CENTER;
                });
    }

    private Command IntakeOn(){
        return Command.build()
                .setStart(()-> {
                    stopperPos = 0.42;
                    intakePower = 0.8;
                    if(transfer.getVelocity() < 20 && transfer.getCurrent(CurrentUnit.AMPS) > 6 || isStalled){
                        transferPower = 0;
                        isStalled = true;
                    }
                    else{
                        transferPower = 1;
                    }
                })
                .setDone(()-> true);
    }
    private Command IntakeOff(){
        return Command.build()
                .setStart(()-> {
                    intakePower = 0;
                    transferPower = 0;
                })
                .setDone(()-> true);
    }
    private Command FlowerOn(){
        return Command.build()
                .setStart(()-> {
                    flowerThingPos = FLOWER_DOWN;
                })
                .setDone(()-> true);
    }
    private Command FlowerOff(){
        return Command.build()
                .setStart(()-> {
                    flowerThingPos = FLOWER_UP;
                })
                .setDone(()-> true);
    }
    private Command IdleOn(){
        return Command.build()
                .setStart(()-> {
                    idlePower1 = 0.75 * FWTarget1;
                    idlePower2 = 0.75 * FWTarget2;
                })
                .setDone(()-> true);
    }

    private Command IdleOff(){
        return Command.build()
                .setStart(()-> {
                    idlePower1 = 0;
                    idlePower2 = 0;
                })
                .setDone(()-> true);
    }
    private Command Fire(double time){
        return Command.build()
                .setStart(()-> {
                    shootingTimer.reset();
                    stopperPos = 0.61;  // open
                    isStalled = false;
                    //setting target velocity
                    FWTarget1 = toFWV(range)[0];
                    FWTarget2 = toFWV(range)[1];
                })
                .setExecute(()->{
                    if(Math.abs(FWV1) >= Math.abs(FWTarget1) && Math.abs(FWV2) >= Math.abs(FWTarget2)){
                        intakePower = 0.75;
                        transferPower = 1;
                    }
                })
                .setDone(()-> shootingTimer.milliseconds() > time)
                .setEnd(endCondition->{
                    intakePower = 0;
                    transferPower = 0;
                    FWTarget1 = idlePower1;
                    FWTarget2 = idlePower2;
                });
    }

    public void botTelemetry(){

        telemetry.addData("range", range);
        telemetry.addData("xPos", xPos);
        telemetry.addData("yPos", yPos);
        telemetry.addData("Range RA", rangeRA);
        telemetry.addData("Range RS", rangeRS);
        telemetry.addData("Audience", tagA);
        telemetry.addData("audience status", tagA.status());
        telemetry.addData("Scoring", tagS);
        telemetry.addData("scoring status", tagS.status());
        telemetry.addData("targetVel1", FWTarget1);
        telemetry.addData("targetVel2", FWTarget2);
        telemetry.addData("speed 1", FWV1);
        telemetry.addData("speed 2", FWV2);
        telemetry.addData("turretPos", turretPos);
        telemetry.addData("transfer vel", transfer.getVelocity());


        telemetry.addData("intake power", intakePower);
        telemetry.addData("turret target", turretTarget);
        telemetry.addData("Turret Ticks", turret.getPosition());

        telemetry.update();
    }

}
