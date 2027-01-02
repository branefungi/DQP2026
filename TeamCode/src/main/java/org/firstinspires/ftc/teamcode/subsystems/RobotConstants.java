package org.firstinspires.ftc.teamcode.subsystems;
import java.util.ArrayList;
import java.util.List;
/** Hardware names and tuning shared by every competition teleop and auto. */
public final class RobotConstants {
    private RobotConstants() { }

    public static final String INTAKE_MOTOR = "intake";
    public static final String TRANSFER_MOTOR = "transfer";
    public static final String TURRET_MOTOR = "turret";
    public static final String FLYWHEEL1 = "FW1";
    public static final String FLYWHEEL2 = "FW2";
    public static final String FLYWHEEL_TWO_MOTOR = "FW2";
    public static final String STOPPER_SERVO = "stopper";
    public static final double STOPPER_OPEN = 0.42;
    public static final double STOPPER_CLOSED = 0.7;
    public static final String FLAP_SERVO = "flap";
    public static final String WEBCAM = "Webcam 1";
    public static final String FLOWER_THING = "flower thing";
    public static final double FLOWER_UP = 0.35;
    public static final double FLOWER_DOWN = 0.8;
    public static double HIVE_OFFSET = 1.0;
    public static double HIVE_A_INTO_DEG = 180.0;
    public static double HIVE_S_INTO_DEG = 0.0;
    public static final double FLYWHEEL_P = 250;
    public static final double FLYWHEEL_I = 0;
    public static final double FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 13.9;
    public static final double FW_TOLERANCE = 11; // rpm
    public static final double TURRET_CENTER = 0.5;
    public static final double TURRET_STARTING_ANGLE = -90; // starting degrees from straight forward, clockwise is negative
    public static final double TURRET_MIN_TICKS = 0.1;
    public static final double TURRET_MAX_TICKS = 0.95;
    public static final double TURRET_TICKS_PER_DEGREE = 0.5/180.0;
    public static final double CAMERA_HEIGHT = 16.25; //camera inches above the ground
    public static double CAMERA_RANGE_CORRECTION = 10; // in, the camera reads the goal this much too close (tape measured)
    public static final double CAMERA_FORWARD_OFFSET_IN = 3; //offset in direction camera is facing, in front of center is positive
    public static final double CAMERA_ANGLE = 50; // degrees from facing straight forward (angled up is positive)
    public static final int CAMERA_EXPOSURE_MS = 15;
    public static final String TAG_RA = "RED AUDIENCE";
    public static final String TAG_RS = "RED SCORING";
    public static final String TAG_BA = "BLUE AUDIENCE";
    public static final String TAG_BS = "BLUE SCORING";


    public static double[] toFWV(double range){
        double flywheel;
        double flap;



        if(range < 31){
            flywheel = -2*range+1380;
            flap = Math.min(-0.02*range+1.1, 90);
        }else if(range < 39){
            flywheel = 11.323 * range + 963.374;
            flap = 0.5;
        }else{
            flywheel =0.129972*range*range-7.22172*range+1490.18234;
            flap = 0.5;
        }



        return new double[]{flywheel, flap};

    }

    public static double[] toFWVQ(double range){
        double flywheel;
        double flap;

        flywheel =0.129972*range*range-7.22172*range+1490.18234;

        flap = 0.5;



        return new double[]{flywheel, flap};

    }


    // ranges below are real floor distances (in) from the turret center to under the tag
    private static final double[][] SHOTS_CLOSE = {
            {20,1360,0.9},
            {25,1350,0.8},
            {30,1340,0.7},
            {35,1320,0.65},
            {40,1290,0.6},

    };
    private static final double[][] SHOTS_FAR = {
            {40,1375,0.5},
            {45,1390,0.5},
            {50,1425,0.5},
            {55,1432,0.5},
            {60,1535,0.45},  //start of the change
            {65,1510,0.45},
            {70,1550,0.45},
            {75,1580,0.45},
            {80,1672,0.45},
            {85,1670,0.45},
            {90,1765,0.45}
    };
    private static final double[][] SHOTS = {
            {20,1360,0.75, 1},//checked
            //{25,1350,0.8},
            {30,1365,0.58, 1}, //checked
            //{35,1320,0.65},
            {40,1385,0.5, 1}, //checked
            //{45,1390,0.5},
            {50,1443,0.39, 0.9},//checked
            //{55,1432,0.5},
            {60,1530,0.17, 0.9},//checked
            //{65,1510,0.45},
            {70,1560,0.09, 0.85},//checked
            //{75,1580,0.45},
            {80,1590,0.12, 0.85},//checked
            //{85,1670,0.45},
            {90,1680,0.13, 0.85}
    };

    private static final double[][] AIR_TIME = {
            {30, 0.58},
            {40, 0.55},
            {50, 0.65},
            {70, 0.85},
            {90, 1.05},
    };
    public static double SHOT_DELAY = 0.0;
    public static double TURRET_DELAY = 0.02835;
    public static double FLAP_OFFSET = 0.15;

    // limits while shooting (gamepad1 X held)
    public static double SHOOT_ACCEL = 70;          // in/s^2, lower = steadier shots but slower driving response was 50
    public static double DRIVE_MAX_SPEED = 80;      // in/s at full power
    public static double MAX_SHOOT_SPEED = 70;      // in/s, don't feed until the robot has slowed to this. was 36
    public static double MAX_CAMERA_TURN = 1.5;     // rad/s, ignore the camera for x/y when turning faster than this
    public static double IDLE_SCALE = 0.70;         // idle wheel speed with no balls, as a fraction of shooting speed
    public static double TURRET_SETTLE_TIME = 0.10; // s, estimate of how slowly the turret servo catches up
    public static double AIM_TOLERANCE_DEG = 4;     // don't feed if the turret is estimated to be further off than this
    public static double MAX_LEAD_DEG = 30;         // don't feed if moving needs a bigger lead than this
    public static double MIN_MOVING_RANGE = 22;     // in, don't feed while moving if the adjusted range is below this

    public static double airTime(double range) {
        return interp(AIR_TIME, range, 1);
    }

    private static double interp(double[][] t, double x, int col) {
        if (x <= t[0][0]) return t[0][col];
        for (int i = 1; i < t.length; i++) {
            if (x <= t[i][0]) {
                double f = (x - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return t[i - 1][col] + f * (t[i][col] - t[i - 1][col]);
            }
        }
        return t[t.length - 1][col];
    }

    public static double[] toShot(double range, double offAxis) {
        double speed;
        double flap;
        double transfer;
        speed = interp(SHOTS, range, 1);
        flap = interp(SHOTS, range, 2);
        transfer = interp(SHOTS, range, 3);
//        if(range < 40){
//            speed = interp(SHOTS_CLOSE, range, 1);
//            flap = interp(SHOTS_CLOSE, range, 2);
//        }else{
//            speed = interp(SHOTS_FAR, range, 1);
//            flap = interp(SHOTS_FAR, range, 2);
//        }

        return new double[]{speed, flap, transfer};
    }
}
