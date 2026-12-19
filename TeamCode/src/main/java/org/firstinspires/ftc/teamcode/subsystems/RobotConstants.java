package org.firstinspires.ftc.teamcode.subsystems;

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
    public static final double FLOWER_UP = 0.25;
    public static final double FLOWER_DOWN = 0.8;
    public static double HIVE_OFFSET = 1.0;                  // inches
    public static double HIVE_INTO_GOAL_ACTIVE_DEG = 0.0;    // TODO: field heading pointing into goal when ACTIVE gate is up
    public static double HIVE_INTO_GOAL_INACTIVE_DEG = 0.0;  // TODO: same for INACTIVE
    public static final double FLYWHEEL_P = 250;
    public static final double FLYWHEEL_I = 0;
    public static final double FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 13.9;
    public static final double FW_TOLERANCE = 30; // rpm
    public static final double TURRET_CENTER = 0.6666;
    public static final double TURRET_STARTING_ANGLE = 0.0; // starting degrees from straight forward, clockwise is negative
    public static final double TURRET_MIN_TICKS = 0.03;
    public static final double TURRET_MAX_TICKS = 0.83;
    public static final double TURRET_TICKS_PER_DEGREE = 0.5/180.0;
    public static final double CAMERA_HEIGHT = 16.25; //camera inches above the ground
    public static final double CAMERA_FORWARD_OFFSET_IN = 0; //offset in direction camera is facing, in front of center is positive
    public static final double CAMERA_ANGLE = 50; // degrees from facing straight forward (angled up is positive)
    public static final int CAMERA_EXPOSURE_MS = 15;
    public static final String TAG_RA = "RED AUDIENCE";
    public static final String TAG_RS = "RED SCORING";
    public static final String TAG_BA = "BLUE AUDIENCE";
    public static final String TAG_BS = "BLUE SCORING";
    public static double[] toFWV(double range){
        double flywheel;
        double flap;

        flywheel = 11.323 * range + 963.374;

        if(range > 35){
            flap = 0.5;
        }else{
            flap = -0.0040089 * range + 0.76505;
            //-0.0166667x+1.08333
        }


        return new double[]{flywheel, flap};

    }
}
