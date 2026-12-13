package org.firstinspires.ftc.teamcode.robots.season.biobuzz;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


import org.firstinspires.ftc.teamcode.util.LinearInterpolator;

import java.util.TreeMap;

@Configurable
public class B9808Constants {

    // INTAKE
    public static final String INTAKE_MOTOR_DEVICE_NAME = "intake";
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final double INTAKE_CURRENT_THRESHOLD_AMPS = 5.0;

    public static final double INTAKE_POWER = 1.0;
    public static final double INTAKE_REVERSE_POWER = -0.7;

    // FEED
    public static final String FEED_MOTOR_DEVICE_NAME = "feed";
    public static final DcMotorSimple.Direction FEED_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final double FEED_CURRENT_THRESHOLD_AMPS = 5.0;

    public static final double FEED_POWER = 1.0;
    public static final double FEED_REVERSE_POWER = -0.7;

    public static final long FEED_COOLDOWN_MS = 200;
    public static final long FEED_RUN_TIME_MS = 125;

    // FLYWHEEL

    public static boolean USE_FLYWHEEL_PID = false ;
    public static final String FLYWHEEL_MOTOR_DEVICE_NAME = "flywheel-motor";
    public static final DcMotorSimple.Direction FLYWHEEL_MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static PIDFCoefficients FLYWHEEL_PIDF_COEFFICIENTS = new PIDFCoefficients(1500, 0, 0, 16);
    public static final double FLYWHEEL_GEAR_RATIO = 1;
    public static final double FLYWHEEL_MAX_POWER = 1;

    public static boolean USE_FLYWHEEL_VELOCITY_CONTROL = true;

    // ARM
    public static final String ARM_DEVICE_NAME = "arm";
    public static double ARM_SERVO_UP = 0;
    public static double ARM_SERVO_DOWN = 0.7;
    public static int ARM_SERVO_TIME_MS = 200;

    public static boolean USE_FEED_COOLDOWN = false;

    public static long SHOOTING_HEADING_THRESHOLD = 5;

    private static final TreeMap<Double, Double> TARGET_ANGLE_BY_Y_MAP = new TreeMap<>();
    static {
        // INCH, HEADING
        TARGET_ANGLE_BY_Y_MAP.put(0.0, 0.0);
        TARGET_ANGLE_BY_Y_MAP.put(12.0, 17.0);
        TARGET_ANGLE_BY_Y_MAP.put(21.0, 30.0);
        TARGET_ANGLE_BY_Y_MAP.put(36.0, 45.0);
    }

    public static LinearInterpolator TARGET_ANGLE_BY_Y = new LinearInterpolator(TARGET_ANGLE_BY_Y_MAP);


    // MARGINS & DELAYS
    public static double FLYWHEEL_VELOCITY_MARGIN_RPM = 25;

    public static Pose HUMAN_RESET_POSE = new Pose(62,62,Math.toRadians(0));
}
