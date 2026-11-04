package org.firstinspires.ftc.teamcode.robots.season.biobuzz;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;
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
    public static final String FLYWHEEL_MOTOR_DEVICE_NAME = "flywheel-motor";
    public static final DcMotorSimple.Direction FLYWHEEL_MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static PIDFCoefficients FLYWHEEL_PIDF_COEFFICIENTS = new PIDFCoefficients(0.01, 0, 0, 0.00027);
    public static final double FLYWHEEL_GEAR_RATIO = 1;
    public static final double FLYWHEEL_MAX_POWER = 1;

    public static boolean USE_FLYWHEEL_VELOCITY_CONTROL = false;

    public static boolean USE_FEED_COOLDOWN = false;

    private static final TreeMap<Double, Double> TARGET_ANGLE_BY_Y_MAP = new TreeMap<>();
    static {
        // INCH, HEADING
        TARGET_ANGLE_BY_Y_MAP.put(36.0, -135.0);
        TARGET_ANGLE_BY_Y_MAP.put(56.0, -180.0);
        TARGET_ANGLE_BY_Y_MAP.put(76.0, -225.0);
    }
    public static LinearInterpolator TARGET_ANGLE_BY_Y = new LinearInterpolator(TARGET_ANGLE_BY_Y_MAP);


    // MARGINS & DELAYS
    public static double FLYWHEEL_VELOCITY_MARGIN_RPM = 200;
}
