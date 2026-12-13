package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.robots.base.opmodes.OpModeBase;

@Configurable
public class B9808AutoConstants {
    private static final OpModeBase.AllianceColor REFERENCE_ALLIANCE = OpModeBase.AllianceColor.RED;
    public static Pose GARDEN_START_POSE = new Pose(63, -14, Math.toRadians(0));
    public static Pose GARDEN_PICKUP_POSE = new Pose( 65,-60, Math.toRadians(-90));
    public static Pose GARDEN_PARK_POSE = new Pose(-18, -57.25, Math.toRadians(0));
    public static Pose GARDEN_SHOOT_POSE = new Pose( 60.80, -27.01, Math.toRadians(-26.5));
    public static Pose GARDEN_FLOWER_POSE =  new Pose(26 , -56, Math.toRadians(-90));
    public static Pose GARDEN_FLOWER_CONTROL_POINT = new Pose(26 , -43, Math.toRadians(-90));
    public static Pose LOADING_INNER_START_POSE = new Pose(-63, -10.7, Math.toRadians(180));
    public static Pose LOADING_OUTER_START_POSE = new Pose(-63, -38, Math.toRadians(180));
    public static Pose LOADING_SHOOT_POSE = new Pose(-56 , -14, Math.toRadians(180));
    public static Pose LOADING_FLOWER_POSE = new Pose( -59, -26, Math.toRadians(180));
    public static Pose LOADING_FLOWER_CONTROL_POINT = new Pose( -52, -26, Math.toRadians(180));
    public static Pose LOADING_OUTER_SHOOT_POSE = new Pose( -55.5, -37.5, Math.toRadians(-157));
    public static Pose LOADING_PARK_POSE = new Pose(-50, -57.25, Math.toRadians(180));
    public static long FLOWER_DELAY = 1750;
    public static long GARDEN_PICKUP_DELAY = 2000;
    public static long FIRST_SHOT_DELAY = 1000;

    public static Pose getPose(Pose base, OpModeBase.AllianceColor alliance ) {
        if ( alliance == REFERENCE_ALLIANCE ) {
            return base;
        }
        return new Pose( base.getX() * -1, base.getY() * -1, Math.toRadians(Math.toDegrees(base.getHeading())-180));
    }
}
