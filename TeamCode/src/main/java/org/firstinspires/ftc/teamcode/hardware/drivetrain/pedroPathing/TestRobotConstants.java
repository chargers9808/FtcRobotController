package org.firstinspires.ftc.teamcode.hardware.drivetrain.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class TestRobotConstants {
    private static final double massKg = 14.6;
    private static final PIDFCoefficients translationalPIDFCoefficients = new PIDFCoefficients(0.1, 0, 0.01, 0.02);
    private static final PIDFCoefficients headingPIDFCoefficients = new PIDFCoefficients(4, 0, 0.1, 0.02);

    private static final PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 0.9);

    private static final MecanumConstants mecanumConstraints = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("front-right")
            .rightRearMotorName("rear-right")
            .leftRearMotorName("rear-left")
            .leftFrontMotorName("front-left")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE) // p. 2 control
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE) // p. 3 control
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD) // p.1 expansion
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD) // p.0 expansion
            .xVelocity(64.67)
            .yVelocity(51.9);

    private static final PinpointConstants pinpointConstraints = new PinpointConstants()
            .forwardPodY(168.5)
            .strafePodX(-67)
            .distanceUnit(DistanceUnit.MM)
            .hardwareMapName("odometry")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(
                new FollowerConstants()
                        .mass(massKg)
                        .forwardZeroPowerAcceleration(-35.92)
                        .lateralZeroPowerAcceleration(-64.54)
                        .translationalPIDFCoefficients(translationalPIDFCoefficients)
                        .headingPIDFCoefficients(headingPIDFCoefficients),
                hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(mecanumConstraints)
                .pinpointLocalizer(pinpointConstraints)
                .build();
    }
}
