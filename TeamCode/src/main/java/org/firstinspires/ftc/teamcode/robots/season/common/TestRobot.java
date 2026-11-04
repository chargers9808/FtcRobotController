package org.firstinspires.ftc.teamcode.robots.season.common;

import static org.firstinspires.ftc.teamcode.robots.season.decode.jetfire.JetFireConstants.INTAKE_CURRENT_THRESHOLD_AMPS;
import static org.firstinspires.ftc.teamcode.robots.season.decode.jetfire.JetFireConstants.INTAKE_DIRECTION;
import static org.firstinspires.ftc.teamcode.robots.season.decode.jetfire.JetFireConstants.INTAKE_MOTOR_DEVICE_NAME;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.drivetrain.pedroPathing.TestRobotConstants;
import org.firstinspires.ftc.teamcode.robots.base.RobotBase;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.OpModeBase;

@Configurable
public class TestRobot extends RobotBase {

    @Override
    public void initHardware(HardwareMap hardwareMap) {
        super.init(hardwareMap, new Pose(64.2, -58.08, Math.toRadians(-90)), OpModeBase.AllianceColor.BLUE);
    }

    @Override
    public void startConfiguration() {

    }

    @Override
    protected FieldType instantiateFieldType() {
        return FieldType.SQUARE_INVERTED_ALLIANCE;
    }

    @Override
    public Follower instantiateFollower(HardwareMap hardwareMap) {
        return TestRobotConstants.createFollower(hardwareMap);
    }
}