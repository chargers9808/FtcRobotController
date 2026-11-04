package org.firstinspires.ftc.teamcode.robots.season.common;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robots.base.PrimaryDriverGamepadMapping;
import org.firstinspires.ftc.teamcode.robots.base.StaticData;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.OpModeBase;

public class TestMapping extends PrimaryDriverGamepadMapping<TestRobot> {

    public TestMapping(TestRobot testRobot, Gamepad gamepad) {
        super(testRobot, gamepad);
    }

    @Override
    public void onYPressed() {
        OpModeBase.AllianceColor allianceColor = StaticData.allianceColor == OpModeBase.AllianceColor.BLUE ? OpModeBase.AllianceColor.RED : OpModeBase.AllianceColor.BLUE;
        StaticData.allianceColor = allianceColor;
        robot.setFieldCentricOffset(allianceColor);
    }

    @Override
    public void onBPressed() {
        robot.setMotorDirection( "intake", DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void onAPressed() {
        robot.setMotorDirection( "intake", DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void onXPressed() {

    }

    @Override
    public void leftJoystick(float x, float y) {

    }

    @Override
    public void rightJoystick(float x, float y) {

    }

    @Override
    public void leftTrigger(float val) {

    }

    @Override
    public void rightTrigger(float val) {

    }

    @Override
    public void onLeftTriggerPressed() {

    }

    @Override
    public void onRightTriggerPressed() {

    }

    @Override
    public void onLeftTriggerReleased() {

    }

    @Override
    public void onRightTriggerReleased() {

    }

    @Override
    public void onLeftBumperPressed() {

    }

    @Override
    public void onRightBumperPressed() {

    }

    @Override
    public void onDpadUpPressed() {

    }

    @Override
    public void onDpadRightPressed() {

    }

    @Override
    public void onDpadDownPressed() {

    }

    @Override
    public void onDpadLeftPressed() {

    }
}
