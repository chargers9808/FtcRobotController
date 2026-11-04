package org.firstinspires.ftc.teamcode.robots.season.common.opmodes;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.robots.base.GamepadMapping;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.TeleOpBase;
import org.firstinspires.ftc.teamcode.robots.season.common.TestMapping;
import org.firstinspires.ftc.teamcode.robots.season.common.TestRobot;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Test Bot", group = "common")
public class TestTeleOp extends TeleOpBase<TestRobot> {
    @Override
    public void buildPaths(Follower follower) {

    }

    @Override
    protected TestRobot instantiateRobot() {
        return new TestRobot();
    }

    @Override
    protected GamepadMapping<TestRobot> instantiateGamepadMapping1() {
        return new TestMapping(robot, gamepad1);
    }

    @Override
    protected GamepadMapping<TestRobot> instantiateGamepadMapping2() {
        return null;
    }

}
