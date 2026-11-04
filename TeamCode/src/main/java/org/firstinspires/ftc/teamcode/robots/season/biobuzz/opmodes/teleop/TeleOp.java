package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.robots.base.GamepadMapping;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.TeleOpBase;
import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808GamepadMapping;
import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "B9808", group = "biobuzz")
public class TeleOp extends TeleOpBase<B9808Robot> {
    @Override
    public void buildPaths(Follower follower) {

    }

    @Override
    protected B9808Robot instantiateRobot() {
        return new B9808Robot();
    }

    @Override
    protected GamepadMapping<B9808Robot> instantiateGamepadMapping1() {
        return new B9808GamepadMapping(robot, gamepad1);
    }

    @Override
    protected GamepadMapping<B9808Robot> instantiateGamepadMapping2() {
        return null;
    }
}
