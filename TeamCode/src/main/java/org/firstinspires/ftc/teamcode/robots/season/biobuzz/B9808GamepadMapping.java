package org.firstinspires.ftc.teamcode.robots.season.biobuzz;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robots.base.PrimaryDriverGamepadMapping;

public class B9808GamepadMapping extends PrimaryDriverGamepadMapping<B9808Robot>  {
    public B9808GamepadMapping(B9808Robot robot, Gamepad gamepad) {
        super(robot, gamepad);
    }

    private double FW_DELTA = .005;

    private long FEED_DELTA_MS = 10;
    @Override
    public void onYPressed() {
        robot.toggleFlywheel();
    }

    @Override
    public void onBPressed() {
        robot.fire();
    }

    @Override
    public void onAPressed() {
        robot.aimRobot();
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
        robot.setReverseIntake(val > 0.05);
    }

    @Override
    public void rightTrigger(float val) {
        if (val > 0.05 && robot.isReadyToShoot()){
            robot.aimRobot();
            robot.fire();
            gamepad.rumble(200);
        } else {
            robot.setFeed(false);
        }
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
        robot.toggleIntake();
    }

    @Override
    public void onRightBumperPressed() {

    }

    @Override
    public void onDpadUpPressed() {
        //robot.changeFlywheelTarget( FW_DELTA );
        robot.changeFeedRuntime( FEED_DELTA_MS );
    }

    @Override
    public void onDpadRightPressed() {
        robot.changeFeedCooldown( FEED_DELTA_MS );
    }

    @Override
    public void onDpadDownPressed() {
        robot.changeFeedRuntime( -FEED_DELTA_MS );
        //robot.changeFlywheelTarget( - FW_DELTA );
    }

    @Override
    public void onDpadLeftPressed() {
        robot.changeFeedCooldown( -FEED_DELTA_MS );
    }
}
