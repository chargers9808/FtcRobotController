package org.firstinspires.ftc.teamcode.robots.base.opmodes;

import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.util.Timer;

import org.firstinspires.ftc.teamcode.robots.base.GamepadMapping;
import org.firstinspires.ftc.teamcode.robots.base.RobotBase;
import org.firstinspires.ftc.teamcode.robots.base.StaticData;

public abstract class BaseAuto<Robot extends RobotBase> extends OpModeBase<Robot> {
    protected Timer pathTimer = new Timer();
    protected Timer actionTimer = new Timer();
    private int pathState = 0;
    protected int returnState = 0;

    /**
     * See <a href="https://pedropathing.com/docs/pathing/examples/auto">Example Auto (Pedro Pathing)</a>
     * This method is continously called in {@link #loop()}. Use a state machine (switch case) to manage which path is active.
     *
     * @param pathState current path state/segment
     */
    public abstract void autonomousPathUpdate(int pathState);

    @Override
    public void opModeTypeSpecificInit() {
        robot.startConfiguration();
    }

    @Override
    public void init() {
        super.init();
    }

    @Override
    public void start() {
        pathTimer.resetTimer();
        actionTimer.resetTimer();
        super.start();
    }

    @Override
    public void loop() {
        autonomousPathUpdate(pathState);

        telemetryManager.addLine("- AUTO -");
        telemetryManager.addData("Path State", pathState);
        telemetryManager.addLine("");

        super.loop();
    }

    protected void setPathState(int pState, boolean resetActionTimer) {
        pathState = pState;
        pathTimer.resetTimer();
        if (resetActionTimer) actionTimer.resetTimer();
    }

    protected void setPathStateThenContinue(int pState, boolean resetActionTimer) {
        returnState = pathState + 1;
        setPathState(pState, resetActionTimer);
    }

    protected void nextState(boolean resetActionTimer) {
        setPathState( pathState + 1, resetActionTimer);
    }

    /***
     * Check if the action timer has been running for {period} ms
     * @param period
     * @return
     */
    protected boolean timeElapsed(long period) {
        return actionTimer.getElapsedTime() > period;
    }

    @Override
    protected GamepadMapping<Robot> instantiateGamepadMapping1() {
        return null;
    }

    @Override
    protected GamepadMapping<Robot> instantiateGamepadMapping2() {
        return null;
    }
}
