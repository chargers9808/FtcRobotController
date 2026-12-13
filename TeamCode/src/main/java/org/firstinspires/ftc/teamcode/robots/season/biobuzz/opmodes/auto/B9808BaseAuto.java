package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto;

import static org.firstinspires.ftc.teamcode.robots.base.StaticData.allianceColor;
import static org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Constants.FEED_COOLDOWN_MS;

import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.robots.base.RobotBase;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.BaseAuto;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.OpModeBase;
import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;

public abstract class B9808BaseAuto<Robot extends RobotBase>  extends BaseAuto<B9808Robot> {
    protected final static int UNLOAD_FIRST_STATE = 200;
    protected final static int UNLOAD_FIRST_WAIT_STATE = UNLOAD_FIRST_STATE + 1;
    protected final static int UNLOAD_SECOND_STATE = UNLOAD_FIRST_WAIT_STATE + 1;
    protected final static int UNLOAD_SECOND_WAIT_STATE = UNLOAD_SECOND_STATE + 1;
    protected final static int UNLOAD_THIRD_STATE = UNLOAD_SECOND_WAIT_STATE + 1;
    protected final static int UNLOAD_THIRD_WAIT_STATE = UNLOAD_THIRD_STATE + 1;
    protected final static int UNLOAD_FOURTH_STATE = UNLOAD_THIRD_WAIT_STATE + 1;
    protected final static int UNLOAD_FOURTH_WAIT_STATE = UNLOAD_FOURTH_STATE + 1;
    protected final static int UNLOAD_FINAL_STATE = UNLOAD_FOURTH_WAIT_STATE + 1;
    protected final static int END_STATE = 99;


    protected final static int SHOOT_WAIT_PERIOD = 750;
    protected final static long FEED_WAIT_PERIOD = FEED_COOLDOWN_MS;

    protected PathChain startToShootPreload;
    protected PathChain parkPath;

    abstract protected Pose getStartPose();

    abstract protected Pose getParkPose();

    @Override
    protected B9808Robot instantiateRobot() {
        return new B9808Robot();
    }
	
    @Override
    protected Pose instantiateStartPose() {
        return this.getStartPose();
    }

    /***
     * Common state handlers for all Biobuzz autos
     *
     * @param pathState
     */
    protected void basehandlers(int pathState) {
        switch(pathState) {
            case UNLOAD_FIRST_STATE:
            case UNLOAD_SECOND_STATE:
            case UNLOAD_THIRD_STATE:
            case UNLOAD_FOURTH_STATE:
                if (robot.isReadyToShoot() && timeElapsed(SHOOT_WAIT_PERIOD)) {
                    robot.fire();
                    nextState(true);
                }
                break;
            case UNLOAD_FIRST_WAIT_STATE:
            case UNLOAD_SECOND_WAIT_STATE:
            case UNLOAD_THIRD_WAIT_STATE:
            case UNLOAD_FOURTH_WAIT_STATE:
                if( timeElapsed(FEED_WAIT_PERIOD)) {
                    robot.setFeed(false);
                    nextState(true);
                }
                break;
            case UNLOAD_FINAL_STATE:
                setPathState(returnState, true);
                break;
            case END_STATE:
                robot.toggleSubsystems(false);
                break;
        }
    }

}
