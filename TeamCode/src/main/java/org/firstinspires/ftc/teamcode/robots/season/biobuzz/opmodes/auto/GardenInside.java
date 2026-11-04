package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;

public abstract class GardenInside  extends B9808BaseAuto<B9808Robot>{

    private PathChain startToShootPreload;
    private PathChain parkPath;

    abstract Pose getShootPreloadPose();

    @Override
    public void autonomousPathUpdate(int pathState) {
        switch (pathState) {
            case 0:
                robot.followPath(startToShootPreload);
                robot.toggleFlywheel();
                robot.toggleIntake();
                nextState(true);
                break;
            case 1:
                if (actionTimer.getElapsedTime() > 400 && robot.isFlywheelReady()) {
                    returnState = 2;
                    setPathState(UNLOAD_FIRST_STATE, true);
                }
                break;
            case 2:
                robot.toggleSubsystems(false);
                robot.followPath(parkPath);
                setPathState(END_STATE, true);
                break;
            default:
                basehandlers(pathState);
                break;
        }
    }

    @Override
    public void buildPaths(Follower follower) {
        Pose startPose = this.getStartPose();
        Pose shootPreloadPose = this.getShootPreloadPose();
        Pose parkPose = this.getParkPose();
        startToShootPreload = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPreloadPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPreloadPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        parkPath = follower.pathBuilder()
                .addPath(new BezierLine(shootPreloadPose, parkPose))
                .setLinearHeadingInterpolation(shootPreloadPose.getHeading(), parkPose.getHeading())
                .setBrakingStrength(0.25)
                .build();
    }
}
