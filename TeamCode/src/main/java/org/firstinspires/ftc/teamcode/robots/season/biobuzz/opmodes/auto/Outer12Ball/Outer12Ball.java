package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto.Outer12Ball;

import static org.firstinspires.ftc.teamcode.robots.base.StaticData.allianceColor;
import static org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto.B9808AutoConstants.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;
import org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto.B9808BaseAuto;

public abstract class Outer12Ball extends B9808BaseAuto<B9808Robot> {
    private PathChain shootToPickup;
    private PathChain pickupToShoot;
    private PathChain shootToGardenFlower;
    private PathChain gardenFlowerToShoot;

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
                if (robot.atDestination() && actionTimer.getElapsedTime() > FIRST_SHOT_DELAY && robot.isFlywheelReady()) {
                    setPathStateThenContinue(UNLOAD_FIRST_STATE, true);
                }
                break;
            case 2:
                robot.followPath(shootToPickup);
                nextState(true);
                break;
            case 3:
                if( robot.atDestination() && actionTimer.getElapsedTime() > GARDEN_PICKUP_DELAY ) {
                    robot.followPath(pickupToShoot);
                    nextState(true);
                }
                break;
            case 4:
                if( robot.atDestination() && robot.isFlywheelReady() ) {
                    setPathStateThenContinue(UNLOAD_FIRST_STATE, true);
                }
                break;
            case 5:
                robot.armDown();
                robot.followPath(shootToGardenFlower);
                nextState(true);
                break;
            case 6:
                if( robot.atDestination() ) {
                    nextState(true);
                }
                break;
            case 7:
                if( actionTimer.getElapsedTime() > FLOWER_DELAY ) {
                    robot.followPath(gardenFlowerToShoot);
                    nextState(true);
                }
                break;
            case 8:
                if(actionTimer.getElapsedTime() > 500 ) {
                    robot.armUp();
                }
                if( robot.atDestination() ) {
                    setPathStateThenContinue(UNLOAD_FIRST_STATE, true);
                }
                break;
            case 9:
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
    protected Pose getStartPose() {
        return getPose( GARDEN_START_POSE, allianceColor);
    }

    @Override
    protected Pose getParkPose() {
        return getPose( LOADING_PARK_POSE, allianceColor);
    }

    @Override
    public void buildPaths(Follower follower) {
        Pose startPose = getStartPose();
        Pose shootPreloadPose = getPose( GARDEN_SHOOT_POSE, allianceColor);
        Pose pickupPose = getPose( GARDEN_PICKUP_POSE, allianceColor);
        Pose parkPose = getParkPose();
        Pose gardenFlowerPose = getPose( GARDEN_FLOWER_POSE, allianceColor);
        Pose gardenFlowerControlPoint = getPose( GARDEN_FLOWER_CONTROL_POINT, allianceColor);
        Pose flowerShootPose = getPose( LOADING_OUTER_SHOOT_POSE, allianceColor);

        startToShootPreload = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPreloadPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPreloadPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        shootToPickup = follower.pathBuilder()
                .addPath(new BezierLine(shootPreloadPose, pickupPose))
                .setLinearHeadingInterpolation(shootPreloadPose.getHeading(), pickupPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        pickupToShoot = follower.pathBuilder()
                .addPath(new BezierLine(pickupPose, shootPreloadPose))
                .setLinearHeadingInterpolation(pickupPose.getHeading(), shootPreloadPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        shootToGardenFlower = follower.pathBuilder()
                .addPath(new BezierCurve(shootPreloadPose, gardenFlowerControlPoint, gardenFlowerPose))
                .setLinearHeadingInterpolation(shootPreloadPose.getHeading(), gardenFlowerPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        gardenFlowerToShoot = follower.pathBuilder()
                .addPath(new BezierCurve(gardenFlowerPose, gardenFlowerControlPoint, flowerShootPose))
                .setLinearHeadingInterpolation(gardenFlowerPose.getHeading(), flowerShootPose.getHeading())
                .setBrakingStrength(0.25)
                .build();

        parkPath = follower.pathBuilder()
                .addPath(new BezierLine(flowerShootPose, parkPose))
                .setLinearHeadingInterpolation(flowerShootPose.getHeading(), parkPose.getHeading())
                .setBrakingStrength(0.25)
                .build();
    }
}
