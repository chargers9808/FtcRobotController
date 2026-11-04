package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;

@Autonomous(preselectTeleOp = "B9808")
public class RedGardenInside extends GardenInside {
    protected Pose getStartPose() {
        return new Pose(63, -14, Math.toRadians(0));
    }

    protected Pose getParkPose() {
        return new Pose(-24, -59.25, Math.toRadians(0));
    }

    protected Pose getShootPreloadPose() {
        return new Pose(56 , -24, Math.toRadians(-25));
    }

    @Override
    protected AllianceColor instantiateAllianceColor() {
        return AllianceColor.RED;
    }
}
