package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Robot;

@Autonomous(preselectTeleOp = "B9808")
public class BlueGardenInside extends GardenInside {

    protected Pose getStartPose() {
        return new Pose(88, 134.5, Math.toRadians(0));
    }

    protected Pose getParkPose() {
        return new Pose(-57.24, -43.5, Math.toRadians(-127.5));
    }

    protected Pose getShootPreloadPose() {
        return new Pose(88, 130.5, Math.toRadians(0));
    }

    @Override
    protected AllianceColor instantiateAllianceColor() {
        return AllianceColor.BLUE;
    }
}
