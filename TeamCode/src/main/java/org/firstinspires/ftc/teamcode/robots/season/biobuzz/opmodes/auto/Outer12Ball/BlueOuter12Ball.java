package org.firstinspires.ftc.teamcode.robots.season.biobuzz.opmodes.auto.Outer12Ball;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(preselectTeleOp = "B9808", group = "Blue", name = "Blue 12Ball Outside")
public class BlueOuter12Ball extends Outer12Ball {
    @Override
    protected AllianceColor instantiateAllianceColor() {
        return AllianceColor.BLUE;
    }
}
