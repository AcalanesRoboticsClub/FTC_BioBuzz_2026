package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.autoOppositeSide;

@Autonomous(name = "r-oppositeDelay", group = "Autonomous")
public class autoOppositeSideRed extends autoOppositeSide {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Mirrors all the poses, stores color for teleop
        return HandoffPoseStorage.ALLIANCE.RED;
    }
}