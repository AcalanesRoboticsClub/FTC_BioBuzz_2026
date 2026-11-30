package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "r-1tip", group = "Autonomous")
public class autoTestingRed extends autoTesting {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Mirrors all the poses, stores color for teleop
        return HandoffPoseStorage.ALLIANCE.RED;
    }
}