package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "b-1tip", group = "Autonomous")
public class autoTestingBlue extends autoTesting {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Stores color for teleop
        return HandoffPoseStorage.ALLIANCE.BLUE;
    }
}