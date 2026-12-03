package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.auto1tip;

@Autonomous(name = "b-1tip", group = "Autonomous")
public class auto1tipBlue extends auto1tip {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Stores color for teleop
        return HandoffPoseStorage.ALLIANCE.BLUE;
    }
}