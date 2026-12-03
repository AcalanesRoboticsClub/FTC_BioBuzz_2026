package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.auto1tip;

@Autonomous(name = "r-1tip", group = "Autonomous")
public class auto1tipRed extends auto1tip {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Mirrors all the poses, stores color for teleop
        return HandoffPoseStorage.ALLIANCE.RED;
    }
}