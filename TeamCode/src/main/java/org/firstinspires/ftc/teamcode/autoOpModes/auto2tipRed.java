package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.auto2tip;

@Autonomous(name = "r-1.5tip", group = "Autonomous")
public class auto2tipRed extends auto2tip {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Mirrors all the poses, stores color for teleop
        return HandoffPoseStorage.ALLIANCE.RED;
    }
}