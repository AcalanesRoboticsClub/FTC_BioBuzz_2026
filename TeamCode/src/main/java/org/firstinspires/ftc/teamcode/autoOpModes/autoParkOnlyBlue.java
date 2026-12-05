package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.autoParkOnly;

@Autonomous(name = "b-parkOnly", group = "Autonomous")
public class autoParkOnlyBlue extends autoParkOnly {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Stores color for teleop
        return HandoffPoseStorage.ALLIANCE.BLUE;
    }
}