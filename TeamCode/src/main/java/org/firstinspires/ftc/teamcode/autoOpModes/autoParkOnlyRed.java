package org.firstinspires.ftc.teamcode.autoOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HandoffPoseStorage;
import org.firstinspires.ftc.teamcode.autoParkOnly;

@Autonomous(name = "r-parkOnly", group = "Autonomous")
public class autoParkOnlyRed extends autoParkOnly {
    @Override
    protected HandoffPoseStorage.ALLIANCE allianceColor() { // Stores color for teleop
        return HandoffPoseStorage.ALLIANCE.RED;
    }
}