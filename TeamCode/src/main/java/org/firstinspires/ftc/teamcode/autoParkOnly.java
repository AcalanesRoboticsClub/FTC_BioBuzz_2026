package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Shooter.Shooter;

public abstract class autoParkOnly extends LinearOpMode {

    private Follower follower;
    private Robot robot;

    // Each alliance's OpMode returns its color here. It is called while the poses below are being
    // built, before the subclass's own fields exist, so it must only return a constant.
    protected abstract HandoffPoseStorage.ALLIANCE allianceColor();

    // These two must stay above the poses: Java runs field initializers from top to bottom.
    // Poses are written for blue; red mirrors them across the field.
    private final HandoffPoseStorage.ALLIANCE alliance = allianceColor();
    protected final PoseFactory poseFactory = (alliance == HandoffPoseStorage.ALLIANCE.RED)
            ? PoseFactory.degrees().mirrorY(70.25).mirrorX(70.25)
            : PoseFactory.degrees();

    private final Pose start = poseFactory.of(127.7586, 9.8584, 90);
    private final Pose path1 = poseFactory.of(127.6212, 24.1369, 180);
    private final Pose path1Control1 = poseFactory.of(123.0995, 18.1764, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> storeAllianceColor()), // Store alliance

                // Deploy Robot at starting pose
                instant(() -> robot.deploy()),
                waitMs(1000), // ensure robot deployment
                instant(() -> robot.shooter.elevator.toggleBottomPos()),

                follow(follower, path1()), // park

                instant(() -> robot.shooter.elevator.toggleBottomPos()),

                waitMs(100), // Let robot settle

                instant(() -> robot.shooter.paddle.stowEndAuto()), // Move paddle to known position for teleop

                // Store robot state for teleop
                instant(() -> HandoffPoseStorage.robotPose = follower.pose()),
                instant(() -> Shooter.numNectar = 0),
                instant(() -> Shooter.numPollen = 0),

                waitMs(1500) // Allow movement to settle
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = PedroConstants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robot.beginLoop(); // must be first: clears the bulk cache before any hardware read this loop
            follower.update();
            Scheduler.execute();
            robot.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public void storeAllianceColor() {
        HandoffPoseStorage.alliance_color = alliance;
    }
}
