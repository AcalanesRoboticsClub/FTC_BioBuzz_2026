package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Shooter.Paddle;
import org.firstinspires.ftc.teamcode.Shooter.Shooter;

public abstract class autoTesting extends LinearOpMode {

    private Follower follower;
    private Robot robot;

    // Each alliance's OpMode returns its color here. It is called while the poses below are being
    // built, before the subclass's own fields exist, so it must only return a constant.
    protected abstract HandoffPoseStorage.ALLIANCE allianceColor();

    // These two must stay above the poses: Java runs field initializers from top to bottom.
    // Poses are written for blue; red mirrors them across the field.
    private final HandoffPoseStorage.ALLIANCE alliance = allianceColor();
    protected final PoseFactory poseFactory = (alliance == HandoffPoseStorage.ALLIANCE.RED)
            ? PoseFactory.degrees().mirrorX(70.25)
            : PoseFactory.degrees();

    private final Pose start = poseFactory.of(82.915, 131.2598, -90);
    private final Pose moveToGarden = poseFactory.of(128.0973, 112.8543, 90);
    private final Pose moveToGardenControl1 = poseFactory.of(82.916, 104.1176, 0);
    private final Pose moveToGardenControl2 = poseFactory.of(113.9938, 99.5902, 0);
    private final Pose pickupFromGardenStart = poseFactory.of(128.0973, 112.8543, 90);
    private final Pose pickupFromGarden = poseFactory.of(132.2973, 130.194, 90);
    private final Pose moveToFarHive = poseFactory.of(82.9964, 15.5145, 89.9694);
    private final Pose moveToFarHiveControl1 = poseFactory.of(130.1517, 106.7118, 0);
    private final Pose moveToFarHiveControl2 = poseFactory.of(120.9349, 79.2577, 0);
    private final Pose moveToFarHiveControl3 = poseFactory.of(128.5202, 31.876, 0);
    private final Pose moveToFarHiveControl4 = poseFactory.of(83, 22.3397, 0);
    private final Pose parkStart = poseFactory.of(82.9964, 15.5145, 90);
    private final Pose park = poseFactory.of(127.7043, 46.225, 180);
    private final Pose parkControl1 = poseFactory.of(111.1303, 46.4185, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> storeAllianceColor()), // Store alliance

                // Deploy Robot at starting pose
                instant(() -> robot.deploy()),
                waitMs(500), // ensure robot deployment

                // Launch 4 preloaded pollen
                instant(() -> robot.shooter.setShootProfile(3, 0)),
                waitMs(800), // allow elevator to rise
                instant(() -> robot.shooter.paddle.toggleShoot()),
                waitMs(2500), // wait during launch

                // Move to garden and intake the 4 pollen there
                follow(follower, moveToGarden()), // Lines up in front of garden
                instant(() -> robot.intake.toggle()), // Enable intake (matches TeleOP toggle if intake starts in rest)
                follow(follower, pickupFromGarden()), // Drives into pollen
                waitMs(1000), // Wait to ensure pollen are picked up

                // Go to other hive and shoot, hopefully after a tip
                follow(follower, moveToFarHive()),
                waitMs(500),
                instant(() -> robot.intake.rest()), // Stop intake

                // Launch 4 pollen
                instant(() -> robot.shooter.setShootProfile(3, 0)),
                waitMs(800), // allow elevator to rise
                instant(() -> robot.shooter.paddle.toggleShoot()),
                waitMs(2500), // wait during launch

                // Park and stow robot as needed
                follow(follower, park()),
                waitMs(100), // Let robot settle

                instant(() -> robot.shooter.paddle.stowEndAuto()), // Move paddle to known position for teleop

                // Store robot state for teleop
                instant(() -> HandoffPoseStorage.robotPose = follower.pose()),
                instant(() -> Shooter.numNectar = 0),
                instant(() -> Shooter.numPollen = 0),

                waitMs(3000) // Allow movement to settle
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

    public Path moveToGarden() {
        return Paths.curve(start, moveToGardenControl1, moveToGardenControl2, moveToGarden).linear(start, moveToGarden);
    }

    public Path pickupFromGarden() {
        return Paths.line(pickupFromGardenStart, pickupFromGarden).linear(pickupFromGardenStart, pickupFromGarden);
    }

    public Path moveToFarHive() {
        return Paths.curve(pickupFromGarden, moveToFarHiveControl1, moveToFarHiveControl2, moveToFarHiveControl3, moveToFarHiveControl4, moveToFarHive).reverseTangent();
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    public void storeAllianceColor() { // Store color for teleop
        HandoffPoseStorage.alliance_color = alliance;
    }
}