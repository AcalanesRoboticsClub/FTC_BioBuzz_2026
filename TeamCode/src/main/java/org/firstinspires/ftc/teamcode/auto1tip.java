package org.firstinspires.ftc.teamcode;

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

public abstract class auto1tip extends LinearOpMode {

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

    private final Pose start = poseFactory.of(84.9954, 131.0753, 270);
    private final Pose moveToHive = poseFactory.of(85, 123, 270);
    private final Pose moveToGarden = poseFactory.of(127.5, 107.5066, 90);
    private final Pose moveToGardenControl1 = poseFactory.of(85, 106.0935, 0);
    private final Pose moveToGardenControl2 = poseFactory.of(113.9938, 99.5902, 0);
    private final Pose moveToGardenControl3 = poseFactory.of(127.5, 101.4394, 0);
    private final Pose pickupFromGardenStart = poseFactory.of(127.5, 107.5066, 90);
    private final Pose pickupFromGarden = poseFactory.of(132.7722, 129.8428, 90);
    private final Pose awayFromGarden = poseFactory.of(130.8804, 124.7896, 90);
    private final Pose moveToHive2Start = poseFactory.of(130.8804, 124.7896, 90);
    private final Pose moveToHive2 = poseFactory.of(85.3035, 123.1265, 270);
    private final Pose parkStart = poseFactory.of(85.3035, 123.1265, 270);
    private final Pose park = poseFactory.of(127.6074, 49.6292, 180);
    private final Pose parkControl1 = poseFactory.of(130.8949, 95.4721, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> storeAllianceColor()), // Store alliance

                // Deploy Robot at starting pose, goes to elevator top
                instant(() -> robot.deploy()),
                waitMs(800), // ensure robot deployment

                follow(follower, moveToHive()), // move forward 8 inches
                waitMs(1000), // push back any balls that fell out

                // Launch 3 preloaded pollen
                instant(() -> robot.shooter.setShootProfile(3, 0)),
                instant(() -> robot.shooter.elevator.toggleTopPos()),
                waitMs(800), // allow elevator to rise
                instant(() -> robot.shooter.paddle.toggleShoot()),
                waitMs(2500), // wait during launch

                instant(() -> robot.shooter.elevator.toggleBottomPos()),


                // Intake 3 new pollen from garden
                follow(follower, moveToGarden()),
                instant(() -> robot.intake.toggle()), // Enable intake
                follow(follower, pickupFromGarden()),
                waitMs(1000), // Wait to ensure pollen are picked up

                follow(follower, awayFromGarden()),
                follow(follower, moveToHive2()),

                // Launch next 4 pollen
                instant(() -> robot.shooter.setShootProfile(3, 0)),
                instant(() -> robot.shooter.elevator.toggleTopPos()),
                instant(() -> robot.intake.rest()), // Stop intake
                waitMs(800), // allow elevator to rise
                instant(() -> robot.shooter.paddle.toggleShoot()),
                waitMs(2500), // wait during launch

                instant(() -> robot.shooter.elevator.toggleBottomPos()),


                follow(follower, park()),
                waitMs(100), // Let robot settle

                instant(() -> robot.shooter.paddle.stowEndAuto()), // Move paddle to known position for teleop

                // Store robot state for teleop
                instant(() -> HandoffPoseStorage.robotPose = follower.pose()),
                instant(() -> Shooter.numNectar = 0),
                instant(() -> Shooter.numPollen = 0),

                waitMs(5000) // Allow movement to settle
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

    public Path moveToHive() {
        return Paths.line(start, moveToHive).constant(moveToHive);
    }

    public Path moveToGarden() {
        return Paths.curve(moveToHive, moveToGardenControl1, moveToGardenControl2, moveToGardenControl3, moveToGarden).tangent();
    }

    public Path pickupFromGarden() {
        return Paths.line(pickupFromGardenStart, pickupFromGarden).linear(pickupFromGardenStart, pickupFromGarden);
    }

    public Path awayFromGarden() {
        return Paths.line(pickupFromGarden, awayFromGarden).constant(awayFromGarden);
    }

    public Path moveToHive2() {
        return Paths.line(moveToHive2Start, moveToHive2).linear(moveToHive2Start, moveToHive2);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    public void storeAllianceColor() { // Store color for teleop
        HandoffPoseStorage.alliance_color = alliance;
    }
}
