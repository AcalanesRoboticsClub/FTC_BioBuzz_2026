package org.firstinspires.ftc.teamcode.Shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Shooter class holds elevator, hood, and paddle mechanisms
 */

@Config
public class Shooter {
    public Hood hood;
    public Paddle paddle;
    public Elevator elevator;

    public enum HOOD_STATE {HIGH, LOW, INC, DEC, INC_SMALL, DEC_SMALL};
    public static HOOD_STATE hood_state = HOOD_STATE.LOW;

    public enum PADDLE_TYPE {FLOWER, SHOOT};
    public static PADDLE_TYPE paddleTypeToggle = PADDLE_TYPE.SHOOT;
    public static double numPollen = 0;
    public static double numNectar = 0;

    double timeToElevatorDown = 1.25;
    boolean elevatorDeployed = false;
    ElapsedTime pauseShootTimer = new ElapsedTime();
    boolean pauseToShoot = false;
    double volts = 14;

    ShotTree tree;

    public Shooter(HardwareMap hardwareMap) {
        hood = new Hood(hardwareMap);
        paddle = new Paddle(hardwareMap);
        elevator = new Elevator(hardwareMap);
    }

    /**
     * At the start of the match, moves elevator slightly upward
     */
    public void deploy() {
        elevator.resetElevatorTimer();
        elevator.goToPos(3);
    }

    public void incPollen() {
        numPollen += 1;
        if (numPollen > 4) { numPollen = 4; }
        setShootProfile();
    }
    public void decPollen() {
        numPollen -= 1;
        if (numPollen < 0) { numPollen = 0; }
        setShootProfile();
    }
    public void incNectar() {
        numNectar += 1;
        if (numNectar > 4) { numNectar = 4; }
        setShootProfile();
    }
    public void decNectar() {
        numNectar -= 1;
        if (numNectar < 0) { numNectar = 0; }
        setShootProfile();
    }

    /**
     * Toggles flower mode
     * On - paddle changes to flower velocity, hood moves to top position, elevator moves to flower height
     * Off - paddle changes to shoot velocity
     */
    public void toggleFlowerMode() {
        if (paddleTypeToggle == PADDLE_TYPE.FLOWER) {
            paddleTypeToggle = PADDLE_TYPE.SHOOT;
            paddle.toggleShootVelocity();
        }
        else {
            paddleTypeToggle = PADDLE_TYPE.FLOWER;
            elevator.toggleFlowerPos();
            hood.hoodFlower();
            paddle.toggleFlowerVelocity();
        }
    }

    /**
     * Checks if flower mode is on
     * @return true if flower mode is on
     */
    public boolean isFlowerMode() {
        if (paddleTypeToggle == PADDLE_TYPE.FLOWER) {
            return true;
        }
        return false;
    }

    /**
     * Changes the hood position based on the inputted state
     * @param state the state to change the hood to
     */
    public void changeHoodPos(HOOD_STATE state) {
        hood_state = state;
        if (hood_state == HOOD_STATE.HIGH) { // top position
            hood.hoodShootHigh();
        }
        if (hood_state == HOOD_STATE.LOW) { // bottom position
            hood.hoodShootLow();
        }
        if (hood_state == HOOD_STATE.INC_SMALL) { // increments by a small amount
            hood.incPosition_small();
        }
        if (hood_state == HOOD_STATE.DEC_SMALL) { // decrements by a small amount
            hood.decPosition_small();
        }
        if (hood_state == HOOD_STATE.INC) { // increments by a large amount
            hood.incPosition();
        }
        if (hood_state == HOOD_STATE.DEC) { // decrements by a large amount
            hood.decPosition();
        }
    }

    /**
     * Sets a preset for shooting (for comp 2)
     * @param numPollen number of pollen
     * @param numNectar number of nectar
     */
    public void setPreset(double numPollen, double numNectar) {
        Shooter.numPollen = numPollen;
        Shooter.numNectar = numNectar;
        setShootProfile();
    }

    /**
     * Sets the paddle, hood, and elevator to shooting positions/velocities given numPollen and numNectar
     */
    public void setShootProfile() {
        if (numPollen == 1) {
            paddle.setShootVelocity(1800);
            hood.setPos(0.26);
//            elevator.toggleTopPos();
        }
        if(numPollen == 2) {
            paddle.setShootVelocity(1800);
            hood.setPos(0.24);
//            elevator.toggleTopPos();
        }
        else if(numPollen == 3) {
            paddle.setShootVelocity(2000);
            hood.setPos(0.26);
//            elevator.toggleTopPos();
        }
        else if(numPollen == 4) {
            paddle.setShootVelocity(2000);
            hood.setPos(0.07);
//            elevator.toggleTopPos();
        }
        else if (numNectar == 1) {
            paddle.setShootVelocity(1600);
            hood.setPos(0.18);
//            elevator.toggleTopPos();
        }
        else if (numNectar == 2) {
            paddle.setShootVelocity(1900);
            hood.setPos(0.1);
//            elevator.toggleTopPos();
        }
        else {
            paddle.setShootVelocity(Paddle.shootVelocity);
        }
    }

    /**
     * Calculates position/velocity of paddle, hood, and elevator and sets them
     * @param numPollen number of pollen in sleeve
     * @param numNectar number of nectar in sleeve
     */
    public void setShootProfile(double numPollen, double numNectar) {
        Shooter.numPollen = numPollen;
        Shooter.numNectar = numNectar;
        setShootProfile();
    }

    /**
     * Calculates position/velocity of paddle, hood, and elevator and sets them
     * @param numPollen number of pollen in sleeve
     * @param numNectar number of nectar in sleeve
     * @param pose robot pose
     */
    public void setShootProfile(double numPollen, double numNectar, double pose) {
        paddle.setShootVelocity(Paddle.shootVelocity);
        hood.setPos(0.22);
//        elevator.goToPos(0);
    }

    /**
     * Starts shoot
     */
    public void shoot() {
        paddle.setSavedVoltage(this.volts);
        if (!isFlowerMode() && !pauseToShoot) {
//            setShootProfile();
            paddle.toggleShoot();
            pauseShootTimer.reset();
            pauseToShoot = true;
        }
        else if (isFlowerMode()) {
            paddle.toggleShoot();
            pauseToShoot = true;
        }
//        paddle.toggleShoot();
//        pauseToShoot = false;
    }

    /**
     * Updates shooter mechanisms
     * @param dt elapsed time since last call
     * @param volts current voltage
     * @param runPaddle if true, paddle runs
     */
    public void updateShooter(double dt, double volts, boolean runPaddle) {
        // Move elevator down after it moves slightly up on deploy
//        if (timeToElevatorDown < 0 && !elevatorDeployed) {
//            elevator.toggleBottomPos();
//            elevatorDeployed = true;
//        }
//        else if (!elevatorDeployed) {
//            timeToElevatorDown -= dt;
//        }
        this.volts = volts;

        // Pause to shoot to let elevator raise
        if (pauseToShoot && pauseShootTimer.seconds() > 3) {
//            paddle.toggleShoot();
            Shooter.numNectar = 0;
            Shooter.numPollen = 0;
            pauseToShoot = false;
        }

        // Update hood and elevator
        hood.updateHood();
        elevator.updateElevator(dt, volts);

        // If initial delay is over, run the paddle
        if (runPaddle) {
            paddle.updatePaddle(dt, volts, Elevator.elevatorisUp);
        }

        // When elevator is moving down, move paddle to normal resting position
        if (elevator.movingDown() && paddle.getState() == Paddle.LAUNCH_STATE.REST_ELEVATOR_UP) {
            paddle.toggleNormalRest();
        }

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("time to elevator down", timeToElevatorDown);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /**
     * Motion profile function
     * @param maxAccel maximum acceleration
     * @param maxVel maximum velocity
     * @param distance distance to move
     * @param elapsedTime total time elapsed since motion profile started
     * @return array of the calculated distance, velocity, and acceleration
     */
   public static double[] motion_profile(double maxAccel, double maxVel, double distance, double elapsedTime) {
        // time to get to max velocity
        double acceleration_dt = maxVel / maxAccel;

        // if can't get to max, go as much as possible
        double halfway_distance = distance / 2;
        double acceleration_distance = 0.5 * maxAccel * Math.pow(acceleration_dt, 2);

        if (acceleration_distance > halfway_distance) {
            acceleration_dt = Math.sqrt(halfway_distance / (0.5 * maxAccel));
        }

        acceleration_distance = 0.5 * maxAccel * Math.pow(acceleration_dt, 2);

        // recalculate max velocity based on time to accelerate and decelerate
        maxVel = maxAccel * acceleration_dt;

        // decelerate at the same rate we accelerate
        double deceleration_dt = acceleration_dt;

        // calculate the time at max velocity
        double cruise_distance = distance - 2 * acceleration_distance;
        double cruise_dt = cruise_distance / maxVel;
        double deceleration_time = acceleration_dt + cruise_dt;

        // check if still in the motion profile
        double entire_dt = acceleration_dt + cruise_dt + deceleration_dt;
        if (elapsedTime > entire_dt) {
            return new double[] {distance, 0, 0};
        }

        // if we're accelerating
        if (elapsedTime < acceleration_dt) {
            // use the kinematic equation for acceleration
            return new double[] {0.5 * maxAccel * Math.pow(elapsedTime, 2), maxAccel * elapsedTime, maxAccel};
        }

        // if we're cruising (constant acceleration)
        else if (elapsedTime < deceleration_time) {
            acceleration_distance = 0.5 * maxAccel * Math.pow(acceleration_dt, 2);
            double cruise_current_dt = elapsedTime - acceleration_dt;

            // use the kinematic equation for constant velocity
            return new double[] {acceleration_distance + maxVel * cruise_current_dt,
                    maxVel,
                    0};
        }

        // if we're decelerating
        else {
            acceleration_distance = 0.5 * maxAccel * Math.pow(acceleration_dt, 2);
            cruise_distance = maxVel * cruise_dt;
            deceleration_time = elapsedTime - deceleration_time;

            // use the kinematic equations to calculate the instantaneous desired position
            return new double[] {acceleration_distance + cruise_distance + maxVel * deceleration_time - 0.5 * maxAccel * Math.pow(deceleration_time, 2),
                    maxVel - maxAccel * deceleration_time,
                    -maxAccel};
        }
   }

    /**
     * Motion profile function that uses the distance travelled instead of elapsedTime
     * @param accelDist distance to accelerate
     * @param cruiseDist distance to cruise
     * @param targetVel target velocity
     * @param v0 initial velocity (make it nonzero to prevent stalling)
     * @param d distance travelled
     * @return array of calculated velocity, acceleration, and if done or not
     */
    public static double[] distance_profile(double accelDist, double cruiseDist,
                                            double targetVel, double v0, double d) {
        d = Math.max(d, 0);
        // calculate acceleration to reach velocity at accelDist
        double a = (targetVel * targetVel - v0 * v0) / (2 * accelDist);

        if (d < accelDist) {
            return new double[] { Math.sqrt(v0 * v0 + 2 * a * d), a, 0 };
        } else if (d < accelDist + cruiseDist) {
            return new double[] { targetVel, 0, 0 };
        } else {
            return new double[] { 0, 0, 1 }; // done, let it decelerate on its own first
        }
    }
}
