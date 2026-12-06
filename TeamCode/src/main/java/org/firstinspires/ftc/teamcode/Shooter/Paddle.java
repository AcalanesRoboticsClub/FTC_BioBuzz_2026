package org.firstinspires.ftc.teamcode.Shooter;

//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class Paddle {
    DcMotorEx paddleMotor;

    public static double VOLTAGE_SCALE_FACTOR = 1.125;
    final double NUDGE_ZERO_AMOUNT = 5;
    double paddleZeroPos = 0.0; // degrees

    // Acceleration limit
    static boolean SLEW_PID = false;
    static double SLEW_RATE = 0.15;

    // Angle constants
    final double REST_ANGLE = 267.0; // help guide objects into sleeve
    final double REST_UP_ANGLE = 310.0; // prevent objects from falling out
    final double REST_END_AUTO_ANGLE = 180; // rest in known pos at end of autonomous
    final double SHOOT_POS_ANGLE = 85.0;
    final double FLOWER_POS_ANGLE = 110.0;
    final double FLOWER_REVERSE_ANGLE = 0.0;
    final double SHOOT_ANGLE = 360 * 2.75;
    final double FLOWER_ANGLE = 360 + 50;

    // Mechanism constants
    final double GEAR_RATIO = 10.0 / 24.0;
    final double TICKS_PER_REV = 224.0; // gobilda - 357.7?

    // Tolerances
    public static double ANGLE_TOLERANCE_TO_SHOOT = 10;
    public static double ANGLE_TOLERANCE_TO_REST = 10;
    double targetAngle = 0;

    // STATES
    public enum LAUNCH_STATE {
        REST, // normal rest position
        REST_ELEVATOR_UP, // rest position when elevator is up
        REST_END_AUTO, // rest position for end of autonomous
        POSITION, // move backwards a position to give shoot profile more time to get up to speed
        SHOOT, // shoot (either flower or regular shoot)
        SPIT}; // reverse direction to spit out game objects
    public static LAUNCH_STATE launch_state = LAUNCH_STATE.REST;
    public enum LAUNCH_TYPE {FLOWER, SHOOT};
    public static LAUNCH_TYPE launchType = LAUNCH_TYPE.SHOOT;
    boolean shootToggle = false;
    boolean elevatorUpReadyForProfile = true;
    boolean secondFlowerStage = false;

    // Profile values
    double lastTargetAngle = 0;
    double profileStartAngle = 0;
    double profileTargetAngle = 0;
    double profileDir = 1;
    double refAngle = 0;
    ElapsedTime paddle_motion_timer = new ElapsedTime();

    // Shooting profile values
    double shootRefVel = 0;
    double filteredVel = 0; // TODO: change to kalman filter to smooth motion
    // Velocity low-pass filter, set as a time constant in seconds so the smoothing stays the same
    // whatever the loop rate is. The filter weight each loop is 1 - exp(-dt / tau).
    // 0.03 s is the same as alpha 0.3 at the ~90 Hz loop (and alpha 0.7 at the old ~30 Hz loop).
    // 0 = no filter.
    public static double LAUNCH_VEL_FILTER_TAU_S = 0.03;
    ElapsedTime shootTimer = new ElapsedTime();
    double shootDist = 0;
    public static double shootVelocity = 1700;
    public double profileShootVelocity = 1700; // during shot profile keep target velocity constant

    // PID TUNING COEFFICIENTS
    @Config
    public static class PADDLE_PID_COEFFS {
        public static double kS = 0.06; // 0.0605       (Vup - Vdown)/2     0.0546
        public static double kV = 0.00016; // 0.0002
        public static double kA = 0.00004; // 0.00006
        public static double kP = 0.0009; // 0.0001
        public static double kI = 0;
        public static double kD = 0; // 0.00001
        public static double kG = 0.027; // (0.088 - 0.033)/2 = 0.0275        (0.0979-0.011)/2,    0.04345   (Vup + Vdown)/2
        // 0.087 - 0.033
        public static double KP_POS = 0.004; // 0.003
        public static double KP_HOLD_POS = 0.007; // 0.008
    }
    @Config
    public static class PADDLE_SHOOT_PID_COEFFS {
        public static double kI = 0;
        public static double kV = 0.000216; // 0.000216 is the calculated value (velocity is 4625)
        public static double kA = 0.00002; // 0.00005
        public static double kP = 0.00018; // 0.0002 for nectar?
        public static double kD = 0.0000;
        public static double KP_POS = 0.0002;
        public static double KP_HOLD_POS = 0;
        public static double kLOAD_POLLEN = 0.137;  // extra constant to account for game objects
        // 0.19?
        public static double kLOAD_NECTAR = 0.35;  // extra constant to account for game objects
    }
    @Config
    public static class PADDLE_FLOWER_PID_COEFFS {
        public static double kI = 0;
        public static double kV = 0.0002; // 0.00035
        public static double kA = 0.00006; // 0.00004
        public static double kP = 0.0008; // 0.001
        public static double kD = 0.0000;
        public static double KP_POS = 0.0018; // 0.0055
        public static double KP_HOLD_POS = 0;
        public static double kLOAD_POLLEN = 0.0;
        public static double kLOAD_NECTAR = 0.0;  // extra constant to account for game objects
    }
    double lastError = 0.0;
    double integral = 0.0;
    double velIntegral = 0;
    public static double pidOutput;
    double lastPIDOutput = 0.0;

    // Battery voltage compensation: only accounts for the battery draining as the match goes on,
    // not the short sag while the paddle is drawing current during a shot.
    // - The live reading is smoothed with a slow filter (VOLT_DRAIN_TAU_S), so a 0.3 s shot sag
    //   barely moves it, but a battery running down over minutes is followed.
    // - Each profile saves that value when it starts (savedVoltage), so the scale stays the same for
    //   the whole shot.
    // - The scale multiplies the whole command: VOLT_NOMINAL / savedVoltage.
    public static boolean VOLT_COMP_ENABLED = true; // false = no compensation (for A/B tests)
    public static double VOLT_DRAIN_TAU_S = 10.0; // filter time constant in seconds
    public static double VOLT_NOMINAL = 12.0;
    // Limits on the scale, so a bad reading can't make a big jump in power
    // (0.8 = a 15 V battery, 1.4 = about 8.6 V)
    public static double VOLT_SCALE_MIN = 0.8;
    public static double VOLT_SCALE_MAX = 1.4;
    double drainVolts = Double.NaN; // slow battery voltage; NaN until the first update
    double voltScale = 1.0; // scale used on the last loop, for telemetry

    // Profile constants
    public static double MAX_VEL = 1200;
    public static double MAX_ACCEL = 800;
    public static double I_MAX = 0.25;

    // Shoot profile constants
    public static double FLOWER_VELOCITY = 300; // deg/sec
    public static double SHOOT_MAX_VELOCITY = 2200; // clamp max velocity
    public static double FLOWER_SHOOT_ACCEL = 1000;
    public static double SHOOT_ACCEL_DIST = 180;
    public static double SHOOT_CRUISE_DIST = 250;
    public static double FLOWER_ACCEL_DIST = 25;
    public static double FLOWER_CRUISE_DIST = 270;
    public static double LOAD_START_RAMP_ANGLE = 10;
    public static double LOAD_RAMP_RANGE = 10;
    double lastShootError = 0.0;
    public static double motorEncoderDir = -1;
    double savedVoltage = 12;

    // Shot start, to keep from shock-loading the chain (shots only, not flower):
    // 1. Settle: once the wind-up is within ANGLE_TOLERANCE_TO_SHOOT, wait until the paddle is moving
    //    slower than SHOOT_SETTLE_VEL (deg/s) before starting the shot, so the shot doesn't reverse the
    //    paddle while it is still swinging backward. SHOOT_SETTLE_TIMEOUT_S makes sure it still shoots.
    // 2. Soft start: for the first SHOOT_SOFT_START_S of the shot, power can only rise along a straight
    //    line from the pre-shot power to full power, instead of jumping in one step. 0 turns it off.
    //    A longer soft start lowers the speed at the end of the acceleration, so re-check shot speed.
    public static double SHOOT_SETTLE_VEL = 100;
    public static double SHOOT_SETTLE_TIMEOUT_S = 0.15;
    public static double SHOOT_SOFT_START_S = 0.05;
    boolean isShotSettling = false; // wind-up has reached the shoot angle and is settling
    ElapsedTime shootSettleTimer = new ElapsedTime();
    double shotStartOutput = 0; // power on the last loop before the shot started

    // Motor current telemetry is sampled at a low rate (see sampleCurrentAmps)
    public static double CURRENT_SAMPLE_MS = 100;
    double lastCurrentAmps = Double.NaN; // NaN until the first sample
    ElapsedTime currentSampleTimer = new ElapsedTime();

    /**
     * converts from degrees to ticks
     * @param degrees degrees paddle has rotated
     * @return ticks motor has moved
     */
    private double degreesToTicks(double degrees) {
        return (degrees * (TICKS_PER_REV * GEAR_RATIO / 360.0));
    }

    /**
     * converts ticks to degrees
     * @param ticks number of ticks motor has moved
     * @return degrees rotated
     */
    private double ticksToDegrees(double ticks) {
//        double degrees = (ticks * 360.0 / (TICKS_PER_REV * GEAR_RATIO));
        double degrees = (ticks * 360.0 / (TICKS_PER_REV)) + paddleZeroPos;
//        if (degrees < 0) {
//            degrees += 360.0;
//        }
        return motorEncoderDir * degrees;
    }

    /**
     * Gets velocity of launcher in deg/sec
     * @param ticksPerSec velocity in ticks/sec
     * @return velocity in deg/sec
     */
    private double ticksPerSecToDegPerSec(double ticksPerSec) {
        return motorEncoderDir * ticksPerSec * 360.0 / TICKS_PER_REV;
    }

    public Paddle(HardwareMap hardwareMap) {
        paddleMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
//        paddleMotor.setDirection(DcMotorEx.Direction.REVERSE);
        paddleMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        paddleMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        paddleZeroPos = -180; // zero position is straight up
    }

    /*
     * Getter functions
     */
    public LAUNCH_STATE getState() { // get state
        return launch_state;
    }
    public double getCurrentAngle() { // get angle
        return ticksToDegrees(paddleMotor.getCurrentPosition());
    }
    public double getCurrentTicks() { // get ticks
        return paddleMotor.getCurrentPosition();
    }
    public double getOutput() { // get power output
        return paddleMotor.getPower();
    }
    public void setSavedVoltage(double volts) {
        savedVoltage = volts;
    }

    /*
     * Toggles paddle states
     */
    public void toggleShoot() {
        shootToggle = true;
    }
    public void spit() {
        launch_state = LAUNCH_STATE.SPIT;
        shootToggle = false;
    }

    /**
     * Starts profile to move back to normal resting position (270 degrees)
     */
    public void toggleNormalRest() {
        double currentAngle = getCurrentAngle();
        targetAngle = currentAngle + (REST_ANGLE - (currentAngle % 360));
        startProfile(currentAngle, savedVoltage);
        launch_state = LAUNCH_STATE.REST;
    }

    /*
     * Toggles paddle velocities
     */
    public void toggleFlowerVelocity() {
        launchType = LAUNCH_TYPE.FLOWER;
        shootRefVel = FLOWER_VELOCITY;
    }
    public void toggleShootVelocity() {
        launchType = LAUNCH_TYPE.SHOOT;
        shootRefVel = Math.min(Math.abs(shootVelocity), SHOOT_MAX_VELOCITY);
    }

    /**
     * Sets shoot velocity
     * @param velocity velocity (calculated in shooter with setShootProfile)
     */
    public void setShootVelocity(double velocity) {
        shootRefVel = Math.min(Math.abs(velocity), SHOOT_MAX_VELOCITY);
    }

    /**
     * At start of match (after a delay), moves from upright position to rest position
     */
    public void deploy() {
        shootRefVel = shootVelocity;
        targetAngle = REST_ANGLE;
        launch_state = LAUNCH_STATE.REST;
        startProfile(getCurrentAngle(), savedVoltage);
    }

    // end of auto profile
    public void startAutoProfile(double currentAngle, double volts) {
        profileStartAngle = currentAngle;
        profileTargetAngle = targetAngle;
        profileDir = Math.signum(targetAngle - currentAngle); // moving forward or backward?
        paddle_motion_timer.reset();
        integral = 0;
        lastError = 0;
        lastTargetAngle = targetAngle;
        savedVoltage = 11;
    }

    /**
     * Starts motion profile for position PID
     * @param currentAngle angle paddle is currently at
     */
    public void startProfile(double currentAngle, double volts) {
        profileStartAngle = currentAngle;
        profileTargetAngle = targetAngle;
        profileDir = Math.signum(targetAngle - currentAngle); // moving forward or backward?
        paddle_motion_timer.reset();
        integral = 0;
        lastError = 0;
        lastTargetAngle = targetAngle;
        savedVoltage = volts;
    }

    /**
     * Starts profile to shoot using velocity PID
     * @param currentAngle angle paddle is currently at
     */
    public void startShootProfile(double currentAngle, double volts) {
        profileStartAngle = currentAngle;
        profileTargetAngle = targetAngle;
        profileDir = Math.signum(targetAngle - currentAngle); // direction of motion
        integral = 0;
        lastShootError = 0;
        lastTargetAngle = targetAngle;
//        shootDist = targetAngle - currentAngle;
        shootDist = 0; // shoot distance travelled
        profileShootVelocity = shootVelocity;
        shootTimer.reset();
        shotStartOutput = lastPIDOutput; // soft start ramps up from the power used just before the shot
    }

    // TODO: FUNCTION TO SEND LAUNCHER TO BOTTOM AT END OF AUTO

    public void updatePaddle2(double elapsedTime, double volts, boolean elevatorIsUp) {
        paddleMotor.setPower(pidOutput);

        double currentAmps = paddleMotor.getCurrent(CurrentUnit.AMPS);
        TelemetryPacket packet = new TelemetryPacket();
//        packet.put("Current Angle (360)", currentAngle % 360);
        packet.put("Current Angle", getCurrentAngle());
        packet.put("Motor current", currentAmps);
        packet.put("PIDOutput", pidOutput);
        packet.put("current velocity", ticksPerSecToDegPerSec(paddleMotor.getVelocity()));
        packet.put("paddle state", launch_state);
//        packet.put("paddle velocity", ticksToDegrees(paddleMotor.getVelocity()));
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /**
     * Update function - uses states to move and shoot using motion profiles
     * @param elapsedTime time since last function call
     * @param volts battery voltage
     * @param elevatorIsUp elevator is above the ground
     */
    public void updatePaddle(double elapsedTime, double volts, boolean elevatorIsUp) {
        if (Shooter.numPollen > 2) {
//            PADDLE_SHOOT_PID_COEFFS.kLOAD_POLLEN = 9;
        }

        // Slow battery voltage (see VOLT_DRAIN_TAU_S). Every profile started below saves this value,
        // not the live reading, so a shot is compensated for battery drain but not for its own sag.
        if (Double.isNaN(drainVolts)) {
            drainVolts = volts;
        }
        drainVolts += (1.0 - Math.exp(-elapsedTime / VOLT_DRAIN_TAU_S)) * (volts - drainVolts);
        volts = drainVolts;

        // Get current angle and velocity (velocity uses low-pass filter to smooth out motion)
        double currentAngle = getCurrentAngle();
        double rawVel = ticksPerSecToDegPerSec(paddleMotor.getVelocity());
        double velAlpha = (LAUNCH_VEL_FILTER_TAU_S > 0) ? 1.0 - Math.exp(-elapsedTime / LAUNCH_VEL_FILTER_TAU_S) : 1.0;
        filteredVel += velAlpha * (rawVel - filteredVel);
        double currentVel = filteredVel;

        // Joystick button pressed to toggle shoot and start position profile
        if (shootToggle) {
            // For flower swings back a little to prevent stalling on balls
            if (launchType == LAUNCH_TYPE.FLOWER) {
                targetAngle = currentAngle - ((currentAngle % 360.0) - FLOWER_POS_ANGLE);
                launch_state = LAUNCH_STATE.POSITION;
                startProfile(currentAngle, volts);
            }
            // For normal shoot, swings back as far as it can
            else {
                targetAngle = currentAngle - (((currentAngle % 360.0) - SHOOT_POS_ANGLE));
                launch_state = LAUNCH_STATE.POSITION;
                startProfile(currentAngle, volts);
            }
            isShotSettling = false;
            shootToggle = false;
        }

        // When elevator is moved up, move paddle down to keep game objects in
        if (elevatorIsUp && elevatorUpReadyForProfile && launch_state == LAUNCH_STATE.REST) {
            launch_state = LAUNCH_STATE.REST_ELEVATOR_UP;
            targetAngle = currentAngle + (REST_UP_ANGLE - (currentAngle % 360));
            startProfile(currentAngle, volts);
            elevatorUpReadyForProfile = false;
        }
        // when elevator is moved down, move back to normal rest state
        else if (!elevatorIsUp) {
            if (launch_state == LAUNCH_STATE.REST_ELEVATOR_UP) {
                toggleNormalRest();
            }
            elevatorUpReadyForProfile = true;
        }

        // Move to a known position at the end of autonomous
        if(launch_state == LAUNCH_STATE.REST_END_AUTO) {
            targetAngle = currentAngle + (REST_END_AUTO_ANGLE - (currentAngle % 360));
            startAutoProfile(currentAngle, volts);
        }

        // Calculate error
        double error = targetAngle - currentAngle;
        pidOutput = 0.0;
        double refVel = 0.0;
        boolean profile_done = false;

        // SPIT state: move in reverse direction
        if (launch_state == LAUNCH_STATE.SPIT) {
            pidOutput = -0.5;
            launch_state = LAUNCH_STATE.REST; // set to rest so that only continues spit when button is held down
        }
        // SHOOT state: start motion profile
        else if (launch_state == LAUNCH_STATE.SHOOT) {
//            double v = shootRefVel;
            double[] sp;

            double accel;
            double refAcc;
            double pid_load = 0; // account for load of game objects
            double pid_I = 0;
            double velError = 0;
            // Flower - rotates up, stops, and then goes backward to prevent overhitting the balls and stop them from falling off rials
            if (launchType == LAUNCH_TYPE.FLOWER) {
                double dist = Math.abs(profileTargetAngle - profileStartAngle);
                sp = Shooter.motion_profile(FLOWER_SHOOT_ACCEL, FLOWER_VELOCITY, dist, shootTimer.seconds());
                refVel = sp[1];
                refAcc = sp[2];
                refAngle = profileStartAngle + profileDir * sp[0];

                // first stage - rotate forward until reach target angle
                if (!secondFlowerStage && (Math.abs(currentAngle - profileTargetAngle) < 10 || shootTimer.seconds() > 2)) {
                    secondFlowerStage = true;
                    targetAngle = currentAngle - ((currentAngle % 360.0) - FLOWER_REVERSE_ANGLE);
                    startProfile(currentAngle, volts);
                    shootTimer.reset();
                }
                // second stage - rotate backward to 0 degrees, run for 2 seconds
                else if (secondFlowerStage && shootTimer.seconds() > 2) {
                    profile_done = true;
                }

                // accounts for game object load (currently not using)
                if (Math.abs(profileTargetAngle - currentAngle) > 50) {
                    pid_load = PADDLE_FLOWER_PID_COEFFS.kLOAD_POLLEN * Shooter.numPollen + PADDLE_FLOWER_PID_COEFFS.kLOAD_NECTAR * Shooter.numNectar;
                }
                velError = refVel - currentVel;

//                // integral term (for flower) NOT USING
//                velIntegral += velError * elapsedTime;
//                double lim = I_MAX / Math.max(PADDLE_FLOWER_PID_COEFFS.kI, 1e-9);
//                velIntegral = Math.max(-lim, Math.min(lim, velIntegral));
//                pid_I = Math.max(-0.3, Math.min(0.3, velIntegral*PADDLE_FLOWER_PID_COEFFS.kI));
            }
            // For shoot uses a distance profile - set acceleration distance to calculate the acceleration
            else {
                shootDist = currentAngle - profileStartAngle; // distance traveled since start
                sp = Shooter.distance_profile(SHOOT_ACCEL_DIST, SHOOT_CRUISE_DIST, shootRefVel, 50, shootDist); // set initial velocity to 50 deg/s

                // predicted angle, velocity, and acceleration
                refAngle = currentAngle; // not part of shoot profile
                refVel = sp[0];
                refAcc = sp[1];
                profile_done = (sp[2] == 1);
                velError = refVel - currentVel;

                // accounts for game objects
                if (shootDist > SHOOT_ACCEL_DIST - 10 && shootDist < SHOOT_ACCEL_DIST + SHOOT_CRUISE_DIST) {
                    double ramp = Math.max(0, Math.min(1, (shootDist - SHOOT_ACCEL_DIST) / 10.0));
                    pid_load = ramp * (PADDLE_SHOOT_PID_COEFFS.kLOAD_POLLEN * Shooter.numPollen + PADDLE_SHOOT_PID_COEFFS.kLOAD_NECTAR * Shooter.numNectar);
                }
            }

            double derivative = (velError - lastShootError) / elapsedTime;
            lastShootError = velError;

            // if profile still running use PID coefficients to get output
            if (!profile_done) {
                if (launchType == LAUNCH_TYPE.FLOWER) {
                    pidOutput = PADDLE_PID_COEFFS.kS * Math.signum(refVel) +
                            PADDLE_FLOWER_PID_COEFFS.kV * refVel +
                            PADDLE_FLOWER_PID_COEFFS.kA * refAcc +
                            PADDLE_FLOWER_PID_COEFFS.kP * velError +
                            PADDLE_FLOWER_PID_COEFFS.kD * derivative +
                            PADDLE_FLOWER_PID_COEFFS.KP_POS * (refAngle - currentAngle) +
                            pid_load;
                } else {
                    pidOutput = PADDLE_PID_COEFFS.kS * Math.signum(refVel) +
                            PADDLE_SHOOT_PID_COEFFS.kV * refVel +
                            PADDLE_SHOOT_PID_COEFFS.kA * refAcc +
                            PADDLE_SHOOT_PID_COEFFS.kP * velError +
                            PADDLE_SHOOT_PID_COEFFS.kD * derivative +
                            PADDLE_SHOOT_PID_COEFFS.KP_POS * (refAngle - currentAngle) +
                            pid_load;
                }
            }
            // once profile is done, let it decelerate on its own and then start rest profile
            else {
                pidOutput = 0;
                secondFlowerStage = false;

                // once paddle has slowed down, change to rest profile
                if (currentVel < 100) {
                    launch_state = LAUNCH_STATE.REST;
                    targetAngle = currentAngle + (REST_ANGLE - (currentAngle % 360));
                    startProfile(currentAngle, volts);
                    elevatorUpReadyForProfile = false;
                }
            }

        }
        // POSITION state: moves backward to a position before shooting
        // REST state: moves to a set position to hold
        else {
            // Motion profile using the distance to travel and MAX_ACCEL and MAX_VEL
            double dist = Math.abs(profileTargetAngle - profileStartAngle);
            double[] profile = Shooter.motion_profile(MAX_ACCEL, MAX_VEL, dist, paddle_motion_timer.seconds());

            // predicted values
            refAngle = profileStartAngle + profileDir * profile[0];
            refVel = profileDir * profile[1];
            double refAcc = profileDir * profile[2];

            // errors
            double velError = refVel - currentVel;
            double posError = refAngle - currentAngle;

            final double I_ZONE = 40;        // only integrate within 40 deg of target
            final double I_MAX_POWER = 0.2;  // integral only contributes max of 0.2 power

            // Only uses integral if the error is large
            if (Math.abs(error) < I_ZONE) {
                integral += error * elapsedTime;
                if (PADDLE_PID_COEFFS.kI != 0) {
                    double lim = I_MAX_POWER / PADDLE_PID_COEFFS.kI;
                    integral = Math.max(-lim, Math.min(lim, integral));
                }
            } else {
                integral = 0;
            }

            // derivative
            double derivative = (velError - lastError) / elapsedTime;
            lastError = velError;

            // for rest state once the position gets close lower KP_POS to reduce oscillation
            double pos_const = PADDLE_PID_COEFFS.KP_POS;
            if ((launch_state == LAUNCH_STATE.REST || launch_state == LAUNCH_STATE.REST_END_AUTO || launch_state == LAUNCH_STATE.REST_ELEVATOR_UP) && posError < ANGLE_TOLERANCE_TO_REST) {
                pos_const = PADDLE_PID_COEFFS.KP_HOLD_POS;
            }

//            if (launch_state == LAUNCH_STATE)
            pidOutput = PADDLE_PID_COEFFS.kS * Math.signum(refVel) +
                    PADDLE_PID_COEFFS.kV * refVel +
                    PADDLE_PID_COEFFS.kA * refAcc +
                    PADDLE_PID_COEFFS.kP * velError +
                    PADDLE_PID_COEFFS.kI * integral +
                    PADDLE_PID_COEFFS.kD * derivative +
                    pos_const * posError;
        }

        // Add gravity coefficient
        pidOutput += PADDLE_PID_COEFFS.kG * Math.sin(Math.toRadians(currentAngle % 360));

        // Accounts for battery drain (scales every term, including gravity and load) and clamps it
        // Uses the slow voltage saved when the current profile started, so it is constant for a shot
        voltScale = 1.0;
        if (VOLT_COMP_ENABLED) {
            voltScale = Math.max(VOLT_SCALE_MIN, 1 - (1 - Math.min(VOLT_SCALE_MAX, VOLT_NOMINAL / savedVoltage))/VOLTAGE_SCALE_FACTOR);
        }
        pidOutput *= voltScale;
        pidOutput = Math.max(-1, Math.min(1, pidOutput));

//        if (SLEW_PID) {
//            pidOutput = Helpers.slew(SLEW_RATE, pidOutput, lastPIDOutput);
//        }

        // Soft start (shots only): cap how fast power can rise at the start of a shot
        if (launch_state == LAUNCH_STATE.SHOOT && launchType == LAUNCH_TYPE.SHOOT && SHOOT_SOFT_START_S > 0) {
            double t = shootTimer.seconds();
            if (t < SHOOT_SOFT_START_S) {
                double cap = shotStartOutput + (1.0 - shotStartOutput) * (t / SHOOT_SOFT_START_S);
                pidOutput = Math.min(pidOutput, cap);
            }
        }
        lastPIDOutput = pidOutput;

        paddleMotor.setPower(pidOutput);

        // Once position profile gets close to correct angle, change to SHOOT state and start profile
        // For shots, also wait for the paddle to settle (see SHOOT_SETTLE_VEL), or for the timeout
        boolean readyToShoot = false;
        if (Math.abs(error) < ANGLE_TOLERANCE_TO_SHOOT && launch_state == LAUNCH_STATE.POSITION) {
            if (launchType == LAUNCH_TYPE.FLOWER) {
                readyToShoot = true;
            }
            else {
                if (!isShotSettling) {
                    isShotSettling = true;
                    shootSettleTimer.reset();
                }
                readyToShoot = Math.abs(currentVel) < SHOOT_SETTLE_VEL
                        || shootSettleTimer.seconds() > SHOOT_SETTLE_TIMEOUT_S;
            }
        }
        if (readyToShoot) {
            if (launchType == LAUNCH_TYPE.FLOWER) {
                targetAngle = targetAngle + FLOWER_ANGLE;
            }
            else {
                targetAngle = targetAngle + (SHOOT_ACCEL_DIST * 2 + SHOOT_CRUISE_DIST);
            }
            launch_state = LAUNCH_STATE.SHOOT;
            isShotSettling = false;
            startShootProfile(currentAngle, volts);
        }
        // Once shoot profile gets starts slowing down, change to REST state and start profile
        // TODO: try different values for refVel < 25
//        else if (shootTimer.seconds() > 2 && shootDist > SHOOT_ACCEL_DIST + SHOOT_CRUISE_DIST) && currentVel < 500 && launch_state == LAUNCH_STATE.SHOOT) {
////        else if (shootTimer.seconds() > 2 && refVel < 15 && launch_state == LAUNCH_STATE.SHOOT) {
//            launch_state = LAUNCH_STATE.REST;
//            targetAngle = currentAngle + (REST_ANGLE - (currentAngle % 360));
//            startProfile(currentAngle);
//            elevatorUpReadyForProfile = false;
//        }

        double currentAmps = sampleCurrentAmps();
        TelemetryPacket packet = new TelemetryPacket();
//        packet.put("Current Angle (360)", currentAngle % 360);
        packet.put("Current Angle", currentAngle);
        packet.put("Target Angle", profileTargetAngle);
        packet.put("Ref Angle", refAngle);
        packet.put("Ref Vel", refVel);
        packet.put("current vel", currentVel);
//        packet.put("Shoot Ref Dist", shootDist);
//        packet.put("Error", error);
        packet.put("Motor current", currentAmps);
        packet.put("PIDOutput", pidOutput);
        packet.put("paddle volt scale", voltScale);
        packet.put("paddle drain volts", drainVolts);
        packet.put("shoot velocity", shootVelocity);
        packet.put("paddle state", launch_state);
        packet.put("profile done", profile_done);
        packet.put("second flower stage", secondFlowerStage);
        packet.put("shoot settling", isShotSettling);
//        packet.put("paddle velocity", ticksToDegrees(paddleMotor.getVelocity()));
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /**
     * Motor current is not part of a bulk read, so every getCurrent() is its own hub transaction.
     * It is only used for telemetry, so sample it every CURRENT_SAMPLE_MS and reuse the last value
     * in between. Set CURRENT_SAMPLE_MS to 0 to read it every loop.
     * @return paddle motor current in amps
     */
    private double sampleCurrentAmps() {
        if (Double.isNaN(lastCurrentAmps) || currentSampleTimer.milliseconds() >= CURRENT_SAMPLE_MS) {
            lastCurrentAmps = paddleMotor.getCurrent(CurrentUnit.AMPS);
            currentSampleTimer.reset();
        }
        return lastCurrentAmps;
    }

    /*
     * shift zero position manually to account for encoder getting off as match progresses
     */
    public void shiftZeroPositionForward() {
        paddleZeroPos += NUDGE_ZERO_AMOUNT;
    }
    public void shiftZeroPositionBackward() {
        paddleZeroPos -= NUDGE_ZERO_AMOUNT;
    }
    public void resetZero() { paddleZeroPos = getCurrentAngle(); }

    // functions for testing, just move paddle forward or stop it
    public void paddleFoward() {
        paddleMotor.setPower(1);
    }

    public void paddleForwardSlow() {
        paddleMotor.setPower(0.25);
    }

    public void rest() {
        paddleMotor.setPower(0);
    }

    /**
     * Move paddle to rest position at the end of autonomous
      */
    public void stowEndAuto() {
        launch_state = LAUNCH_STATE.REST_END_AUTO;
    }

    /**
     * Forces a shoot by skipping to SHOOT state if the position PID doesn't fully complete
     * Changes to SHOOT state and starts profile
     */
    public void forceShoot() {
        double currentAngle = getCurrentAngle();
        launch_state = LAUNCH_STATE.SHOOT;
        targetAngle = currentAngle + ((REST_ANGLE - (currentAngle % 360)) % 360.0 + 360);
        shootToggle = false;
        startShootProfile(currentAngle, savedVoltage);
    }

}
