package org.firstinspires.ftc.teamcode.Shooter;

//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Helpers;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

@Config
public class Elevator {
    DcMotorEx elevatorMotor;
    TouchSensor elevatorSwitch;
    public static boolean elevatorisUp = false;
    final double MAX_POWER_UP = 0.7;
    final double MAX_POWER_DOWN = -0.08;
    public static double FLOWER_HEIGHT = 10.4; // 9.2 in reality
    static boolean SLEW_PID = true;
    static double SLEW_RATE = 0.1;
    public static double MAX_HEIGHT = 9.2; // inches
    double DIST_TOLERANCE = 0.7;
    public static double VEL_TOLERANCE = 0.01;
    final double NUM_TEETH = 10;
    final double TICKS_PER_REV = 537.7; // 1607 * 10 * 8 / (25.4 * 9.875) * 0.9;
    // 538.8
    final double GEAR_DIAMETER = 1.158;
    enum STATE {
        BOTTOM, // goes to bottom
        TOP, // goes to max height
        FLOWER, // goes to flower height
        GO_TO_POS, // goes to an inputted height
        MANUAL, // manual movement using joystick
        STOP, // stops motor
        HOLD_POS, // holds elevator at a constant height
        CREEP}; // creeps downward slowly
    STATE elevatorState = STATE.STOP;
    STATE last_state = STATE.STOP;
    double target_height = 0;

    // PID values
    double integral = 0.0;
    double lastError;
    double lastPower = 0.0;
    double lastPIDOutput = 0.0;
    double holdPos = 0.0;

    // Profile values
    double profileStartPos = 0;
    double profileTarget = 0;
    double profileDir = 1;
    double refPos = 0;
    double refVel = 0;
    double profileDist = 0;
    public static double ELEVATOR_VEL_FILTER_ALPHA = 0.3;
    double filteredVel = 0;
    ElapsedTime elevator_motion_timer = new ElapsedTime();
    public static double elevatorPidOutput = 0;
    double lastPosition = 0;

    // Hardware state remembered between calls, so the loop doesn't have to ask the hub again
    // Encoder zero is kept in software: while the bottom switch is active, zeroOffsetTicks follows the
    // raw encoder count, so the zeroed position reads exactly 0 (replaces a STOP_AND_RESET_ENCODER every loop)
    int zeroOffsetTicks = 0; // the constructor resets the hub encoder, so raw ticks start at 0
    boolean bottomPressed = false; // bottom switch state read in the last updateElevator
    double commandedPower = 0; // last power sent to elevatorMotor (the constructor's reset leaves it at 0)

    // TUNING COEFFICIENTS
    public static double CREEP_POW = 0.01;
    public static double CREEP_HEIGHT = 3.4;
    public static double MAX_VEL = 20;
    public static double MAX_ACCEL = 18;
    @Config
    public static class ELEVATOR_PID_COEFFS {
        public static double kP = 0.023;
        public static double kP_DOWN = 0.01;
        public static double kD_DOWN = 0.0;
        public static double kI = 0;
        public static double kD = 0.003;
        public static double kV = 0.052;
        public static double kA = 0.005;
        public static double kG = 0.1205; // .1628
        public static double kS = 0.2065; // 0.1667
        public static double KP_POS = 0.12; // small correction kP for pose error
        public static double kV_DOWN = 0;
    }

    // Rubber bands
    public static double BAND_REST_LEN = 4.375;   // in, unstretched
    public static double BAND_PRE_LEN = 4.375;   // in, length at elevator bottom
    public static double BAND_RATIO = 1.0;   // band stretch per inch of lift (BAND_RATIO = (L_top − L_bottom) / getPos())
    public static double K_BAND = 0.0293;
    public static double DIST_SCALE = 1.1318;
    public static double DIST_QUAD = -0.0117;

    /*
     * Functions for rubber band calculations
     */
    private double bandShape(double lambda) {
        if (lambda <= 1.0) return 0.0;               // slack
        return lambda - 1.0 / (lambda * lambda);
    }

    private double bandFeedforward(double pos) {
        double lam0 = BAND_PRE_LEN / BAND_REST_LEN;
        double lam  = (BAND_PRE_LEN + BAND_RATIO * pos) / BAND_REST_LEN;
        return K_BAND * (bandShape(lam) - bandShape(lam0));
    }

    /**
     * Gets raw height without accounting for rubber bands
     * @param ticks number of ticks motor has moved
     * @return raw height in inches
     */
    private double rawDist(double ticks) {
        double distPerRevInch = (NUM_TEETH * 8) / 25.4;
        return ticks * (distPerRevInch / TICKS_PER_REV);
    }

    /**
     * Gets height, accounting for rubber bands
     * @param ticks number of ticks motor has moved
     * @return height in inches
     */
    private double ticksToDistInches(double ticks) {
        double raw = rawDist(ticks);
        return raw * (DIST_SCALE + DIST_QUAD * raw);
    }

    /**
     * Gets velocity of elevator, accounting for rubber bands
     * @param ticksPerSec velocity
     * @param ticks number of ticks motor has moved
     * @return velocity of elevator in inch/sec
     */
    private double ticksToVel(double ticksPerSec, double ticks) {
        // derivative of the position correction
        return rawDist(ticksPerSec) * (DIST_SCALE + 2 * DIST_QUAD * rawDist(ticks));
    }

    public Elevator(HardwareMap hardwareMap) {
        elevatorSwitch = hardwareMap.get(TouchSensor.class, "elevatorLimit");
        elevatorMotor = hardwareMap.get(DcMotorEx.class, "elevatorMotor");
        elevatorMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        elevatorMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
//        elevatorMotor.setDirection(DcMotor.Direction.REVERSE);
    }

    public void resetElevatorTimer() {
        elevator_motion_timer.reset();
    }

    /**
     * Sets hold state, where elevator holds current position
     */
    private void setHoldState() {
        setHoldState(ticksToDistInches(zeroedTicks()));
    }

    /**
     * Sets hold state at a position already read this loop
     * @param posInches position to hold, in inches
     */
    private void setHoldState(double posInches) {
        elevatorState = STATE.HOLD_POS;
        holdPos = posInches;
    }

    /**
     * @return encoder ticks relative to the software zero (the last time the bottom switch was active)
     */
    private int zeroedTicks() {
        return elevatorMotor.getCurrentPosition() - zeroOffsetTicks;
    }

    /**
     * Sets motor power and remembers it, so the power can be checked without asking the hub
     * @param power power to set
     */
    private void setElevatorPower(double power) {
        elevatorMotor.setPower(power);
        commandedPower = power;
    }

    /**
     * Reads the switch from the hub. Use bottomSwitchPressed() inside the loop instead.
     * @return true if bottom switch is pressed
     */
    public boolean hitBottom() {
        return elevatorSwitch.isPressed();
    }

    /**
     * @return true if bottom switch was pressed when updateElevator last read it (no hub read)
     */
    public boolean bottomSwitchPressed() {
        return bottomPressed;
    }

    /**
     * @return true if elevator is up
     */
    public boolean elevatorIsUp() {
        return elevatorisUp;
    }

    /**
     * Checks if elevator is moving down
     * Uses the last commanded power instead of reading it back from the hub
     * @return true if elevator power is below 0.05
     */
    public boolean movingDown() {
        return (commandedPower < 0.05);
    }

    /*
     * Toggles different states
     */
    public void toggleTopPos() {
        elevatorState = STATE.TOP;
    }
    public void toggleBottomPos() {
        elevatorState = STATE.BOTTOM;
    }
    public void toggleFlowerPos() {
        elevatorState = STATE.FLOWER;
    }
    public void goToPos(double h) {
        target_height = h;
        elevatorState = STATE.GO_TO_POS;
    }

    /**
     * Manual state upwards motion, clamps power using slew function
     * @param value inputted power value
     */
    public void manualUp(double value) {
        elevatorState = STATE.MANUAL;
        double throttle = Math.pow(value, 1.5); // throttle curve
        double targetPower = 0.1 + throttle;
        double power = Helpers.slew(0.4, targetPower, lastPower);
        setElevatorPower(Math.clamp(power, 0, MAX_POWER_UP));
        lastPower = power;

//        if (ticksToDistInches(elevatorMotor.getCurrentPosition()) >= MAX_HEIGHT) {
//            setHoldState();
//        }
    }

    /**
     * Manual state downwards motion, clamps power using slew function
     * @param value inputted power value
     */
    public void manualDown(double value) {
        if (ticksToDistInches(zeroedTicks()) > CREEP_HEIGHT) {
            elevatorState = STATE.MANUAL;
            double throttle = Math.pow(value, 3); // throttle curve
            double targetPower = 0.01 - throttle * 0.06; // want between 0.01 and -0.1 power
            double power = Helpers.slew(0.4, targetPower, lastPower);
            setElevatorPower(-Math.clamp(power, MAX_POWER_DOWN, 0.01));
            lastPower = power;
        }
        else {
            elevatorState = STATE.CREEP;
        }

//        if (ticksToDistInches(elevatorMotor.getCurrentPosition()) <= DIST_TOLERANCE) {
//            elevatorState = STATE.STOP;
//        }
    }

    /**
     * changes from manual to hold states
     * redundant? might remove
     */
    public void rest() {
        if (elevatorState == STATE.MANUAL) {
            setHoldState();
        }
    }

//    public void runElevator2(double elapsedTime, double volts) {
//        elevatorMotor.setPower(elevatorPidOutput);
//
//        TelemetryPacket packet = new TelemetryPacket();
//
//        packet.put("Switch pressed", hitBottom());
//        packet.put("Elevator ticks", elevatorMotor.getCurrentPosition());
//
//        FtcDashboard.getInstance().sendTelemetryPacket(packet);
//    }

    /**
     * Update function - uses states to move to different positions using motion profiles
     * @param elapsedTime time since last function call
     * @param volts battery voltage
    */
    public void updateElevator(double elapsedTime, double volts) {
        // Read each sensor once per loop (encoder and velocity come from the bulk cache)
        int rawTicks = elevatorMotor.getCurrentPosition();
        double rawTicksPerSec = elevatorMotor.getVelocity();

        // Current position and velocity with a low-pass filter
        // Uses the zero from the previous loop, as it is read before this loop's bottom-switch check
        int ticksBeforeZero = rawTicks - zeroOffsetTicks;
        double currentPos = ticksToDistInches(ticksBeforeZero);
        double rawVel = ticksToVel(rawTicksPerSec, ticksBeforeZero);
        filteredVel += ELEVATOR_VEL_FILTER_ALPHA * (rawVel - filteredVel);
        double currentVel = filteredVel;

        double pidOutput = 0.0;
        double error = 0.0;

        // When elevator hits the bottom switch encoder is zeroed
        // Done in software: the zero follows the raw count while the switch is active, so the position
        // below reads exactly 0 on every loop the switch is active, without sending a mode change to the hub
        bottomPressed = elevatorSwitch.isPressed();
        if (bottomPressed) {
            zeroOffsetTicks = rawTicks;
        }
        int ticks = rawTicks - zeroOffsetTicks; // position after the zero check, 0 while the switch is active
        double posAfterZero = ticksToDistInches(ticks);

        // If elevator goes above max height during top PID set to hold state (manual motion overrides this)
        if ((posAfterZero >= MAX_HEIGHT) && (elevatorState == STATE.TOP)) {
            setHoldState(posAfterZero);
        }

        // if elevator position is higher than 0.5 inches, elevator is above the ground
        if (posAfterZero >= 0.5) {
            elevatorisUp = true;
        } else {
            elevatorisUp = false;
        }

        // If change state, start motion profile
        if (elevatorState != last_state) {
            // Sets target height
            if (elevatorState == STATE.GO_TO_POS) {
                profileTarget = target_height;
            } else if (elevatorState == STATE.BOTTOM) {
                profileTarget = CREEP_HEIGHT;
            } else if (elevatorState == STATE.FLOWER) {
                profileTarget = FLOWER_HEIGHT;
            } else if (elevatorState == STATE.TOP) {
                profileTarget = MAX_HEIGHT;
            }

            // starts profile
            profileStartPos = currentPos;
            profileDist = Math.abs(profileTarget - profileStartPos);
            profileDir = Math.signum(profileTarget - profileStartPos);
            elevator_motion_timer.reset();
            integral = 0;
            lastError = 0;
            last_state = elevatorState;
        }

        if (elevatorState == STATE.STOP) { // cuts power
            setElevatorPower(0);
        } else if (elevatorState == STATE.CREEP) { // creeps downward
            setElevatorPower(CREEP_POW);
        } else if (elevatorState != STATE.MANUAL) {
            // For hold position use a basic PID
            if (elevatorState == STATE.HOLD_POS) {
                error = holdPos - currentPos;

                integral += error * elapsedTime;
                double derivative = (error - lastError) / elapsedTime;
                lastError = error;

                pidOutput = ELEVATOR_PID_COEFFS.kP * error +
                        ELEVATOR_PID_COEFFS.kI * integral +
                        ELEVATOR_PID_COEFFS.kD * derivative;

                // gravity and rubber bands
                pidOutput += ELEVATOR_PID_COEFFS.kG + bandFeedforward(holdPos);
            }
            // For moving to flower or top position, use a motion profile
            else if (elevatorState == STATE.FLOWER || elevatorState == STATE.TOP || elevatorState == STATE.GO_TO_POS) {
                //            if (elevatorState == STATE.BOTTOM) {
                //                error = 0 - currentPos;
                //            } else if (elevatorState == STATE.TOP) {
                //                error = MAX_HEIGHT - currentPos;
                //            } else if (elevatorState == STATE.FLOWER) {
                //                error = FLOWER_HEIGHT - currentPos;
                //            } else {
                //                error = holdPos - currentPos;
                //            }

                double[] profile = Shooter.motion_profile(MAX_ACCEL, MAX_VEL, profileDist, elevator_motion_timer.seconds());

                // predicted values for position, velocity, and acceleration
                refPos = profileStartPos + profileDir * profile[0];
                refVel = profileDir * profile[1];
                double refAcc = profileDir * profile[2];

                // error
                double velError = refVel - currentVel;
                double posError = refPos - currentPos;

                error = profileTarget - currentPos;

                // velocity PID integral and derivative
                integral += velError * elapsedTime;
                double derivative = (velError - lastError) / elapsedTime;
                lastError = velError;

                // TODO: test for when moving down slightly from top position to flower
                // might delete this part now that there is a separate PID for bottom state
                double kV_val = ELEVATOR_PID_COEFFS.kV;
                double kS_val = ELEVATOR_PID_COEFFS.kS;
                double kP_val = ELEVATOR_PID_COEFFS.kP;
                if (refVel < 0) {
                    kS_val = 0.02 * kS_val;
                    kP_val = ELEVATOR_PID_COEFFS.kP_DOWN;
                }

                pidOutput = kS_val * Math.signum(refVel) +
                        kV_val * refVel +
                        ELEVATOR_PID_COEFFS.kA * refAcc +
                        kP_val * velError +
                        ELEVATOR_PID_COEFFS.kI * integral +
                        ELEVATOR_PID_COEFFS.kD * derivative +
                        ELEVATOR_PID_COEFFS.KP_POS * posError;

//                if (Math.abs(velError) < VEL_TOLERANCE && elevatorState == STATE.TOP) {
//                    setHoldState();
//                }
//                if (Math.abs(velError) < VEL_TOLERANCE && elevatorState == STATE.BOTTOM) {
//                    elevatorState = STATE.STOP; // don't hold position, just stop motor
//                }

                double ffPos = (elevatorState == STATE.HOLD_POS) ? holdPos : refPos;
                pidOutput += ELEVATOR_PID_COEFFS.kG + bandFeedforward(ffPos);
            }
            // For moving to bottom position, move down at set speed until hit position to creep downward
            else if (elevatorState == STATE.BOTTOM) {
                // Use PD with kS
                pidOutput = -0.05 * ELEVATOR_PID_COEFFS.kS +
                        ELEVATOR_PID_COEFFS.kP_DOWN * (profileTarget - currentPos) +
                        ELEVATOR_PID_COEFFS.kD_DOWN * (currentPos - lastPosition) / elapsedTime;
            }

            lastPosition = currentPos;

            // Account for batter voltage and clamp output
            pidOutput *= 12.0 / volts;
            pidOutput = Math.max(-1, Math.min(1, pidOutput));

            lastPIDOutput = pidOutput;

            setElevatorPower(pidOutput);
        }

        // For manual movement, change to creep state regardless of velocity
        if (posAfterZero < CREEP_HEIGHT && currentVel < 0 && elevatorState == STATE.MANUAL) {
            elevatorState = STATE.CREEP;
        }

        // For manual, hold_pos, or bottom states switch to creep state when hits creep height and velocity is not too fast
        if (ticksToDistInches(ticks - CREEP_HEIGHT) < DIST_TOLERANCE && (currentVel < 0.0) && (elevatorState == STATE.MANUAL || elevatorState == STATE.BOTTOM || elevatorState == STATE.HOLD_POS)) {
            elevatorState = STATE.CREEP; // creep down
        }

        // once almost to the bottom and velocity is low stop motor
        if (posAfterZero < DIST_TOLERANCE && (currentVel < 0.0 && currentVel > -2.0) && (elevatorState == STATE.MANUAL || elevatorState == STATE.CREEP || elevatorState == STATE.HOLD_POS)) {
            elevatorState = STATE.STOP; // don't hold position, just stop motor
        }

        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Switch pressed", bottomPressed);
        packet.put("Elevator State", elevatorState.toString());
//        packet.put("Elevator ticks", ticks);
        packet.put("Elevator Current position", currentPos);
        packet.put("Elevator Reference position", refPos);
//        packet.put("Elevator Reference velocity", refVel);
//        packet.put("Elevator current velocity", currentVel);
//        packet.put("Error", error);
        packet.put("Elevator Motor Power", commandedPower);
        packet.put("Target position", profileTarget);

//        packet.put("Slew PID On", SLEW_PID);
//        packet.put("Slew rate", SLEW_RATE);
//
//        packet.put("kP", ELEVATOR_PID_COEFFS.kP);
//        packet.put("kI", ELEVATOR_PID_COEFFS.kI);
//        packet.put("kD", ELEVATOR_PID_COEFFS.kD);
//        packet.put("kF", ELEVATOR_PID_COEFFS.kG);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

}