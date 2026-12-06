package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Shooter.Shooter;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.List;

/*
 * Robot class
 *   Holds all mechanisms for the robot (driving is handled by Pedro)
 *   shooter - paddle, hood, and elevator
 *   flower - flower scoring rail and descorer
 *   intake - intake motors
 */

@Config
public class Robot {
    // Mechanisms
    public Intake intake;
    public Shooter shooter;
    public Flower flower;
    public ServoImplEx ledIndicator;

    // Paddle start delay, counted from deploy(): gives the flower servo time to release the
    // spring-loaded flower before the paddle starts moving.
    // goBILDA torque servo: about 0.25 s per 60 deg at the hub's servo voltage (spec is 0.20 s/60 deg at 6 V,
    // slower at lower voltage and against the spring). A quarter turn (90 deg) is about 0.375 s;
    // a 2x safety factor gives 0.75 s. Tunable from FTC Dashboard.
    public static double PADDLE_START_DELAY_SECONDS = 0.75;
    ElapsedTime paddleStartTimer = new ElapsedTime();
    boolean deployed = false; // set by deploy(); the paddle waits for it
    boolean runPaddle = false;

    // Robot pose
    public static Pose robotPose;
    VoltageSensor vs;

    // Battery voltage, used by the paddle and elevator to scale their motor commands by 12 / volts.
    // Each reading is its own hub transaction (it is not part of the bulk read), so it is read every
    // VOLT_PERIOD_S instead of every loop. 0.05 s gives about 6 readings during a 0.3 s paddle shot,
    // so the compensation follows the battery sag. 0 = every loop, 0.5 = the old rate. Tunable from FTC Dashboard.
    public static double VOLT_PERIOD_S = 0.05;
    // Low-pass filter on the reading: 1 = no filter. Only lower it (e.g. 0.5) if "voltsRaw" is noisy.
    public static double VOLT_ALPHA = 1.0;
    // Readings outside this range are ignored and the last good value is kept. This includes the 0.0
    // the SDK returns when a read fails, which would otherwise make 12 / volts infinite (full power).
    static final double V_MIN = 7.0;
    static final double V_MAX = 15.0;
    double volts = 12.0;    // filtered voltage used for compensation; 12 V until the first good reading
    double rawVolts = 12.0; // last raw reading, for telemetry

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime voltTimer = new ElapsedTime();
    ElapsedTime patternTimer = new ElapsedTime();

    // Bulk reads: one hub transaction per hub per loop for all encoder, velocity and digital inputs
    List<LynxModule> hubs;

    // Loop timing, measured from one beginLoop() to the next
    ElapsedTime loopTimer = new ElapsedTime();
    boolean loopStarted = false;
    double loopDtMs = 0;

    Helpers.OutputCache ledCache = new Helpers.OutputCache(); // skips unchanged LED writes

    public Robot(HardwareMap hardwareMap) {
        // MANUAL: the cache is only refreshed after beginLoop() clears it, so every read in a loop
        // uses the same snapshot. beginLoop() must be called once at the top of every loop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        flower = new Flower(hardwareMap);

        ledIndicator = hardwareMap.get(ServoImplEx.class, "led");

        vs = hardwareMap.voltageSensor.iterator().next(); // get battery voltage
        // Read once during init so the first loop never runs on a missing value
        rawVolts = vs.getVoltage();
        if (isValidVolts(rawVolts)) {
            volts = rawVolts;
        }

        timer.reset();
        voltTimer.reset();
    }

    /**
     * Call once at the very top of every OpMode loop, before any hardware read
     * Clears the bulk cache on every hub so this loop gets fresh sensor data, and measures loop time
     */
    public void beginLoop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        loopDtMs = loopStarted ? loopTimer.milliseconds() : 0;
        loopTimer.reset();
        loopStarted = true;
    }

    /**
     * @param v a battery voltage reading
     * @return true if the reading is plausible (rejects 0.0 from a failed read, NaN and infinity)
     */
    private static boolean isValidVolts(double v) {
        return v >= V_MIN && v <= V_MAX;
    }

    /**
     * Reads the battery voltage and updates volts, keeping the last good value if the reading is bad
     */
    private void readVolts() {
        rawVolts = vs.getVoltage();
        if (isValidVolts(rawVolts)) {
            volts += VOLT_ALPHA * (rawVolts - volts);
        }
    }

    /**
     * Sets the LED only when its value changes (and on a periodic refresh)
     * @param position LED servo position (selects the color)
     */
    private void setLed(double position) {
        if (ledCache.shouldWrite(position)) {
            ledIndicator.setPosition(position);
        }
    }

    /**
     * Runs at the start of the match to deploy all mechanisms
     */
    public void deploy() {
        shooter.deploy();
        flower.extendFlowerServo();
        paddleStartTimer.reset(); // the flower servo starts moving now
        deployed = true;
        flower.toggleFlowerDescorer();
    }

    /**
     * Toggles flower mode on and off
     */
    public void toggleFlower() {
        shooter.toggleFlowerMode();
        if (!shooter.isFlowerMode()) {
            shooter.setShootProfile();
        }
    }

    /**
     * Spins paddle and intake in the reverse direction
     */
    public void spitAll() {
        shooter.paddle.spit();
        intake.spit();
    }

    /**
     * Updates and runs all robot mechanisms
     * Paddle mechanism has an initial delay to start
     */
    public void update() {
        // Updates voltage every VOLT_PERIOD_S
        if (voltTimer.seconds() >= VOLT_PERIOD_S) {
            readVolts();
            voltTimer.reset();
        }

        // Blinking lights
        // number yellow blinks - pollen
        // number blue blinks - nectar
        // number red blinks - nectar
        double backgroundColor = 0.1; // off (slightly higher than 0.0 to prevent glitching to white)
        double cycleTime = patternTimer.seconds();
        double timeToBlink = 0.25;
        double timeForPollen = Shooter.numPollen * timeToBlink;
        double timeForNectar = Shooter.numNectar * timeToBlink;
        if (cycleTime <= 1) {
//            ledIndicator.setPwmDisable();
            setLed(backgroundColor);
        }
        else if (cycleTime > 1 && cycleTime <= 1 + timeForPollen && timeForPollen > 0.1) {
            double timeInStage = cycleTime - 1;
            double timeInCurrentStep = timeInStage % timeToBlink;

            if (timeInCurrentStep < timeToBlink / 2.0) {
//                ledIndicator.setPwmEnable();
                setLed(0.333);
            } else {
//                ledIndicator.setPwmDisable();
                setLed(backgroundColor);
            }
        }
        else if (cycleTime > 1 + timeForPollen && cycleTime <= 1.5 + timeForPollen) {
//            ledIndicator.setPwmDisable();
            setLed(backgroundColor);
        }
        else if (cycleTime > 1.5 + timeForPollen && cycleTime <= 1.5 + timeForPollen + timeForNectar && timeForNectar > 0.1) {
            double timeInStage = cycleTime - 1.5 - timeForPollen;
            double timeInCurrentStep = timeInStage % timeToBlink;

            if (timeInCurrentStep < timeToBlink / 2.0) {
                if (HandoffPoseStorage.alliance_color == HandoffPoseStorage.ALLIANCE.BLUE) {
//                    ledIndicator.setPwmEnable();
                    setLed(0.52);
                }
                if (HandoffPoseStorage.alliance_color == HandoffPoseStorage.ALLIANCE.RED) {
//                    ledIndicator.setPwmEnable();
                    setLed(0.28);
                }
            } else {
//                ledIndicator.setPwmDisable();
                setLed(backgroundColor);
            }
        }
//        else if (cycleTime < 2 + timeForPollen + timeForNectar) {
//            ledIndicator.setPosition(0.0);
//        }
        else {
            patternTimer.reset();
        }


        double dt = timer.seconds();
        timer.reset();

        // Delay for paddle to start to give time to flower servo (time-based, counted from deploy())
        if (deployed && !runPaddle && paddleStartTimer.seconds() >= PADDLE_START_DELAY_SECONDS) {
            shooter.paddle.deploy();
            runPaddle = true;
        }

        // Updates intake and shooter
        intake.updateIntake();
        shooter.updateShooter(dt, volts, runPaddle);

        // Telemetry
        TelemetryPacket packet = new TelemetryPacket();

//        packet.put("Paddle LAUNCH_STATE", Shooter.paddle.Paddle_state.toString());
//        packet.put("Paddle power", shoot_power);
//        packet.put("Paddle shoot toggle", PaddleTypeToggle.toString());
//        packet.put("Current Angle", currentAngle);
//        packet.put("Target Angle", targetAngle);
//        packet.put("Error", error);
//        packet.put("PID Output", pidOutput);

//        packet.put("kP", Paddle.PID_COEFFS.kP);
//        packet.put("kI", Paddle.PID_COEFFS.kI);
//        packet.put("kD", Paddle.PID_COEFFS.kD);
        packet.put("Alliance Color", HandoffPoseStorage.alliance_color);
        packet.put("FLOWER MODE", shooter.isFlowerMode());

        // Loop time (measured in beginLoop), to check the control loop rate on FTC Dashboard
        packet.put("loop dt ms", loopDtMs);
        packet.put("loop Hz", loopDtMs > 0 ? 1000.0 / loopDtMs : 0.0);

        // Battery voltage used for compensation, and the last raw reading
        packet.put("volts", volts);
        packet.put("voltsRaw", rawVolts);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
