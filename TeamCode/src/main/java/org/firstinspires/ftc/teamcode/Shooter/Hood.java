package org.firstinspires.ftc.teamcode.Shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Helpers;

@Config
public class Hood {
    Servo hoodServo;
    double position = 0.5; // position of hood, always kept within HOOD_MIN..HOOD_MAX
    Helpers.OutputCache positionCache = new Helpers.OutputCache(); // skips unchanged servo writes

    // Hood servo range. Every position change is clamped to this, so pressing decrease at the bottom
    // (or increase at the top) doesn't build up a position past the end that the next presses have to undo.
    // Narrow these if the hood hits a mechanical stop before the servo's end of travel.
    public static double HOOD_MIN = 0.0;
    public static double HOOD_MAX = 1.0;

    public Hood(HardwareMap hardwareMap) {
        hoodServo = hardwareMap.get(Servo.class, "hoodServo");
    }

    /**
     * Gets position of servo
     * Returns the commanded position (clipped to the servo range like Servo.setPosition) instead of
     * asking the hub
     * @return position of servo
     */
    public double getPos() {
        return Math.max(0.0, Math.min(1.0, position));
    }

    /**
     * Sets position of servo, clamped to HOOD_MIN and HOOD_MAX
     * @param pos position to set servo to
     */
    public void setPos(double pos) {
        position = Math.max(HOOD_MIN, Math.min(HOOD_MAX, pos));
    }

    /*
     * Presets for hood positions
     */
    public void hoodFlower() { setPos(0.8); }
    public void hoodShootLow() { setPos(0); }
    public void hoodShootHigh() { setPos(0.8); }
    public void hoodShootMidHigh() { setPos(0.3); }
    public void hoodShootMidLow() { setPos(0.5); }

    /*
     * Increment/decrement hood position
     */
    public void incPosition_small() { setPos(position + 0.01); }
    public void decPosition_small() { setPos(position - 0.01); }
    public void incPosition() { setPos(position + 0.1); }
    public void decPosition() { setPos(position - 0.1); }

    /**
     * Updates hood position
     */
    public void updateHood() {
        if (positionCache.shouldWrite(position)) {
            hoodServo.setPosition(position);
        }

        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Hood pos", position);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
