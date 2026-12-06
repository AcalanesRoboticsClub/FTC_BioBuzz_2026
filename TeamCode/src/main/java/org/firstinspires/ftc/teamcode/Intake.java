package org.firstinspires.ftc.teamcode;

//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Shooter.Elevator;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

@Config
public class Intake {
    DcMotor intakeMotor;
//    boolean intakeToggle = false;
    boolean overrideIntake = false;
    enum STATE {REST, INTAKE, FORCE_INTAKE, SPIT};
    STATE intakeToggle = STATE.REST;
    Helpers.OutputCache powerCache = new Helpers.OutputCache(); // skips unchanged power writes

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
//        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
    }

    public void toggle() {
        if (intakeToggle == STATE.REST) {
            intakeToggle = STATE.INTAKE;
        }
        else if (Elevator.elevatorisUp && (intakeToggle == STATE.REST || intakeToggle == STATE.INTAKE)) {
            intakeToggle = STATE.FORCE_INTAKE;
        }
        else {
            intakeToggle = STATE.REST;
        }
    }

    public void updateIntake() {
        if (intakeToggle == STATE.SPIT) {
            setIntakePower(-1);
            intakeToggle = STATE.REST;
        }
        else if (Elevator.elevatorisUp && intakeToggle != STATE.FORCE_INTAKE) {
            setIntakePower(0);
        }
        else if (intakeToggle == STATE.INTAKE || intakeToggle == STATE.FORCE_INTAKE) {
            setIntakePower(1);
        }
        else {
            setIntakePower(0);
        }
    }

    /**
     * Sends intake power only when it changes (and on a periodic refresh)
     * @param power power to set
     */
    private void setIntakePower(double power) {
        if (powerCache.shouldWrite(power)) {
            intakeMotor.setPower(power);
        }
    }

    public void overrideIntake() {
        if (intakeToggle == STATE.FORCE_INTAKE) {
            intakeToggle = STATE.INTAKE;
        }
        else {
            intakeToggle = STATE.FORCE_INTAKE;
        }
    }

    public void spit() {
        intakeToggle = STATE.SPIT;
    }

    public void rest() {
        intakeToggle = STATE.REST;
    }

}
