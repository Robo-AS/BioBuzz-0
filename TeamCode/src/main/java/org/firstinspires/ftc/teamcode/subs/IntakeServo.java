package org.firstinspires.ftc.teamcode.subs;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** The "servo_intake" servo: switches between two positions (found with the Servo Tuner). */
public class IntakeServo extends SubsystemBase {

    public static double POSITION_A = 0.0;
    public static double POSITION_B = 0.2;

    private final Servo servo;
    private boolean atB = false;
    private double lastPosition = Double.NaN;

    public IntakeServo(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "servo_intake");
    }

    private void setPositionCached(double pos) {
        if (pos != lastPosition) {
            servo.setPosition(pos);
            lastPosition = pos;
        }
    }

    public void toA() {
        setPositionCached(POSITION_A);
        atB = false;
    }

    public void toB() {
        setPositionCached(POSITION_B);
        atB = true;
    }

    public void toggle() {
        if (atB) toA(); else toB();
    }

    public boolean isAtB() {
        return atB;
    }

    // ---------------- Commands ----------------

    public Command toACommand() {
        return new InstantCommand(this::toA, this);
    }

    public Command toBCommand() {
        return new InstantCommand(this::toB, this);
    }

    public Command toggleCommand() {
        return new InstantCommand(this::toggle, this);
    }
}
