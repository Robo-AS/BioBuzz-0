package org.firstinspires.ftc.teamcode.subs;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class HoodServo extends SubsystemBase {

    private final Servo servo;

    // Limitele servo-ului (poți modifica MAX_POS dacă nu vrei să meargă chiar până la 1.0)
    private static final double MIN_POS = 0.0;
    private static final double MAX_POS = 0.5;
    private static final double STEP = 0.1;

    private double currentPosition = MIN_POS;
    private double lastSentPosition = Double.NaN;

    public HoodServo(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "hood");
        sendPosition(currentPosition);
    }

    private void sendPosition(double position) {
        if (position != lastSentPosition) {
            servo.setPosition(position);
            lastSentPosition = position;
        }
    }

    public void increment() {
        currentPosition = Math.min(MAX_POS, currentPosition + STEP);
        sendPosition(currentPosition);
    }

    public void decrement() {
        currentPosition = Math.max(MIN_POS, currentPosition - STEP);
        sendPosition(currentPosition);
    }

    /** Go straight to a position (clipped to MIN_POS..MAX_POS). */
    public void setPosition(double position) {
        currentPosition = Math.max(MIN_POS, Math.min(MAX_POS, position));
        sendPosition(currentPosition);
    }

    public double getPosition() {
        return currentPosition;
    }
}