package org.firstinspires.ftc.teamcode.subs;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class BlockerServo extends SubsystemBase {
    private final Servo blocker;
    private double lastPosition = Double.NaN;

    public BlockerServo(HardwareMap hardwareMap) {
        blocker = hardwareMap.get(Servo.class, "servo_blocker");
    }

    private void setPositionCached(double pos) {
        if (pos != lastPosition) {
            blocker.setPosition(pos);
            lastPosition = pos;
        }
    }

    public void blocked() {
        setPositionCached(0.4);
    }

    public void notblocked() {
        setPositionCached(0.1);
    }
}
