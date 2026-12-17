package org.firstinspires.ftc.teamcode.subs;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Owns the Pedro Follower: localization (Pinpoint) in every OpMode, path following in Auto.
 * The pose is read ONCE per loop in periodic() and cached, so every command sees the same pose.
 */
public class FollowerSubsystem extends SubsystemBase {

    private final Follower follower;
    private Pose pose;
    private final GoBildaPinpointDriver pinpoint; // same device Pedro uses; null if not configured

    public FollowerSubsystem(HardwareMap hardwareMap) {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class,
                org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig.name.get());
        // Pedro already sent offsets / pod type / directions and recalibrated the IMU.
        // The heading scale is never sent by Pedro, so reset it too: fully fresh start.
        if (pinpoint != null) pinpoint.setYawScalar(1.0);
        pose = follower.pose();
    }

    @Override
    public void periodic() {
        follower.update();
        pose = follower.pose();
    }

    public void setPose(Pose newPose) {
        follower.setPose(newPose);
        pose = follower.pose(); // commands running this loop already see the new pose
    }

    public Pose pose() {
        return pose;
    }

    public GoBildaPinpointDriver pinpoint() {
        return pinpoint;
    }

    /** Re-send EVERY Pinpoint setting (offsets, pod type, directions, heading scale = 1.0). */
    public void configurePinpoint() {
        if (pinpoint == null) return;
        PinpointConfig c = org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig;
        pinpoint.setOffsets(c.xPodOffset.get(), c.yPodOffset.get(), c.offsetUnits.get());
        if (c.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(c.ticksPerUnit.get().getAsDouble(), c.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(c.podType.get());
        }
        pinpoint.setEncoderDirections(c.xPodDirection.get(), c.yPodDirection.get());
        pinpoint.setYawScalar(1.0);
    }

    public Follower follower() {
        return follower;
    }
}
