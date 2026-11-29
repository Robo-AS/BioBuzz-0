package org.firstinspires.ftc.teamcode.teleops.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.subs.FollowerSubsystem;

/**
 * PINPOINT TEST MODE — Hand-push localization test for GoBilda Pinpoint / Pedro Pathing.
 *
 * How to test:
 *   1. Put the robot at (X = 0, Y = 0, Heading = 0°).
 *   2. Press INIT -> check that Pinpoint status is "READY".
 *   3. Press START -> motors remain OFF so you can push the robot by hand.
 *   4. Push forward 24 inches  -> verify X reads ~24.0 in.
 *   5. Strafe left 24 inches   -> verify Y reads ~24.0 in.
 *   6. Rotate 90° counter-clockwise -> verify Heading reads ~90.0°.
 */
@TeleOp(name = "📍 Pinpoint Hand-Push Test", group = "Test")
public class PinpointTest extends RobotOpMode {

    private FollowerSubsystem followerSubsystem;
    private Follower follower;

    @Override
    protected void initRobot() {
        followerSubsystem = new FollowerSubsystem(hardwareMap);
        follower = followerSubsystem.follower();

        // Start pose at (0, 0, 0°) for clean manual distance measurement
        followerSubsystem.setPose(new Pose(0, 0, 0));
    }

    @Override
    protected void onStart() {
        // No motor commands -> motors stay OFF for safe hand pushing
    }

    @Override
    protected void addTelemetry() {
        Pose pose = followerSubsystem.pose();

        telemetry.addLine("=== PINPOINT HAND-PUSH TEST ===");
        telemetry.addData("Pedro Mode", follower.mode());
        telemetry.addData("X Position (in)", "%.2f", pose.x());
        telemetry.addData("Y Position (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.2f°", Math.toDegrees(pose.heading()));
        telemetry.addData("Heading (rad)", "%.4f", pose.heading());

        telemetry.addLine("--------------------------------");
        telemetry.addLine("Instructions:");
        telemetry.addLine(" - Push FORWARD 24\" -> X should increase to ~24.0");
        telemetry.addLine(" - Strafe LEFT 24\"    -> Y should increase to ~24.0");
        telemetry.addLine(" - Rotate 90° CCW     -> Heading should read ~90.0°");
    }
}
