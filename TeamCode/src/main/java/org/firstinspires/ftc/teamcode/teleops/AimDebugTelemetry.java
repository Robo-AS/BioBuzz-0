package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.drive.HeadingHold;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.subs.DriveSubsystem;

/**
 * The ONLY TeleOp telemetry: everything needed to see why auto aim / heading hold tweaks.
 * All counters start at 0 every INIT. "max"/counts are kept for the whole OpMode, so after a
 * tweak you can still read what happened.
 *
 * Normal values:
 *   Loop            > 30 Hz, worst loop < 100 ms
 *   Pinpoint        READY, bad reads 0, status faults 0
 *   Jumps           0  (heading/position changing more in one loop than the robot could move)
 *   Against         0  (robot turning OPPOSITE to the turn power we sent = wrong sign / bad heading)
 *   Config          yaw 1.000, offsets 1.89 / -3.88  (anything else = Pinpoint lost/corrupted settings)
 *   Tilt            pitch/roll about 0° on a flat floor (big = Pinpoint orientation estimate corrupted)
 */
public class AimDebugTelemetry {

    // Thresholds for the counters
    private static final double HEADING_JUMP_DEG = 3.0;     // heading change NOT explained by measured turn speed
    private static final double MAX_SPEED_IN_PER_S = 90.0;  // faster than the robot can drive
    private static final double AGAINST_MIN_TURN = 0.15;    // only judge when we send a real turn power
    private static final double AGAINST_MIN_DEG_S = 30.0;   // ...and the robot is clearly rotating
    private static final int AGAINST_LOOPS = 8;             // ...the wrong way for this many loops in a row
    private static final long SLOW_READ_PERIOD_NS = 1_000_000_000L; // 1 Hz for the extra I2C reads
    private static final int SKIP_LOOPS_AFTER_RESET = 5;

    private final DriveSubsystem drive;
    private final GoBildaPinpointDriver pinpoint; // may be null
    private final int firmware;

    private long lastNs = 0;
    private double worstLoopMs = 0;
    private Pose lastPose = null;
    private int skipLoops = SKIP_LOOPS_AFTER_RESET;

    private int badReadLoops = 0;
    private int faultLoops = 0;
    private String lastFault = "-";
    private int headingJumps = 0;
    private double maxHeadingJumpDeg = 0;
    private int posJumps = 0;
    private double maxPosJumpIn = 0;
    private int againstStreak = 0;
    private int againstEvents = 0;
    private int resets = 0;

    private long lastSlowReadNs = 0;
    private String configText = "-";
    private String tiltText = "-";

    public AimDebugTelemetry(DriveSubsystem drive) {
        this.drive = drive;
        this.pinpoint = drive.localizer().pinpoint();
        int fw = -1;
        try { if (pinpoint != null) fw = pinpoint.getDeviceVersion(); } catch (Exception ignored) { }
        this.firmware = fw;
    }

    /** Call when the pose is reset (Y): the big jump that follows is expected, don't count it. */
    public void onPoseReset() {
        resets++;
        skipLoops = SKIP_LOOPS_AFTER_RESET;
    }

    public void update(Telemetry t, boolean aiming) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;
        if (dt > 0) worstLoopMs = Math.max(worstLoopMs, dt * 1000);

        Pose pose = drive.pose();
        MecanumDrive m = drive.mecanum();
        HeadingHold hold = drive.headingHold();

        // ---- Pinpoint live data (all from the normal per-loop bulk read, no extra I2C) ----
        String status = "NOT FOUND";
        double hVelDeg = 0;
        if (pinpoint != null) {
            GoBildaPinpointDriver.DeviceStatus s = pinpoint.getDeviceStatus();
            status = s.toString();
            if (s == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) badReadLoops++;
            if (s != GoBildaPinpointDriver.DeviceStatus.READY) { faultLoops++; lastFault = status; }
            hVelDeg = Math.toDegrees(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        }

        // ---- Jumps: changes in ONE loop that the robot can't physically make ----
        if (lastPose != null && dt > 0 && skipLoops == 0) {
            double dH = Math.toDegrees(MecanumDrive.angleWrap(pose.heading() - lastPose.heading()));
            double unexplained = Math.abs(dH - hVelDeg * dt); // measured change vs. change predicted from turn speed
            if (unexplained > HEADING_JUMP_DEG) headingJumps++;
            maxHeadingJumpDeg = Math.max(maxHeadingJumpDeg, unexplained);

            double dPos = Math.hypot(pose.x() - lastPose.x(), pose.y() - lastPose.y());
            if (dPos > Math.max(1.0, MAX_SPEED_IN_PER_S * dt)) posJumps++;
            maxPosJumpIn = Math.max(maxPosJumpIn, dPos);
        }
        if (skipLoops > 0) skipLoops--;
        lastPose = pose;

        // ---- Against: we command a turn one way, the robot rotates the other way ----
        double turnCmd = m.lastTurnCommand; // + = CCW
        boolean against = Math.abs(turnCmd) > AGAINST_MIN_TURN
                && Math.abs(hVelDeg) > AGAINST_MIN_DEG_S
                && Math.signum(hVelDeg) != Math.signum(turnCmd);
        againstStreak = against ? againstStreak + 1 : 0;
        if (againstStreak == AGAINST_LOOPS) againstEvents++;

        // ---- 1 Hz extra reads straight from the Pinpoint: its settings + tilt ----
        if (pinpoint != null && now - lastSlowReadNs > SLOW_READ_PERIOD_NS) {
            lastSlowReadNs = now;
            try {
                configText = String.format("yaw %.3f  offs %.2f / %.2f",
                        pinpoint.getYawScalar(),
                        pinpoint.getXOffset(DistanceUnit.INCH),
                        pinpoint.getYOffset(DistanceUnit.INCH));
            } catch (Exception e) { configText = "read failed"; }
            if (firmware >= 3) {
                try {
                    tiltText = String.format("pitch %.1f°  roll %.1f°",
                            pinpoint.getPitch(AngleUnit.DEGREES), pinpoint.getRoll(AngleUnit.DEGREES));
                } catch (Exception e) { tiltText = "read failed"; }
            } else {
                tiltText = "n/a (firmware v" + firmware + ")";
            }
        }

        // ---- Output ----
        double errDeg = Math.toDegrees(MecanumDrive.angleWrap(m.headingToGoal(pose.x(), pose.y()) - pose.heading()));
        int dir = m.committedAimDir();

        t.addLine("=== AUTO AIM DEBUG ===");
        t.addData("Worst loop", "%.0f ms", worstLoopMs);
        t.addData("Aim", "%s  err %+.1f°  out %+.2f  lock %s  %s",
                aiming ? "ON" : "off", errDeg, m.lastAimOutput,
                dir > 0 ? "CCW" : dir < 0 ? "CW" : "-", m.aimedAtGoal ? "AIMED" : "");
        t.addData("Hold", "%s  err %+.1f°  out %+.2f",
                HeadingHold.ENABLED ? "ON" : "off", Math.toDegrees(hold.lastError()), hold.lastTurn());
        t.addData("Turn sent", "%+.2f  (robot turning %+.0f°/s)", turnCmd, hVelDeg);
        t.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        t.addData("Goal", "%.1f, %.1f   target h %.1f°", m.getGoalX(), m.getGoalY(),
                Math.toDegrees(MecanumDrive.angleWrap(m.headingToGoal(pose.x(), pose.y()))));
        t.addData("Pinpoint", "%s  fw v%d  %.0f Hz", status, firmware,
                pinpoint == null ? 0.0 : pinpoint.getFrequency());
        t.addData("Faults", "bad reads %d   not-READY %d (last %s)", badReadLoops, faultLoops, lastFault);
        t.addData("Jumps", "heading %d (max %.1f°)   pos %d (max %.1f in)",
                headingJumps, maxHeadingJumpDeg, posJumps, maxPosJumpIn);
        t.addData("AGAINST", "%d %s", againstEvents, againstStreak >= AGAINST_LOOPS ? "<< NOW" : "");
        t.addData("Config", configText);
        t.addData("Tilt", tiltText);
        t.addData("Wheels", "FL %+.2f FR %+.2f RL %+.2f RR %+.2f",
                m.frontLeft.getPower(), m.frontRight.getPower(), m.rearLeft.getPower(), m.rearRight.getPower());
        t.addData("Resets (Y)", "%d   dir fixes %d", resets, m.directionFixes);
    }
}
