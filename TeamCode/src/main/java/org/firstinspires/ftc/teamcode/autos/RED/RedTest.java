package org.firstinspires.ftc.teamcode.autos.RED;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.subs.BlockerServo;
import org.firstinspires.ftc.teamcode.subs.FarasSubsystem;
import org.firstinspires.ftc.teamcode.subs.FollowerSubsystem;
import org.firstinspires.ftc.teamcode.subs.HoodServo;
import org.firstinspires.ftc.teamcode.subs.Intake;
import org.firstinspires.ftc.teamcode.subs.IntakeServo;
import org.firstinspires.ftc.teamcode.subs.ShooterSubsystem;

@Autonomous(name = "🔴 Red Test - Full Auto", group = "🔴 Red")
public class RedTest extends RobotOpMode {

    public static double INTAKE_POWER = 0.75;
    public static double DRIVE_SPEED = 1.0;
    public static double LINE_DRIVE_SPEED = 0.90;
    public static double TURN_LINE_SPEED = 0.85;
    public static double SHORT_DRIVE_SPEED = 0.6;
    public static long FLYWHEEL_SPINUP_MS = 1000;
    public static long SHOOT_WAIT_MS = 1200;
    public static double HOOD_POSITION = 0.47;

    private FollowerSubsystem follower;
    private Intake intake;
    private ShooterSubsystem shooter;
    private BlockerServo blocker;
    private IntakeServo intakeServo;
    private FarasSubsystem faras;
    private HoodServo hood;

    private String step = "waiting for START";

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Coordonate oglindite rotațional pentru Red Alliance (141.5 - X, 141.5 - Y, +180 deg)
    private final Pose start = poseFactory.of(52.4189, 10.2153, 270);
    private final Pose point1 = poseFactory.of(12.1917, 12.4542, 180);
    private final Pose point2 = poseFactory.of(45.8965, 118.8456, 90);
    private final Pose point3 = poseFactory.of(57.2218, 121.1942, 90);
    private final Pose point4 = poseFactory.of(46.2071, 125.8076, 90);
    private final Pose point5 = poseFactory.of(23.0915, 47.9663, 180);
    private final Pose point6Start = poseFactory.of(23.0915, 47.9663, 180);
    private final Pose point6 = poseFactory.of(53.7837, 10.2153, 270);
    private final Pose point7 = poseFactory.of(10.4413, 93.8933, 270);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }
    private Command follow(Path path) {
        return follow(path, DRIVE_SPEED);
    }

    private Command follow(Path path, double speed) {
        return new FollowPathCommand(follower, path.with(
                org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed)));
    }

    /** Sequence to shoot elements: set hood -> start flywheel -> WAIT FOR SPINUP -> unblock -> feeder on -> wait -> stop shooter. */
    private Command shootSequence() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> hood.setPosition(HOOD_POSITION), hood),
                new InstantCommand(() -> shooter.setFlywheel(true), shooter),
                new WaitCommand(FLYWHEEL_SPINUP_MS),
                new InstantCommand(blocker::notblocked, blocker),
                new InstantCommand(intakeServo::toB, intakeServo),
                new WaitCommand(500),
                new InstantCommand(() -> shooter.setFeeder(true), shooter),
                new InstantCommand(() -> intake.setPower(1.0), intake),
                new WaitCommand(SHOOT_WAIT_MS),
                new InstantCommand(shooter::stopAll, shooter),
                new InstantCommand(blocker::blocked, blocker),
                new InstantCommand(intakeServo::toA, intakeServo),
                new InstantCommand(intake::stop, intake)
        );
    }

    /** Intake on -> drive path -> wait -> intake off. */
    private Command pickWithIntake(Path path, long dwellMs) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> intake.setPower(INTAKE_POWER), intake),
                new InstantCommand(intakeServo::toB, intakeServo),
                follow(path),
                new WaitCommand(dwellMs),
                new InstantCommand(intake::stop, intake),
                new InstantCommand(intakeServo::toA, intakeServo)
        );
    }

    public Command autoRoutine() {
        return new SequentialCommandGroup(
                new WaitCommand(500),
                // step("0 shoot at start", shootSequence()),
                step("1 path1 pick", follow(path1(), LINE_DRIVE_SPEED)), // pickWithIntake(path1(), 300)
                step("2 path2", follow(path2(), TURN_LINE_SPEED)),
                new WaitCommand(500),
                step("3 path3 + shoot + faras down", new SequentialCommandGroup(
                        follow(path3(), SHORT_DRIVE_SPEED)
                        // , shootSequence(),
                        // new InstantCommand(faras::toggle, faras),
                        // new WaitCommand(500)
                )),
                new WaitCommand(500),
                step("4 path4 + faras up", new SequentialCommandGroup(
                        follow(path4(), SHORT_DRIVE_SPEED)
                        // , new InstantCommand(faras::toggle, faras),
                        // new WaitCommand(500)
                )),
                new WaitCommand(500),
                step("5 path5", follow(path5(), TURN_LINE_SPEED)),
                step("6 path6 + shoot", new SequentialCommandGroup(
                        follow(path6(), TURN_LINE_SPEED)
                        // , shootSequence()
                )),
                new WaitCommand(500),
                step("7 path7 park", follow(path7(), DRIVE_SPEED)),
                step("done", new InstantCommand())
        );
    }

    private Command step(String name, Command command) {
        return new SequentialCommandGroup(new InstantCommand(() -> step = name), command);
    }

    @Override
    protected void initRobot() {
        follower = new FollowerSubsystem(hardwareMap);
        follower.setPose(start);

        intake = new Intake(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        blocker = new BlockerServo(hardwareMap);
        intakeServo = new IntakeServo(hardwareMap);
        faras = new FarasSubsystem(hardwareMap);
        hood = new HoodServo(hardwareMap);

        blocker.blocked();
        follower.periodic();
    }

    @Override
    protected void onStart() {
        schedule(autoRoutine());
    }

    @Override
    protected void addTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Step", step);
        telemetry.addData("Follower busy", follower.follower().isBusy());
        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", pose.heading());
    }
}