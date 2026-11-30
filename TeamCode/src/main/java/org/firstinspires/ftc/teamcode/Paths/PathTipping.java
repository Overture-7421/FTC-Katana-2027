package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Intakedexer;
import org.firstinspires.ftc.teamcode.utils.Hive;

public class PathTipping extends CommandOpMode {
	public static double shootSeconds = 2.0;
	public static double pathTimeoutSeconds = 6.0;

	private Follower follower;
	private MyRobot robot;
	private Chassis chassis;
	private Intakedexer intakedexer;
	private Arm arm;

	private final MyRobot.Alliance alliance;
	private GamepadEx driver;

	public PathTipping(MyRobot.Alliance allianceColor) {
		alliance = allianceColor;
	}

	private PoseFactory poseFactory;
	private Pose start;
	private Pose pose1;
	private Pose pose2;
	private Pose pose3;
	private Pose pose4;
	private Pose point4Control1;
	private Pose point4Control2;
	private Pose pose5;
	private Pose point5Control1;
	private Pose pose6;
	private Pose pose7;
	private Pose pose8;
	private Pose point8Control1;
	private Pose pose9;
	private Pose point9Control1;

	public Path pathOne;
	public Path pathTwo;
	public Path pathThree;
	public Path pathFour;
	public Path pathFive;
	public Path pathSix;
	public Path pathSeven;
	public Path pathEight;
	public Path pathNine;

	@Override
	public void initialize() {
		super.reset();

		driver = new GamepadEx(gamepad1);
		robot = new MyRobot(alliance, hardwareMap, driver);
		follower = robot.getFollower();
		chassis = robot.getChassis();
		arm = robot.getArm();
		intakedexer = robot.getIntake();

		if (alliance == MyRobot.Alliance.Red) {
			poseFactory = PoseFactory.degrees();

		} else if (alliance == MyRobot.Alliance.Blue) {
			poseFactory = PoseFactory.degrees().mirrorAroundPoint(72, 72);

		}

		start = poseFactory.of(23.1198, 8.9707, 180);
		pose1 = poseFactory.of(11.5000, 8.8256, 180);
		pose2 = poseFactory.of(19.5000, 8.8256, 180);
		pose3 = poseFactory.of(11.5000, 8.8256, 180);
		pose4 = poseFactory.of(30.0489, 127.2729, 90);
		point4Control1 = poseFactory.of(32.6519, 44.8082, 0);
		point4Control2 = poseFactory.of(30.4300, 101.8184, 0);
		pose5 = poseFactory.of(47.9130, 127.9531, 90);
		point5Control1 = poseFactory.of(41.6122, 110.6695, 0);
		pose6 = poseFactory.of(48.1107, 119.9423, 90);
		pose7 = poseFactory.of(48.3974, 128.0742, 90);
		pose8 = poseFactory.of(29.6515, 127.5475, 90);
		point8Control1 = poseFactory.of(41.2409, 110.8335, 0);
		pose9 = poseFactory.of(10.5353, 93.7581, -89);
		point9Control1 = poseFactory.of(47.4098, 96.8023, 0);

		pathOne = Paths.line(start, pose1).constant(pose1);
		pathTwo = Paths.line(pose1, pose2).constant(pose2);
		pathThree = Paths.line(pose2, pose3).constant(pose3);
		pathFour = Paths.curve(pose3, point4Control1, point4Control2, pose4).linear(pose3, pose4);
		pathFive = Paths.curve(pose4, point5Control1, pose5).linear(pose4, pose5);
		pathSix = Paths.line(pose5, pose6).constant(pose6);
		pathSeven = Paths.line(pose6, pose7).constant(pose7);
		pathEight = Paths.curve(pose7, point8Control1, pose8).constant(pose8);
		pathNine = Paths.curve(pose8, point9Control1, pose9).linear(pose8, pose9);

		robot.initAuto(start);

		SequentialCommandGroup autoCommand = new SequentialCommandGroup(
				new WaitUntilCommand(this::isStarted),
				robot.shootFor(1.5),
				intakeDuring(
						follow(pathOne, 0.4, 2.0),
						new WaitCommand(1000),
						follow(pathTwo, 0.7, 2.0),
						follow(pathThree, 0.7, 2.0),
						new WaitCommand(1000)),
				follow(pathFour, 1.0),
				new WaitCommand(300),
				new ConditionalCommand(
						new SequentialCommandGroup(
								robot.shootFor(shootSeconds),
								new ConditionalCommand(
										new SequentialCommandGroup(
												arm.open(),
												intakeDuring(
														follow(pathFive, 1.0, 2.0),
														new WaitCommand(500),
														follow(pathSix, 0.4, 2.0),
														follow(pathSeven, 0.4, 2.0),
														new WaitCommand(1000),
														follow(pathEight, 1.0),
														new WaitCommand(300)),
												robot.shootFor(shootSeconds),
												arm.close()),
										new InstantCommand(),
										robot::lastShotFed),
								follow(pathNine, 1.0)),
						new InstantCommand(),
						this::hiveTipped),
				robot.stopAll());

		schedule(autoCommand);
	}

	private boolean hiveTipped() {
		return robot.getCamera().getTilt() != Hive.getStartTilt(alliance);
	}

	private Command follow(Path path, double speed) {
		return follow(path, speed, pathTimeoutSeconds);
	}

	private Command follow(Path path, double speed, double timeoutSeconds) {
		return new FollowPathCommand(follower, path, true, speed).withTimeout((long) (timeoutSeconds * 1000));
	}

	private Command intakeDuring(Command... steps) {
		return new ParallelDeadlineGroup(new SequentialCommandGroup(steps), intakedexer.intake());
	}

	@Override
	public void run() {
		robot.run();
	}

	@Override
	public void end() {
		chassis.setLastPose();
	}
}
