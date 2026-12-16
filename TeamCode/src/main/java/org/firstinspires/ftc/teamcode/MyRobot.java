package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.Robot;
import com.seattlesolvers.solverslib.command.WaitCommand;

import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.Drive;
import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.planner.PlannerCommands;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Camera;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intakedexer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Hive;

public class MyRobot extends Robot {

	public enum Alliance {
		Red,
		Blue
	}

	private final Intakedexer intake;
	private final Chassis chassis;
	private final Turret turret;
	private final Shooter shooter;
	private final Hood hood;
	private final Arm arm;
	private final Camera camera;

	private final Alliance alliance;
	private final GamepadEx driver;
	private final Follower follower;
	private Launch autoLaunch;
	private boolean autoShoot = false;
	private boolean lastShotFed = false;
	public static double maxAimWaitSeconds = 3.0;
	public static double brakeCloseSeconds = 0.3;

	public MyRobot(Alliance alliance, HardwareMap hardwareMap, GamepadEx driver) {
		this.driver = driver;
		this.alliance = alliance;
		follower = Constants.createFollower(hardwareMap);

		chassis = new Chassis(follower);
		turret = new Turret(hardwareMap);
		shooter = new Shooter(hardwareMap);
		hood = new Hood(hardwareMap);
		arm = new Arm(hardwareMap);

		camera = new Camera(hardwareMap, alliance, () -> turret.getTurretPose(follower.pose()));

		intake = new Intakedexer(hardwareMap);

		setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
	}

	public Intakedexer getIntake() {
		return this.intake;
	}

	public Chassis getChassis(){
		return this.chassis;
	}

	public Arm getArm(){
		return this.arm;
	}

	public Camera getCamera(){
		return this.camera;
	}

	public Follower getFollower() {
		return follower;
	}

	public void initTeleop() {
		Pose start = alliance == Alliance.Red ? new Pose(9.2, 72, 0) : new Pose(134.8, 72, Math.PI);
		chassis.initPose(false, start);
		chassis.setDefaultCommand(new Drive(chassis, alliance, driver));
		Launch launch = new Launch(turret, shooter, hood, camera, chassis, alliance,
				() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.3,
				() -> driver.getButton(GamepadKeys.Button.Y));
		turret.setDefaultCommand(launch);

		new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.3)
				.whileActiveContinuous(intake.intake());

		new Trigger(launch::canFeed).whileActiveContinuous(intake.shoot());

		driver.getGamepadButton(GamepadKeys.Button.A)
				.whenPressed(arm.open())
				.whenReleased(arm.close());

		driver.getGamepadButton(GamepadKeys.Button.B)
				.whileActiveContinuous(intake.outtake());
	}

	public void initAuto(Pose start) {
		chassis.initPose(true, start);
		autoLaunch = new Launch(turret, shooter, hood, camera, chassis, alliance, () -> autoShoot, () -> false);
		turret.setDefaultCommand(autoLaunch);
	}

	/** The commands and conditions that autos made in Overture Planner can use. */
	public PlannerCommands plannerCommands() {
		return new PlannerCommands()
				.numberCommand("shoot", this::shootFor)
				.command("intake", intake::intake)
				.command("outtake", intake::outtake)
				.command("open arm", arm::open)
				.command("close arm", arm::close)
				.command("stop shooter", this::stopAll)
				.condition("hive tipped", () -> camera.getTilt() != Hive.getStartTilt(alliance))
				.condition("last shot fed", this::lastShotFed);
	}

	public Command shootFor(double seconds) {
		long[] times = { 0, 0 };
		return new FunctionalCommand(() -> {
			autoShoot = true;
			times[0] = System.nanoTime();
			times[1] = 0;
		}, () -> {
			boolean feed = autoLaunch.canFeed();
			intake.setShooting(feed);
			if (feed && times[1] == 0)
				times[1] = System.nanoTime();
		}, interrupted -> {
			autoShoot = false;
			intake.setShooting(false);
			lastShotFed = times[1] != 0;
		}, () -> (times[1] != 0 && System.nanoTime() - times[1] > seconds * 1e9)
				|| System.nanoTime() - times[0] > (seconds + maxAimWaitSeconds) * 1e9, intake)
				.andThen(new WaitCommand((long) (brakeCloseSeconds * 1000)));
	}


	public boolean lastShotFed() {
		return lastShotFed;
	}

	public Command stopAll() {
		return new InstantCommand(() -> autoLaunch.stopped = true);
	}

	public void onEnd() {
		chassis.setLastPose();
	}
}