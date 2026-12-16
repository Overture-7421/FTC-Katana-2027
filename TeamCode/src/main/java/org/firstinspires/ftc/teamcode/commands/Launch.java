package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.seattlesolvers.solverslib.command.CommandBase;

import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.teamcode.MyRobot.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.Camera;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Hive;
import org.firstinspires.ftc.teamcode.utils.LaunchConstants;
import org.firstinspires.ftc.teamcode.utils.TargetingWhileMoving;

@Configurable
public class Launch extends CommandBase {
	public static boolean keepShooterOn = true;
	public static boolean shootOnTheMove = true;
	public static boolean useManual = false;
	public static double manualSpeed = 0.0;
	public static double manualHood = 0.0;
	public static double maxFeedErrorDeg = 5.0;
	public static double maxApproachAngleDeg = 80.0;
	public static double maxTrimSpeed = 10.0;
	public static double maxTrimOmega = 0.5;
	public static boolean correctPose = true;
	public static double poseCorrectionTime = 0.5;
	public static double minPoseCorrectionIn = 1.0;
	public static double maxTurretRateDeg = 30.0;
	public static int calmLoopsToFix = 5;
	public static double startHoldSec = 1.0;
	public static double sweepRateDeg = 60.0;

	private final Turret turret;
	private final Shooter shooter;
	private final Hood hood;
	private final Camera camera;
	private final Follower follower;
	private final Alliance alliance;
	private final BooleanSupplier shootRequested;
	private final BooleanSupplier searchRequested;
	private final TelemetryManager telemetry = PanelsTelemetry.INSTANCE.getTelemetry();

	public boolean stopped = false;
	private boolean feeding = false;
	private Pose lastRead;
	private double lastTurretAngle = 0.0;
	private long lastTime = 0;
	private int calmLoops = 0;
	private boolean facingOpening = false;
	private long steadySince = 0;
	private long startTime = 0;
	private int sweepDirection = 1;
	private boolean wasSearching = false;

	public Launch(Turret turret, Shooter shooter, Hood hood, Camera camera, Chassis chassis, Alliance alliance,
			BooleanSupplier shootRequested, BooleanSupplier searchRequested) {
		this.turret = turret;
		this.shooter = shooter;
		this.hood = hood;
		this.camera = camera;
		this.follower = chassis.getFollower();
		this.alliance = alliance;
		this.shootRequested = shootRequested;
		this.searchRequested = searchRequested;
		addRequirements(turret, shooter, hood);
	}

	@Override
	public void initialize() {
		startTime = System.nanoTime();
	}

	@Override
	public void execute() {
		long now = System.nanoTime();
		double dt = lastTime == 0 ? 0.0 : (now - lastTime) / 1e9;
		lastTime = now;

		Pose robot = readPose();
		Velocity velocity = follower.velocity();
		Pose turretPose = turret.getTurretPose(robot);
		double vx = velocity.vx - velocity.omega * (turretPose.y() - robot.y());
		double vy = velocity.vy + velocity.omega * (turretPose.x() - robot.x());

		Pose target = getTarget();
		facingOpening = isInFrontOfOpening(turretPose, target);
		if (shootOnTheMove)
			target = TargetingWhileMoving.getMovingTarget(target, turretPose, vx, vy);
		double dx = target.x() - turretPose.x();
		double dy = target.y() - turretPose.y();
		double distance = Math.hypot(dx, dy);

		boolean searching = searchRequested.getAsBoolean();
		boolean holding = now - startTime < startHoldSec * 1e9 || (searching && camera.hasTags());
		boolean shooting = shootRequested.getAsBoolean() && !searching && !holding;

		if (holding || stopped) {
			turret.setTargetAngle(turret.getAngle());
		} else if (searching) {
			sweepTurret(dt);
		} else {
			turret.aimAtFieldPosition(robot, target);
			turret.setAimRate((dy * vx - dx * vy) / Math.max(dx * dx + dy * dy, 1e-6) - velocity.omega);
		}
		wasSearching = searching && !holding;

		setShooterAndHood(distance, shooting);
		updatePoseFromCamera(robot, velocity, dt);
		feeding = shooting && (feeding || isReady());

		telemetry.addData("Launch Distance", distance);
		telemetry.addData("Launch Ready", isReady());
	}

	private Pose readPose() {
		Pose read = follower.pose();
		boolean jumped = lastRead != null && Math.hypot(read.x() - lastRead.x(), read.y() - lastRead.y()) > 20;
		Pose robot = jumped ? lastRead : read;
		lastRead = read;
		return robot;
	}

	private Pose getTarget() {
		Pose cell = Hive.getTarget(alliance, camera.getTilt());
		return new Pose(cell.x() + camera.getTrimX(), cell.y() + camera.getTrimY());
	}

	private boolean isInFrontOfOpening(Pose turretPose, Pose target) {
		double outward = camera.getTilt() == Hive.Tilt.AudienceUp ? target.y() - turretPose.y()
				: turretPose.y() - target.y();
		double approach = Math.toDegrees(Math.atan2(Math.abs(turretPose.x() - target.x()), outward));
		return approach < maxApproachAngleDeg;
	}

	private void sweepTurret(double dt) {
		double sweep = wasSearching ? turret.getTargetAngle() : turret.getAngle();
		if (sweep > Turret.forwardLimitDeg - 5)
			sweepDirection = -1;
		if (sweep < Turret.reverseLimitDeg + 5)
			sweepDirection = 1;
		turret.setTargetAngle(sweep + sweepDirection * sweepRateDeg * dt);
		turret.setAimRate(Math.toRadians(sweepDirection * sweepRateDeg));
	}

	private void setShooterAndHood(double distance, boolean shooting) {
		double speed = useManual ? manualSpeed : LaunchConstants.DistanceToShooter.get(distance);
		shooter.setSpeed(!stopped && (keepShooterOn || shooting) ? speed : 0);
		hood.setPosition(useManual ? manualHood : LaunchConstants.DistanceToHood.get(distance));
	}

	private void updatePoseFromCamera(Pose robot, Velocity velocity, double dt) {
		double turretRate = dt == 0 ? 0.0 : (turret.getAngle() - lastTurretAngle) / dt;
		lastTurretAngle = turret.getAngle();

		boolean robotSlow = Math.hypot(velocity.vx, velocity.vy) < maxTrimSpeed
				&& Math.abs(velocity.omega) < maxTrimOmega;
		boolean steady = turret.isAtPosition() && robotSlow;
		camera.setTrimActive(steady);

		calmLoops = robotSlow && Math.abs(turretRate) < maxTurretRateDeg ? calmLoops + 1 : 0;
		if (correctPose && calmLoops >= calmLoopsToFix && camera.hasHeadingFix())
			resetPose(turret.getRobotPose(camera.getPivotFix(), robot.heading() - camera.getHeadingError()));

		if (!steady || !camera.hasTags()) {
			steadySince = 0;
		} else if (steadySince == 0) {
			steadySince = System.nanoTime();
		} else if (correctPose && System.nanoTime() - steadySince > poseCorrectionTime * 1e9
				&& Math.hypot(camera.getTrimX(), camera.getTrimY()) > minPoseCorrectionIn) {
			resetPose(new Pose(robot.x() - camera.getTrimX(), robot.y() - camera.getTrimY(), robot.heading()));
		}
	}

	private void resetPose(Pose pose) {
		follower.setPose(pose);
		camera.resetTrim();
		steadySince = 0;
	}

	@Override
	public void end(boolean interrupted) {
		feeding = false;
		shooter.setSpeed(0);
	}

	public boolean canFeed() {
		return feeding && facingOpening && Math.abs(turret.getTargetAngle() - turret.getAngle()) < maxFeedErrorDeg;
	}

	public boolean isReady() {
		return facingOpening && turret.isAtPosition() && shooter.isAtSpeed();
	}
}
